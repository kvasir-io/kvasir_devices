"""Mutants the test `test_tcp_active_open` has to notice (tools/net_mutate.py)."""

MUTANTS = [
    # R2 one retry shorter: data at the floor of the timer given up after 51 s,
    # the last SYN sent after 123 s.
    {
        'name': 'an open is given up before three minutes',
        'file': 'src/kvasir/Net/NetTraits.hpp',
        'old': '''    static constexpr std::uint8_t tcpMaxRetries = 8;''',
        'new': '''    static constexpr std::uint8_t tcpMaxRetries = 7;''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    # R2 one retry longer: the data waits for the user timeout (120 s), the SYN
    # is given up after 303 s.
    {
        'name': 'data is given up by the user timeout, not by R2 (SHLD-11)',
        'file': 'src/kvasir/Net/NetTraits.hpp',
        'old': '''    static constexpr std::uint8_t tcpMaxRetries = 8;''',
        'new': '''    static constexpr std::uint8_t tcpMaxRetries = 9;''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'a connection is given up at its tcpMaxRetries-th timeout, not after it',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(connection.retries > Traits::tcpMaxRetries) {''',
        'new': '''            if(connection.retries >= Traits::tcpMaxRetries) {''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    # RFC 9293 section 3.10.8 has the user timeout "for any state"; applied in
    # SYN-SENT, 120 s would end an open before MUST-23's three minutes.
    {
        'name': 'the user timeout ends an open after 120 s (MUST-23)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            } else if(connection.state == TcpState::finWait1
                      || connection.state == TcpState::closing
                      || connection.state == TcpState::lastAck)
            {''',
        'new': '''            } else if(connection.state == TcpState::finWait1
                      || connection.state == TcpState::closing
                      || connection.state == TcpState::lastAck || connection.state == TcpState::synSent)
            {''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    # A peer that acknowledges every probe and takes nothing: given up at the user timeout, not before.
    {
        'name': 'the user timeout ends a connection at half its time',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(now - connection.lastProgress < Traits::tcpUserTimeout) { return true; }''',
        'new': '''            if(now - connection.lastProgress < Traits::tcpUserTimeout / 2) { return true; }''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    # The backlog's SYN|ACK is a SYN segment too (MUST-23): resent on the same count, given up at 243 s.
    {
        'name': 'a half-open is given up at its tcpMaxRetries-th timeout, 183 s',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(++half.retries > Traits::tcpMaxRetries) {''',
        'new': '''        if(++half.retries >= Traits::tcpMaxRetries) {''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': "a half-open's timer stops doubling at half of tcpRtoMax",
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        half.rto         = std::min<Millis32>(half.rto * 2U, Traits::tcpRtoMax);''',
        'new': '''        half.rto         = std::min<Millis32>(half.rto * 2U, Traits::tcpRtoMax / 2);''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    # A user timeout under 102.7 s would end data at the timer's floor before R2 (SHLD-11).
    {
        'name': 'the user timeout ends data before R2 at the floor of the timer',
        'file': 'src/kvasir/Net/NetTraits.hpp',
        'old': '''    static constexpr std::chrono::milliseconds tcpUserTimeout{120 * 1000};''',
        'new': '''    static constexpr std::chrono::milliseconds tcpUserTimeout{100 * 1000};''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'any released connection is taken, whatever its state',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(connection.state == TcpState::timeWait
               && (lingering == nullptr''',
        'new': '''            if((lingering == nullptr''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'the youngest instead of the oldest',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''connection.timeWaitDeadline.at() < lingering->timeWaitDeadline.at()''',
        'new': '''connection.timeWaitDeadline.at() > lingering->timeWaitDeadline.at()''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'a TIME-WAIT slot the application holds is taken too',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        for(auto& connection : conns) {
            if(connection.used) { continue; }
            if(connection.state == TcpState::closed) {''',
        'new': '''        for(auto& connection : conns) {
            if(connection.used && connection.state != TcpState::timeWait) { continue; }
            if(connection.state == TcpState::closed) {''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'not counted',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            ++host().stats.tcpTimeWaitRecycled;
''',
        'new': '''''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': "the slot keeps the old connection's fields",
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        taken->resetState();
''',
        'new': '''        taken->state = TcpState::closed;
''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'a lingering slot is preferred to a free one behind it',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(connection.used) { continue; }
            if(connection.state == TcpState::closed) {''',
        'new': '''            if(connection.used) { continue; }
            if(connection.state == TcpState::closed && lingering == nullptr) {''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'never given up (the old code)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''{ taken = lingering; }''',
        'new': '''{ taken = nullptr; }''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'one octet more than was sent may be acknowledged',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                    connection.sndMax = connection.sndUna + static_cast<std::uint32_t>(seglen);''',
        'new': '''                    connection.sndMax = connection.sndUna + static_cast<std::uint32_t>(seglen) + 1U;''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': "unit: the edge of the SYN's promise stays where emit put it (the old code)",
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        connection.rcvAdv = connection.rcvNxt + connection.lastAdvWnd;
''',
        'new': '''''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'unit: the edge is placed one window too far',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        connection.rcvAdv = connection.rcvNxt + connection.lastAdvWnd;
''',
        'new': '''        connection.rcvAdv = connection.rcvNxt + connection.lastAdvWnd + connection.lastAdvWnd;
''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'an active connection does not keep the address it started from',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        connection->setLocalIp(local);
''',
        'new': '''''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'a reset for no connection comes from wherever source selection says',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            sendRst(pkt.dst, pkt.src, segment, now);''',
        'new': '''            sendRst(IpAddr{}, pkt.src, segment, now);''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'the lookup of a connection ignores our address',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''               && (remoteIp.isV4() || connection.localIp() == localIp))''',
        'new': '''               && (remoteIp.isV4() || connection.localIp() == localIp || true))''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'an accepted connection forgets where its SYN was sent',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        connection->local        = half.local;
''',
        'new': '''''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'the packet path lets the layer choose the source',
        'file': 'src/kvasir/Net/L3.hpp',
        'old': '''        return v6().sendFrom(src.v6(), dst.v6(), proto, std::move(pkt), now);''',
        'new': '''        return v6().send(dst.v6(), proto, std::move(pkt), now);''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'the lookup of a handshake ignores our address',
        'file': 'src/kvasir/Net/TcpBacklog.hpp',
        'old': '''(remoteIp.isV4() || entry.localIp() == localIp))''',
        'new': '''(remoteIp.isV4() || entry.localIp() == localIp || true))''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'FIN-WAIT-2: never given up (the old code)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''deserted = &connection;''',
        'new': '''(void)deserted;''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'FIN-WAIT-2: any released connection still closing is taken',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(connection.state == TcpState::finWait2
               && (deserted == nullptr''',
        'new': '''            if(connection.state != TcpState::timeWait
               && (deserted == nullptr || !connection.timeWaitDeadline.set() || !deserted->timeWaitDeadline.set()''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'FIN-WAIT-2: the youngest instead of the oldest',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''connection.timeWaitDeadline.at() < deserted->timeWaitDeadline.at()''',
        'new': '''connection.timeWaitDeadline.at() > deserted->timeWaitDeadline.at()''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'FIN-WAIT-2: taken before a TIME-WAIT one',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(taken != nullptr) {
            ++host().stats.tcpTimeWaitRecycled;''',
        'new': '''        if(taken != nullptr && deserted == nullptr) {
            ++host().stats.tcpTimeWaitRecycled;''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'FIN-WAIT-2: the peer is not told',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''abort(*taken, now, /*tellPeer=*/true, TcpCloseReason::finWait2);''',
        'new': '''abort(*taken, now, /*tellPeer=*/false, TcpCloseReason::finWait2);''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'FIN-WAIT-2: not counted',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            ++host().stats.tcpFinWait2Recycled;
''',
        'new': '''''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'FIN-WAIT-2: one the application holds is taken too',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(connection.used) { continue; }
            if(connection.state == TcpState::closed) {''',
        'new': '''            if(connection.used && connection.state != TcpState::finWait2) { continue; }
            if(connection.state == TcpState::closed) {''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'the switch is not read',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if constexpr(Traits::tcpTimeWaitGivesWay) { taken = lingering; }
''',
        'new': '''        taken = lingering;
''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'the switch is read the wrong way round',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''if constexpr(Traits::tcpTimeWaitGivesWay) { taken''',
        'new': '''if constexpr(!Traits::tcpTimeWaitGivesWay) { taken''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'Nagle still holds the tail after close',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(connection.closeRequested) { return false; }
''',
        'new': '''''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': "the FIN restarts the data's timer",
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(!connection.rtoRunning) { armRtoFresh(connection, now); }
        if(first) {''',
        'new': '''        armRtoFresh(connection, now);
        if(first) {''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'the FIN waits for the acknowledgement of the data again',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(static_cast<std::size_t>(connection.sndNxt - connection.sndUna) != connection.tx.size())
        {
            return;
        }
''',
        'new': '''        if(connection.tx.size() != 0) { return; }
''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'the FIN overtakes data that is not sent yet',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(static_cast<std::size_t>(connection.sndNxt - connection.sndUna) != connection.tx.size())
        {
            return;
        }
''',
        'new': '''''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': "an open to an address that is no host's sends its SYN (MUST-46)",
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(!l3().mayBePeer(ipAddr)) { return nullptr; }''',
        'new': '''        ''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'an open to the unspecified IPv4 address is taken',
        'file': 'src/kvasir/Net/L3.hpp',
        'old': '''return !remote.v4().isUnspecified() && v4().plausibleSource(remote.v4());''',
        'new': '''return v4().plausibleSource(remote.v4());''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'an open to the unspecified IPv6 address is taken',
        'file': 'src/kvasir/Net/L3.hpp',
        'old': '''!remote.v6().isUnspecified() && v6().plausibleSource(remote.v6());''',
        'new': '''v6().plausibleSource(remote.v6());''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'an open to an IPv6 group is taken',
        'file': 'src/kvasir/Net/L3.hpp',
        'old': '''!remote.v6().isUnspecified() && v6().plausibleSource(remote.v6());''',
        'new': '''!remote.v6().isUnspecified();''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'one unanswered keep-alive probe is the end (MUST-29)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''if(connection.keepalives >= Traits::tcpKeepaliveProbes) {''',
        'new': '''if(connection.keepalives >= 1) {''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'a keep-alive probe is sent from SND.NXT (SHLD-12: no probe at all)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''emit(connection, tcp_flag::ack, connection.sndNxt - 1, {}, now);''',
        'new': '''emit(connection, tcp_flag::ack, connection.sndNxt, {}, now);''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'the keep-alive probes are a second apart',
        'file': 'src/kvasir/Net/Tcp.hpp',
        # Two guards hold the interval, the time since the peer was heard and the time since the last probe: either
        # one alone hides a fault in the other.
        'old': '''              = Traits::tcpKeepaliveIdle + connection.keepalives * Traits::tcpKeepaliveInterval;
            if(silentFor < due) { return true; }
            // One probe an interval at most, the give-up too: a stall longer than the whole schedule made every
            // probe due at once.
            if(connection.keepalives != 0 && !connection.keepaliveNextAt.reached(now)) {''',
        'new': '''              = Traits::tcpKeepaliveIdle + connection.keepalives * std::chrono::milliseconds{1000};
            if(silentFor < due) { return true; }
            // One probe an interval at most, the give-up too: a stall longer than the whole schedule made every
            // probe due at once.
            if(false && connection.keepalives != 0 && !connection.keepaliveNextAt.reached(now)) {''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'without an MSS option IPv4 is sent a kilobyte (MUST-15)',
        'file': 'src/kvasir/Net/TcpTypes.hpp',
        'old': '''inline constexpr std::uint16_t defaultIpv4Mss = 536;''',
        'new': '''inline constexpr std::uint16_t defaultIpv4Mss = 1024;''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'without an MSS option IPv6 is assumed to take 536 (MUST-15)',
        'file': 'src/kvasir/Net/TcpCongestion.hpp',
        'old': '''return connection.remoteIp.isV6() ? std::uint16_t{1220} : defaultIpv4Mss;''',
        'new': '''return connection.remoteIp.isV6() ? std::uint16_t{536} : defaultIpv4Mss;''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': '9293-3.10.7.4-zero-allowance: a reset is obeyed only while the receive window is open (MUST-66)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''if(segment.seq == connection.rcvNxt
                      || (Traits::tcpSack''',
        'new': '''if((segment.seq == connection.rcvNxt && receiveWindow(connection) != 0)
                      || (Traits::tcpSack''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'a window below what is in flight is a huge one (MUST-34)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''= connection.sndWnd > inFlight ? (connection.sndWnd - inFlight) : 0U;''',
        'new': '''= connection.sndWnd - inFlight;''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'a reset that carries data is not a reset (SHLD-2)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''if(segment.seq == connection.rcvNxt
                      || (Traits::tcpSack''',
        'new': '''if((segment.seq == connection.rcvNxt && segment.data.empty())
                      || (Traits::tcpSack''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'the user timeout runs from the last acknowledgement through a quiet spell (the old code)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                connection.lastProgress = now;
                return true;''',
        'new': '''                return true;''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'the SYN-ACK of a simultaneous open goes on with its SYN, the first octet cut off (the old code)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                segment.seq += 1U;
            }''',
        'new': '''            }''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'a SYN-ACK at another ISS establishes a simultaneous open (the old code)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                if(segment.seq + 1U != connection.rcvNxt || segment.ack != connection.sndNxt) {
                    sendChallengeAck(connection, now);
                    return;
                }''',
        'new': '''''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'the window of a simultaneous open\'s SYN-ACK is scaled (RFC 7323 section 2.2)',
        'file': 'src/kvasir/Net/TcpOptions.hpp',
        'old': '''        bool const scaled = connection.wscaleOk && (segment.flags & tcp_flag::syn) == 0;''',
        'new': '''        bool const scaled = connection.wscaleOk;''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'the SYN-ACK of a simultaneous open loses its SYN bit before its window is read',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                segment.seq += 1U;
            }''',
        'new': '''                segment.seq += 1U;
                segment.flags = static_cast<std::uint8_t>(segment.flags & ~tcp_flag::syn);
            }''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'a SYN-ACK in SYN-RECEIVED that acknowledges something else is reset, not challenged',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                if(segment.seq + 1U != connection.rcvNxt || segment.ack != connection.sndNxt) {''',
        'new': '''                if(segment.seq + 1U != connection.rcvNxt) {''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': '9293-3.10.7.4-syn: a SYN alone in SYN-RECEIVED of a simultaneous open is dropped without a challenge',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                if(!connection.isServer) { sendChallengeAck(connection, now); }
''',
        'new': '''''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        # testAFinSentAgainThatAcknowledgesOursEndsClosing: table 6's left
        # edge refuses the FIN sent again whole.
        # RCV.WUP is never past RCV.NXT: the test of leftEdge adds nothing
        # and keeps the parameter used (-Wunused-parameter).
        'name': ('the peer\'s FIN sent again, acknowledging ours, is refused'
                 ' and CLOSING waits'),
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(seqLt(end, leftEdge)) { return Acceptance::refused; }
''',
        'new': '''        if(seqLt(end, leftEdge)
           || (end == segment.seq ? seqLt(end, next) : !seqGt(end, next))) {
            return Acceptance::refused;
        }
''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        # testTimeWaitAnswersWhatIsNotAcceptable.
        'name': '9293-3.10.7.4-time-wait: TIME-WAIT answers the FIN only',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            } else if(segment.seq != connection.rcvNxt || !segment.data.empty()) {''',
        'new': '''            } else if(false) {''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'TIME-WAIT answers an acknowledgement at RCV.NXT too',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            } else if(segment.seq != connection.rcvNxt || !segment.data.empty()) {''',
        'new': '''            } else if(true) {''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        # testTimeWaitAnswersWhatIsNotAcceptable, its last check.
        'name': '9293-3.10.7.4-time-wait: a retransmitted FIN does not restart the 2 MSL timer',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(segment.flags & tcp_flag::fin) {
                sendAck(connection, now);
                connection.timeWaitDeadline = now + Traits::tcpTimeWait;''',
        'new': '''            if(segment.flags & tcp_flag::fin) {
                sendAck(connection, now);''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': '9293-3.10.7.4-time-wait: TIME-WAIT restarts its timer on a segment it refuses',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                // TIME-WAIT's timer restarts on the FIN only, as section 3.10.7.4 has it.
                refuse(connection, segment, now);''',
        'new': '''                // TIME-WAIT's timer restarts on the FIN only, as section 3.10.7.4 has it.
                connection.timeWaitDeadline = now + Traits::tcpTimeWait;
                refuse(connection, segment, now);''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'TIME-WAIT leaves data at RCV.NXT unanswered',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            } else if(segment.seq != connection.rcvNxt || !segment.data.empty()) {''',
        'new': '''            } else if(segment.seq != connection.rcvNxt) {''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    # RFC 9293 section 3.10.7.3, SYN-SENT: an unacceptable ACK is answered
    # <SEQ=SEG.ACK><CTL=RST>
    # (testAnUnacceptableAckInSynSentIsAnsweredWithAReset).
    {
        'name': 'SYN-SENT: an unacceptable ACK is dropped unanswered',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                if(!resetBudgeted(connection.localIp(), connection.remoteIp, now)) { return; }
                sendRawRst(connection.localIp(),
                           connection.remoteIp,
                           connection.localPort,
                           connection.remotePort,
                           segment.ack,
                           Seq{},
                           tcp_flag::rst,
                           now);
                return;''',
        'new': '''                if(!resetBudgeted(connection.localIp(), connection.remoteIp, now)) { return; }
                return;''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'SYN-SENT: the reset for an unacceptable ACK is numbered SND.NXT',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                if(!resetBudgeted(connection.localIp(), connection.remoteIp, now)) { return; }
                sendRawRst(connection.localIp(),
                           connection.remoteIp,
                           connection.localPort,
                           connection.remotePort,
                           segment.ack,''',
        'new': '''                if(!resetBudgeted(connection.localIp(), connection.remoteIp, now)) { return; }
                sendRawRst(connection.localIp(),
                           connection.remoteIp,
                           connection.localPort,
                           connection.remotePort,
                           connection.sndNxt,''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'SYN-SENT: the reset for an unacceptable ACK carries an ACK',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                if(!resetBudgeted(connection.localIp(), connection.remoteIp, now)) { return; }
                sendRawRst(connection.localIp(),
                           connection.remoteIp,
                           connection.localPort,
                           connection.remotePort,
                           segment.ack,
                           Seq{},
                           tcp_flag::rst,''',
        'new': '''                if(!resetBudgeted(connection.localIp(), connection.remoteIp, now)) { return; }
                sendRawRst(connection.localIp(),
                           connection.remoteIp,
                           connection.localPort,
                           connection.remotePort,
                           segment.ack,
                           segment.seq + 1U,
                           tcp_flag::rst | tcp_flag::ack,''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'SYN-SENT: the reset for an unacceptable ACK skips the budget',
        'file': 'src/kvasir/Net/Tcp.hpp',
        # The layer is still asked: only the budget is skipped.
        'old': '''                if(!resetBudgeted(connection.localIp(), connection.remoteIp, now)) { return; }
''',
        'new': '''                if(!l3().canSendFrom(connection.localIp(), connection.remoteIp)) { return; }
''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'SYN-SENT: a reset held back by the budget is not counted',
        'file': 'src/kvasir/Net/Tcp.hpp',
        # Tcp::resetBudgeted, which the reset for no connection shares (test_tcp_discards).
        'old': '''            ++host().stats.tcpResetsRateLimited;
            return false;''',
        'new': '''            return false;''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'SYN-SENT: an ACK of the ISS is acceptable',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(!(seqGt(segment.ack, connection.iss) && seqLeq(segment.ack, connection.sndNxt))) {''',
        'new': '''            if(!(seqGeq(segment.ack, connection.iss) && seqLeq(segment.ack, connection.sndNxt))) {''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    # The keepalive counts from the SYN-ACK of an active open, not from the
    # open (testTheKeepaliveCountsFromALateSynAck).
    {
        'name': 'the SYN-ACK of an active open is not heard',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        heard(connection, now);
        connection.rcvNxt = segment.seq + 1;''',
        'new': '''        connection.rcvNxt = segment.seq + 1;''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    # RCV.WUP is IRS + 1 from the SYN-ACK on, though the third step did not
    # leave (testTheFirstDataAfterAThirdStepTheLinkRefusedIsTaken).
    {
        'name': 'the SYN-ACK of an active open leaves RCV.WUP unset',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        connection.rcvAdv = connection.rcvNxt + connection.lastAdvWnd;
        connection.rcvWup = connection.rcvNxt;
''',
        'new': '''        connection.rcvAdv = connection.rcvNxt + connection.lastAdvWnd;
''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    # SYN-SENT: after the reset for an unacceptable ACK the SYN goes again at
    # tcpRtoMin while nothing was retransmitted (Linux: TCP_TIMEOUT_MIN in
    # tcp_rcv_synsent_state_process).
    {
        'name': 'SYN-SENT: the SYN waits out the initial RTO after the reset',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                if(connection.rtoRunning && connection.retries == 0) {
                    connection.rtoDeadline
                      = std::min<time_point>(connection.rtoDeadline, now + Traits::tcpRtoMin);
                }
''',
        'new': '''''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'SYN-SENT: the SYN is brought forward after a retransmission too',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                if(connection.rtoRunning && connection.retries == 0) {
                    connection.rtoDeadline
                      = std::min<time_point>(connection.rtoDeadline, now + Traits::tcpRtoMin);
                }
''',
        'new': '''                if(connection.rtoRunning) {
                    connection.rtoDeadline
                      = std::min<time_point>(connection.rtoDeadline, now + Traits::tcpRtoMin);
                }
''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'SYN-SENT: the SYN is brought forward to twice tcpRtoMin',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                if(connection.rtoRunning && connection.retries == 0) {
                    connection.rtoDeadline
                      = std::min<time_point>(connection.rtoDeadline, now + Traits::tcpRtoMin);
                }
''',
        'new': '''                if(connection.rtoRunning && connection.retries == 0) {
                    connection.rtoDeadline
                      = std::min<time_point>(connection.rtoDeadline, now + 2 * Traits::tcpRtoMin);
                }
''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': "SYN-SENT: each unacceptable ACK pushes the SYN out again (Linux's tcp_reset_xmit_timer)",
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                if(connection.rtoRunning && connection.retries == 0) {
                    connection.rtoDeadline
                      = std::min<time_point>(connection.rtoDeadline, now + Traits::tcpRtoMin);
                }
''',
        'new': '''                if(connection.rtoRunning && connection.retries == 0) {
                    connection.rtoDeadline
                      = now + Traits::tcpRtoMin;
                }
''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'SYN-SENT: the SYN is brought forward only when the reset goes out',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                if(connection.rtoRunning && connection.retries == 0) {
                    connection.rtoDeadline
                      = std::min<time_point>(connection.rtoDeadline, now + Traits::tcpRtoMin);
                }
                if(!resetBudgeted(connection.localIp(), connection.remoteIp, now)) { return; }
''',
        'new': '''                if(!resetBudgeted(connection.localIp(), connection.remoteIp, now)) { return; }
                if(connection.rtoRunning && connection.retries == 0) {
                    connection.rtoDeadline
                      = std::min<time_point>(connection.rtoDeadline, now + Traits::tcpRtoMin);
                }
''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    # RFC 7323 section 4.3: Last.ACK.sent is RCV.WUP, which the SYN-ACK sets
    # whether or not the link takes the third step - Linux's rcv_wup.
    {
        'name': 'RCV.WUP, and with it Last.ACK.sent, waits for an acknowledgement the link took (the old Last.ACK.sent)',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        connection.rcvAdv = connection.rcvNxt + connection.lastAdvWnd;
        connection.rcvWup = connection.rcvNxt;
''',
        'new': '''        connection.rcvAdv = connection.rcvNxt + connection.lastAdvWnd;
''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    # The test link's responder (NeighborResponder, test/net/HostEnvironment.hpp): what this test needs of the
    # peer that answers the stack's ARP requests and Neighbor Solicitations, each call site on its own.
    {
        'name': "the link's responder sees no frame",
        'file': 'test/net/HostEnvironment.hpp',
        'old': '''        neighbors.look(d);''',
        'new': '''''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'the link hands no answer to the stack',
        'file': 'test/net/HostEnvironment.hpp',
        'old': '''        neighbors.answer(stack);
        FuzzClock::advance(by);''',
        'new': '''        FuzzClock::advance(by);''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': "the board's peer answers for no address",
        'file': 'test/net/test_tcp_active_open.cpp',
        'old': '''        meetAnswering(link);''',
        'new': '''        meet(link.stack);''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    # Our SYN towards a neighbour that is not known (Tcp::sendOwedControl, NeighborCache::resolve).
    {
        'name': 'the first SYN waits in the neighbour cache',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(connection.state == TcpState::synSent
           && !l3().neighbourKnown(''',
        'new': '''        if(connection.state == TcpState::closed
           && !l3().neighbourKnown(''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'the address is asked for once a try only',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''std::chrono::duration_cast<std::chrono::milliseconds>(
                                     now - (connection.rtoDeadline - connection.rto))''',
        'new': '''std::chrono::hours{1}''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'the address is asked for as long as the SYN waits',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '''        if(waited < Policy::maxRetries * Policy::retryInterval) { (void)self.ask(address, now); }''',
        'new': '''        (void)waited;
        (void)self.ask(address, now);''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'a question the link refused waits for the next one',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '''        record->owed = !self.solicitNeighbor(address);''',
        'new': '''        (void)self.solicitNeighbor(address);''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'a try that ended with the neighbour unknown is not counted',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(connection.controlOwed && !host().stagingFull()) {
''',
        'new': '''            if(false) {
''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
    {
        'name': 'every try of a SYN counts as one nobody answered for',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            if(connection.controlOwed && !host().stagingFull()) {
''',
        'new': '''            if(!host().stagingFull()) {
''',
        'target': 'test_tcp_active_open',
        'command': ['{build}/net/test_tcp_active_open'],
    },
]

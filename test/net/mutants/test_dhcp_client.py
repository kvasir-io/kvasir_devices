"""Mutants the test `test_dhcp_client` has to notice (tools/net_mutate.py)."""

MUTANTS = [
    {
        'name': 'dhcpRepliesRejected is not counted (Dhcp.hpp:450)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''    void pollOffer(time_point now) {
        auto const datagram = sock.receive();
        if(!datagram) { return; }
        if(!fromAServer(datagram->from)) {
            ++drv.host.stats.dhcpRepliesRejected;''',
        'new': '''    void pollOffer(time_point now) {
        auto const datagram = sock.receive();
        if(!datagram) { return; }
        if(!fromAServer(datagram->from)) {''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'dhcpRepliesRejected is not counted (Dhcp.hpp:486)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''    void pollAck(time_point now) {
        auto const datagram = sock.receive();
        if(!datagram) { return; }
        if(!fromAServer(datagram->from)) {
            ++drv.host.stats.dhcpRepliesRejected;''',
        'new': '''    void pollAck(time_point now) {
        auto const datagram = sock.receive();
        if(!datagram) { return; }
        if(!fromAServer(datagram->from)) {''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'dhcpRepliesRejected is not counted (Dhcp.hpp:493)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''        if(state == State::renewing && leaseServer && datagram->from.ip != IpAddr{*leaseServer}) {
            ++drv.host.stats.dhcpRepliesRejected;''',
        'new': '''        if(state == State::renewing && leaseServer && datagram->from.ip != IpAddr{*leaseServer}) {''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'dhcpRepliesRejected is not counted (Dhcp.hpp:557)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''                      server->octets);
            ++drv.host.stats.dhcpRepliesRejected;''',
        'new': '''                      server->octets);''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'dhcpLeasesRefused is not counted (Dhcp.hpp:586)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''        if(!(mask && ownIp)) {
            ++drv.host.stats.dhcpLeasesRefused;''',
        'new': '''        if(!(mask && ownIp)) {''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the silence verdict comes one look late',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''            if(now - unansweredSince.at() < silenceWindow()) { return false; }''',
        'new': '''            if(now - unansweredSince.at() <= silenceWindow()) { return false; }''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'one unanswered request is a verdict',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''            if(!unansweredSince.set() || unansweredRequests < silenceRequests) { return false; }''',
        'new': '''            if(!unansweredSince.set()) { return false; }''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'two unanswered requests are a verdict',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''    static constexpr std::uint8_t silenceRequests = 3;''',
        'new': '''    static constexpr std::uint8_t silenceRequests = 2;''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'a verdict does not lengthen the next window',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''            forgetUnanswered();
            if(silencesInARow < silenceMaxBackoff) { ++silencesInARow; }''',
        'new': '''            forgetUnanswered();''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the third window is as long as the second',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''          Traits::dhcpSilence * 4,''',
        'new': '''          Traits::dhcpSilence * 2,''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the fourth window is as long as the third',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''          Traits::dhcpSilence * 8};''',
        'new': '''          Traits::dhcpSilence * 4};''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the silence verdict is given on every look',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''            forgetUnanswered();
            if(silencesInARow < silenceMaxBackoff) { ++silencesInARow; }''',
        'new': '''            if(silencesInARow < silenceMaxBackoff) { ++silencesInARow; }''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'an OFFER is no answer',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''        answered();
        msg.changeToRequest(*server, *offered);''',
        'new': '''        msg.changeToRequest(*server, *offered);''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'an ACK is no answer',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''        } else if(!isAck) {
            return;
        }
        answered();''',
        'new': '''        } else if(!isAck) {
            return;
        }''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'a DISCOVER is not counted as a request',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''                asked(now);
                if(!left) { break; }
                NET_LOG_D("dhcp: discover (xid {})", xid);''',
        'new': '''                if(!left) { break; }
                NET_LOG_D("dhcp: discover (xid {})", xid);''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the REQUEST of an INIT-REBOOT is not counted as a request',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''                asked(now);
                if(!left) { break; }
                NET_LOG_D("dhcp: init-reboot, requesting {} back", oldIp.octets);''',
        'new': '''                if(!left) { break; }
                NET_LOG_D("dhcp: init-reboot, requesting {} back", oldIp.octets);''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the REQUEST after an OFFER is not counted as a request',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''        asked(now);
        NET_LOG_D("dhcp: request {}", offered->octets);''',
        'new': '''        NET_LOG_D("dhcp: request {}", offered->octets);''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'every request starts the silence window again',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''            if(!unansweredSince.set()) { unansweredSince = now; }''',
        'new': '''            unansweredSince = now;''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'a new attachment is not asked at once',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''            retry   = retryMin;
            retryAt = now + firstRequestDelay;
            forgetUnanswered();''',
        'new': '''            retry   = retryMin;
            retryAt = now + retryMin;
            forgetUnanswered();''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'a new attachment is asked at the long interval',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''            retry   = retryMin;
            retryAt = now + firstRequestDelay;
            forgetUnanswered();''',
        'new': '''            retryAt = now + firstRequestDelay;
            forgetUnanswered();''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'a client awaiting its answer goes on waiting on a new attachment',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''            // The answer that was awaited was the old attachment's to bring.
            state = State::discover;''',
        'new': '''            // The answer that was awaited was the old attachment's to bring.''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'a new attachment inherits the silence of the one before',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''            retryAt = now + firstRequestDelay;
            forgetUnanswered();
            break;''',
        'new': '''            retryAt = now + firstRequestDelay;
            break;''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'a link loss keeps the row of silence verdicts',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''        // Who did not answer was the network left behind.
        forgetUnanswered();
        silencesInARow = 0;''',
        'new': '''        // Who did not answer was the network left behind.
        forgetUnanswered();''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'a link loss keeps the unanswered requests',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''        // Who did not answer was the network left behind.
        forgetUnanswered();
        silencesInARow = 0;''',
        'new': '''        // Who did not answer was the network left behind.
        silencesInARow = 0;''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'a reply does not end the row of silence verdicts',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''    void answered() {
        forgetUnanswered();
        silencesInARow = 0;
    }''',
        'new': '''    void answered() {
        forgetUnanswered();
    }''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'a silence window of zero does not switch the watch off',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''    static constexpr bool watchesSilence = Traits::dhcpSilence.count() != 0;''',
        'new': '''    static constexpr bool watchesSilence = true;''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the stack never passes the silence verdict on',
        'file': 'src/kvasir/Net/NetStack.hpp',
        'old': '''{ return dhcpClient.silence(now); }''',
        'new': '''{
        (void)now;
        return false;
    }''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the stack does not tell the client of a new attachment',
        'file': 'src/kvasir/Net/NetStack.hpp',
        'old': '''    void attachedAgain(time_point now) { dhcpClient.attached(now); }''',
        'new': '''    void attachedAgain(time_point now) { (void)now; }''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'a new attachment is asked in the instant it completes',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''            retry   = retryMin;
            retryAt = now + firstRequestDelay;
            forgetUnanswered();''',
        'new': '''            retry   = retryMin;
            retryAt = now;
            forgetUnanswered();''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'a reply does not end what was asked',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''    void answered() {
        forgetUnanswered();
        silencesInARow = 0;''',
        'new': '''    void answered() {
        silencesInARow = 0;''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'a lease that is held is not asked for on a new attachment',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''                responseTimeoutAt = now + firstRequestDelay;
                state             = State::verifying;''',
        'new': '''                responseTimeoutAt = now + firstRequestDelay;''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the question for a held lease reuses the transaction id before',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''                xid     = newXid(now);
                retry   = retryMin;
                beganAt = now;
                // Nothing is out yet''',
        'new': '''                retry   = retryMin;
                beganAt = now;
                // Nothing is out yet''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the question for a held lease starts at the interval left behind',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''                xid     = newXid(now);
                retry   = retryMin;
                beganAt = now;
                // Nothing is out yet''',
        'new': '''                xid     = newXid(now);
                beganAt = now;
                // Nothing is out yet''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the question for a held lease goes out in the instant of the attachment',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''                responseTimeoutAt = now + firstRequestDelay;''',
        'new': '''                responseTimeoutAt = now;''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'an attachment while asking for the lease keeps the silence before',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''                state             = State::verifying;
                forgetUnanswered();''',
        'new': '''                state             = State::verifying;''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'an attachment while asking for the lease does not ask anew',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''        case State::bound:
        case State::verifying:
            if constexpr(watchesSilence) {''',
        'new': '''        case State::bound:
            if constexpr(watchesSilence) {''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'with the watch off a held lease is asked for all the same',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''        case State::verifying:
            if constexpr(watchesSilence) {''',
        'new': '''        case State::verifying:
            if constexpr(true) {''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the question for a held lease is a renewal (ciaddr set)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''        msg.changeToRebootRequest(drv.host.ip);''',
        'new': '''        msg.changeToExtendRequest(drv.host.ip);''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the question for a held lease is sent from the address',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''        bool const left = sendBroadcast(unspecified);
        asked(now);
        if(!left) { return; }
        NET_LOG_D("dhcp: attached anew''',
        'new': '''        bool const left = sendBroadcast(drv.host.ip);
        asked(now);
        if(!left) { return; }
        NET_LOG_D("dhcp: attached anew''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the question for a held lease does not count as asked',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''        bool const left = sendBroadcast(unspecified);
        asked(now);
        if(!left) { return; }
        NET_LOG_D("dhcp: attached anew''',
        'new': '''        bool const left = sendBroadcast(unspecified);
        if(!left) { return; }
        NET_LOG_D("dhcp: attached anew''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the question for a held lease is repeated at a fixed interval',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''        awaitResponse(now, retry);
        retry = (retry * 2 > retryMax) ? retryMax : retry * 2;
    }''',
        'new': '''        awaitResponse(now, retry);
    }''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the question for a held lease is never sent',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''        case State::verifying:
            // The first one too: attached() sends none itself.
            sendVerify(now);
            break;''',
        'new': '''        case State::verifying:
            // The first one too: attached() sends none itself.
            responseTimeoutAt = now + retry;
            break;''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the verdict leaves the question for a held lease open',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''            if(state == State::verifying) { state = State::bound; }
            return true;''',
        'new': '''            return true;''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'T1 waits for the question for a held lease',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''            if(state == State::verifying && now >= renewAt) {
                state = State::bound;
                break;
            }''',
        'new': '''''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'an acknowledged question for a held lease announces the address',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''          = state != State::renewing && state != State::rebinding && state != State::verifying;''',
        'new': '''          = state != State::renewing && state != State::rebinding;''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'a client asking for its lease does not count as holding it',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''        return state == State::bound || state == State::renewing || state == State::rebinding
            || state == State::verifying;''',
        'new': '''        return state == State::bound || state == State::renewing || state == State::rebinding;''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'a verdict for a held lease does not count in the row',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''            if(silencesInARow < silenceMaxBackoff) { ++silencesInARow; }
            // The lease that was asked for stands''',
        'new': '''            if(state != State::verifying && silencesInARow < silenceMaxBackoff) { ++silencesInARow; }
            // The lease that was asked for stands''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    # RFC 2131 section 4.4.5: the lease the server names is kept, however short; one of 0 grants nothing.
    {
        'name': 'a lease of 0 seconds, or over before its probe, is taken (Dhcp.hpp pollAck)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        if(lease && requestedAt + *lease <= (extension ? now : now + Traits::arpProbeTime)) {""",
        'new': """        if(lease && requestedAt + *lease < now - std::chrono::hours{1}) {""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'a renewal acknowledged with 0 seconds keeps the address (Dhcp.hpp pollAck)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """                withdraw();
                previousIp = std::nullopt;
""",
        'new': "",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'leases under a minute are an hour again (Dhcp.hpp pollAck)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        granted.lease = lease.value_or(Seconds32{3600});""",
        'new': """        granted.lease = (lease && *lease >= std::chrono::minutes{1}) ? *lease : Seconds32{3600};""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the default T1 is half the lease in whole seconds (Dhcp.hpp commit)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        std::chrono::milliseconds t1      = whole / 2;""",
        'new': """        std::chrono::milliseconds t1      = std::chrono::milliseconds{lease / 2U};""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    # RFC 2131 section 4.4.5: the lease runs from the REQUEST (requestedAt), not from the commit.
    {
        'name': 'the lease is counted from the commit after the probe (Dhcp.hpp commit)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        leaseExpiresAt = requestedAt + lease;""",
        'new': """        leaseExpiresAt = probeUntil + lease;""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "a new address's lease is not held against its probe (Dhcp.hpp pollAck)",
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """(extension ? now : now + Traits::arpProbeTime)""",
        'new': """now""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the REQUEST after an OFFER does not mark when the lease begins (Dhcp.hpp pollOffer)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        msg.changeToRequest(*server, *offered);
        bool const left = sendBroadcast(unspecified);
        requestedAt     = now;
""",
        'new': """        msg.changeToRequest(*server, *offered);
        bool const left = sendBroadcast(unspecified);
""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'a renewal does not mark when the lease begins (Dhcp.hpp sendExtend)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        if(retry == retryMin) { requestedAt = now; }
        awaitResponse(now, retry);""",
        'new': """        awaitResponse(now, retry);""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    # The NAK back-off (nakWait): a server that OFFERs and NAKs every REQUEST is asked less and less.
    {
        'name': 'a NAK in a row restarts at once (Dhcp.hpp nakWait)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """(naksInARow != 0 ? firstRequestDelay + nakWait(now)""",
        'new': """(naksInARow != 0 ? firstRequestDelay""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the first NAK waits too (Dhcp.hpp nakWait)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        if(naksInARow < 2) { return std::chrono::milliseconds{0}; }""",
        'new': """        if(naksInARow < 1) { return std::chrono::milliseconds{0}; }""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the NAK back-off does not grow (Dhcp.hpp nakWait)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        for(std::uint8_t i = 2; i < naksInARow && wait < retryMax; ++i) { wait *= 2; }""",
        'new': """""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the NAK back-off is not capped at retryMax (Dhcp.hpp nakWait)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        for(std::uint8_t i = 2; i < naksInARow && wait < retryMax; ++i) { wait *= 2; }
        wait = std::min(wait, retryMax);""",
        'new': """        for(std::uint8_t i = 2; i < naksInARow && i < 12; ++i) { wait *= 2; }""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'NAKs are not counted in a row (Dhcp.hpp NAK)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """            naksInARow = naks == std::numeric_limits<std::uint8_t>::max()
                         ? naks
                         : static_cast<std::uint8_t>(naks + 1);""",
        'new': """            naksInARow = 1;""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'a lease committed does not end the row of NAKs (Dhcp.hpp commit)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        retry          = retryMin;
        naksInARow     = 0;""",
        'new': """        retry          = retryMin;""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'a restart does not end the row of NAKs (Dhcp.hpp restart)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        silencesInARow = 0;
        naksInARow     = 0;""",
        'new': """        silencesInARow = 0;""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    # The REQUEST after an OFFER, sent again on RFC 2131 section 4.1's profile before INIT (section 3.1, step 5).
    {
        'name': 'the REQUEST after an OFFER is never sent again (Dhcp.hpp onNoAnswer)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """            if(requestCopiesLeft != 0) {""",
        'new': """            if(requestCopiesLeft != 0 && false) {""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the REQUEST is sent again three times, not four (Dhcp.hpp requestRetransmissions)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """    static constexpr std::uint8_t requestRetransmissions = 4;""",
        'new': """    static constexpr std::uint8_t requestRetransmissions = 3;""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the REQUEST is sent again five times, not four (Dhcp.hpp requestRetransmissions)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """    static constexpr std::uint8_t requestRetransmissions = 4;""",
        'new': """    static constexpr std::uint8_t requestRetransmissions = 5;""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the waits of the copies grow by 4 s, not doubled (Dhcp.hpp requestWait)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """            wait *= 2;
        }
        return wait;""",
        'new': """            wait += retryMin;
        }
        return wait;""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "the REQUEST after an OFFER waits the DISCOVER's interval (Dhcp.hpp pollOffer)",
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        requestCopiesLeft = requestRetransmissions;
        awaitResponse(now, requestWait());""",
        'new': """        requestCopiesLeft = requestRetransmissions;
        awaitResponse(now, retry);""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'an OFFER does not give its REQUEST copies of its own (Dhcp.hpp pollOffer)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        requestCopiesLeft = requestRetransmissions;
        awaitResponse(now, requestWait());""",
        'new': """        awaitResponse(now, requestWait());""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'a copy of the REQUEST is not counted as a request (Dhcp.hpp onNoAnswer)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """                bool const left = sendBroadcast(unspecified);
                asked(now);
                if(!left) { break; }
                // The first after all, where pollOffer()'s was refused.
                if(--requestCopiesLeft == requestRetransmissions) { requestedAt = now; }
                NET_LOG_D("dhcp: request again (xid {})", xid);""",
        'new': """                bool const left = sendBroadcast(unspecified);
                if(!left) { break; }
                // The first after all, where pollOffer()'s was refused.
                if(--requestCopiesLeft == requestRetransmissions) { requestedAt = now; }
                NET_LOG_D("dhcp: request again (xid {})", xid);""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'a copy of the REQUEST moves when the lease begins (Dhcp.hpp onNoAnswer)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """                if(--requestCopiesLeft == requestRetransmissions) { requestedAt = now; }""",
        'new': """                --requestCopiesLeft;
                requestedAt = now;""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "a copy of the REQUEST carries the time since in 'secs' (Dhcp.hpp onNoAnswer)",
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """            if(requestCopiesLeft != 0) {
                bool const left = sendBroadcast(unspecified);""",
        'new': """            if(requestCopiesLeft != 0) {
                msg.setElapsed(elapsed(now));
                bool const left = sendBroadcast(unspecified);""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'a copy of the REQUEST carries a new xid (Dhcp.hpp onNoAnswer)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """            if(requestCopiesLeft != 0) {
                bool const left = sendBroadcast(unspecified);""",
        'new': """            if(requestCopiesLeft != 0) {
                msg.xid = newXid(now);
                bool const left = sendBroadcast(unspecified);""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the waits of the copies are not randomized (Dhcp.hpp onNoAnswer)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """                awaitResponse(now, requestWait());
                break;""",
        'new': """                responseTimeoutAt = now + requestWait();
                break;""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'after the last copy the client stays in REQUESTING (Dhcp.hpp onNoAnswer)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """            // coming back.
            previousIp = std::nullopt;
            backOff(now);""",
        'new': """            // coming back.
            previousIp = std::nullopt;""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the REQUEST of an INIT-REBOOT is sent again too (Dhcp.hpp initReboot)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """                requestCopiesLeft = 0;""",
        'new': """                requestCopiesLeft = requestRetransmissions;""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "the fourth copy waits the doubling's next 64 s for its answer (Dhcp.hpp requestWait)",
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        if(requestCopiesLeft == 0) { return retryMin; }""",
        'new': """""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "the REQUEST's own wait is not randomized (Dhcp.hpp pollOffer)",
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        requestCopiesLeft = requestRetransmissions;
        awaitResponse(now, requestWait());""",
        'new': """        requestCopiesLeft = requestRetransmissions;
        responseTimeoutAt = now + requestWait();""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the copies of the REQUEST go unicast to the server (Dhcp.hpp onNoAnswer)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """            if(requestCopiesLeft != 0) {
                bool const left = sendBroadcast(unspecified);""",
        'new': """            if(requestCopiesLeft != 0) {
                bool const left = sendMsgTo(server.value_or(unspecified));""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "after the last copy the DISCOVER's interval is not doubled (Dhcp.hpp onNoAnswer)",
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """            previousIp = std::nullopt;
            backOff(now);
            break;""",
        'new': """            previousIp = std::nullopt;
            retryAt    = now;
            state      = State::discover;
            break;""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "after the last copy the DISCOVER's interval starts at 4 s again (Dhcp.hpp onNoAnswer)",
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """            previousIp = std::nullopt;
            backOff(now);
            break;""",
        'new': """            previousIp = std::nullopt;
            retry      = retryMin;
            retryAt    = now;
            state      = State::discover;
            break;""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'a NAK to a copy of the REQUEST is ignored (Dhcp.hpp pollAck)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        if(type == DHCPMessageType::nak) {
            // RFC 2131 section 4.4.5""",
        'new': """        if(type == DHCPMessageType::nak && requestCopiesLeft == requestRetransmissions) {
            // RFC 2131 section 4.4.5""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    # RFC 2131 section 2: 'secs' counts from the start of the acquisition or of the renewal process.
    {
        'name': "a renewal's 'secs' count from the acquisition (Dhcp.hpp service, bound)",
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """                // from, a renewal a day on said 65535.
                beganAt = now;
                state   = State::renewing;""",
        'new': """                // from, a renewal a day on said 65535.
                state   = State::renewing;""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "a new attachment's REQUEST counts its 'secs' from the acquisition (Dhcp.hpp attached)",
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """                beganAt = now;
                // Nothing is out yet: the first REQUEST goes when this wait ends (onNoAnswer).""",
        'new': """                // Nothing is out yet: the first REQUEST goes when this wait ends (onNoAnswer).""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    # The renewal leftovers: a lease counted from its exchange's first copy, REBINDING an exchange of its own, every
    # copy's wait +-1 s on its own, restart() forgets the OFFER's server, a stranger's NAK after an OFFER, and whose
    # lease an ACK without a server identifier is.
    {
        'name': 'a copy of a renewal or rebinding moves when the lease begins (Dhcp.hpp sendExtend)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        if(retry == retryMin) { requestedAt = now; }
        awaitResponse(now, retry);""",
        'new': """        requestedAt = now;
        awaitResponse(now, retry);""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'a copy of the question for a held lease moves when the lease begins (Dhcp.hpp sendVerify)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        if(retry == retryMin) { requestedAt = now; }
        bool const left = sendBroadcast(unspecified);""",
        'new': """        requestedAt = now;
        bool const left = sendBroadcast(unspecified);""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "the rebinding counts its lease from T1's renewal (Dhcp.hpp sendExtend)",
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        if(retry == retryMin) { requestedAt = now; }
        awaitResponse(now, retry);""",
        'new': """        if(retry == retryMin && state == State::renewing) { requestedAt = now; }
        awaitResponse(now, retry);""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "the rebinding keeps the renewal's xid (Dhcp.hpp service, T2)",
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """                xid   = newXid(now);
                retry = retryMin;
                sendExtend(now);""",
        'new': """                retry = retryMin;
                sendExtend(now);""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'renewal and rebinding copies wait the bare interval (Dhcp.hpp sendExtend)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        if(retry == retryMin) { requestedAt = now; }
        awaitResponse(now, retry);""",
        'new': """        if(retry == retryMin) { requestedAt = now; }
        responseTimeoutAt = now + retry;""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "the renewal's copies wait the bare interval (Dhcp.hpp sendExtend)",
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        if(retry == retryMin) { requestedAt = now; }
        awaitResponse(now, retry);""",
        'new': """        if(retry == retryMin) { requestedAt = now; }
        if(state == State::renewing) {
            responseTimeoutAt = now + retry;
        } else {
            awaitResponse(now, retry);
        }""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "the renewal's first copy waits the bare interval (Dhcp.hpp sendExtend)",
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        if(retry == retryMin) { requestedAt = now; }
        awaitResponse(now, retry);""",
        'new': """        if(retry == retryMin) { requestedAt = now; }
        if(state == State::renewing && retry == retryMin) {
            responseTimeoutAt = now + retry;
        } else {
            awaitResponse(now, retry);
        }""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "only the renewal's first copy is randomized (Dhcp.hpp sendExtend)",
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        if(retry == retryMin) { requestedAt = now; }
        awaitResponse(now, retry);""",
        'new': """        if(retry == retryMin) { requestedAt = now; }
        if(state == State::renewing && retry != retryMin) {
            responseTimeoutAt = now + retry;
        } else {
            awaitResponse(now, retry);
        }""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "the renewal's 64 s copies wait the bare interval (Dhcp.hpp sendExtend)",
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        if(retry == retryMin) { requestedAt = now; }
        awaitResponse(now, retry);""",
        'new': """        if(retry == retryMin) { requestedAt = now; }
        if(state == State::renewing && retry == retryMax) {
            responseTimeoutAt = now + retry;
        } else {
            awaitResponse(now, retry);
        }""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "the rebinding's copies wait the bare interval (Dhcp.hpp sendExtend)",
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        if(retry == retryMin) { requestedAt = now; }
        awaitResponse(now, retry);""",
        'new': """        if(retry == retryMin) { requestedAt = now; }
        if(state == State::rebinding) {
            responseTimeoutAt = now + retry;
        } else {
            awaitResponse(now, retry);
        }""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "the rebinding's first copy waits the bare interval (Dhcp.hpp sendExtend)",
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        if(retry == retryMin) { requestedAt = now; }
        awaitResponse(now, retry);""",
        'new': """        if(retry == retryMin) { requestedAt = now; }
        if(state == State::rebinding && retry == retryMin) {
            responseTimeoutAt = now + retry;
        } else {
            awaitResponse(now, retry);
        }""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "only the rebinding's first copy is randomized (Dhcp.hpp sendExtend)",
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        if(retry == retryMin) { requestedAt = now; }
        awaitResponse(now, retry);""",
        'new': """        if(retry == retryMin) { requestedAt = now; }
        if(state == State::rebinding && retry != retryMin) {
            responseTimeoutAt = now + retry;
        } else {
            awaitResponse(now, retry);
        }""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "the rebinding's 64 s copies wait the bare interval (Dhcp.hpp sendExtend)",
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        if(retry == retryMin) { requestedAt = now; }
        awaitResponse(now, retry);""",
        'new': """        if(retry == retryMin) { requestedAt = now; }
        if(state == State::rebinding && retry == retryMax) {
            responseTimeoutAt = now + retry;
        } else {
            awaitResponse(now, retry);
        }""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the question for a held lease waits the bare interval (Dhcp.hpp sendVerify)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        awaitResponse(now, retry);
        retry = (retry * 2 > retryMax) ? retryMax : retry * 2;""",
        'new': """        responseTimeoutAt = now + retry;
        retry             = (retry * 2 > retryMax) ? retryMax : retry * 2;""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "the question's first copy waits the bare interval (Dhcp.hpp sendVerify)",
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        awaitResponse(now, retry);
        retry = (retry * 2 > retryMax) ? retryMax : retry * 2;""",
        'new': """        if(retry == retryMin) {
            responseTimeoutAt = now + retry;
        } else {
            awaitResponse(now, retry);
        }
        retry = (retry * 2 > retryMax) ? retryMax : retry * 2;""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "only the question's first copy is randomized (Dhcp.hpp sendVerify)",
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        awaitResponse(now, retry);
        retry = (retry * 2 > retryMax) ? retryMax : retry * 2;""",
        'new': """        if(retry != retryMin) {
            responseTimeoutAt = now + retry;
        } else {
            awaitResponse(now, retry);
        }
        retry = (retry * 2 > retryMax) ? retryMax : retry * 2;""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "the question's 64 s copies wait the bare interval (Dhcp.hpp sendVerify)",
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        awaitResponse(now, retry);
        retry = (retry * 2 > retryMax) ? retryMax : retry * 2;""",
        'new': """        if(retry == retryMax) {
            responseTimeoutAt = now + retry;
        } else {
            awaitResponse(now, retry);
        }
        retry = (retry * 2 > retryMax) ? retryMax : retry * 2;""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "restart() keeps the last OFFER's server (Dhcp.hpp restart)",
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        server = std::nullopt;
        drv.arp.endProbe();""",
        'new': """        drv.arp.endProbe();""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "after an OFFER a stranger's NAK is taken (Dhcp.hpp pollAck)",
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        if(state == State::requesting && server && fromServer && *fromServer != *server) {""",
        'new': """        if(type != DHCPMessageType::nak && state == State::requesting && server && fromServer
           && *fromServer != *server) {""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "a NAK's server identifier is not read (Dhcp.hpp pollAck)",
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        if(type == DHCPMessageType::nak) {
            (void)dhcpParse<DHCPMessageType::nak>(reply, msg.xid, fields);
        } else if(!isAck) {""",
        'new': """        if(type != DHCPMessageType::nak && !isAck) {""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "the named server screens REBINDING's answers too (Dhcp.hpp pollAck)",
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        if(state == State::requesting && server && fromServer && *fromServer != *server) {""",
        'new': """        if((state == State::requesting || state == State::rebinding) && server && fromServer
           && *fromServer != *server) {""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the named server screens the question for a held lease too (Dhcp.hpp pollAck)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        if(state == State::requesting && server && fromServer && *fromServer != *server) {""",
        'new': """        if((state == State::requesting || state == State::verifying) && server && fromServer
           && *fromServer != *server) {""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "an ACK without a server identifier is the last OFFER's server's (Dhcp.hpp pollAck)",
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """          = fromServer.value_or(state == State::requesting ? server.value_or(sender) : sender);""",
        'new': """          = fromServer.value_or(server.value_or(leaseServer.value_or(unspecified)));
        (void)sender;""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "an ACK without a server identifier is nobody's (Dhcp.hpp pollAck)",
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """          = fromServer.value_or(state == State::requesting ? server.value_or(sender) : sender);""",
        'new': """          = fromServer.value_or(state == State::requesting ? server.value_or(unspecified)
                                                            : unspecified);
        (void)sender;""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "an ACK without a server identifier is the sender's after an OFFER too (Dhcp.hpp pollAck)",
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """          = fromServer.value_or(state == State::requesting ? server.value_or(sender) : sender);""",
        'new': """          = fromServer.value_or(sender);""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "an ACK without a server identifier is the named server's outside REQUESTING too (Dhcp.hpp pollAck)",
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """          = fromServer.value_or(state == State::requesting ? server.value_or(sender) : sender);""",
        'new': """          = fromServer.value_or(server.value_or(sender));""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "after an OFFER a stranger's NAK is no answer (Dhcp.hpp pollAck)",
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        answered();

        // After an OFFER the answer""",
        'new': """        if(isAck) { answered(); }

        // After an OFFER the answer""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    # RENEWING and REBINDING: section 4.1's doubling while it climbs, then the larger of its 64 s and half the time
    # left until T2 / the lease's end (waitHalfTheTimeLeft); the question of a new attachment keeps the doubling.
    {
        'name': 'half the time left from the first copy on, no doubling first (Dhcp.hpp waitHalfTheTimeLeft)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        if(retry != retryMax) { return; }
""",
        'new': """""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the renewal halves the time left from its first copy on (Dhcp.hpp waitHalfTheTimeLeft)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        if(retry != retryMax) { return; }""",
        'new': """        if(retry != retryMax && state != State::renewing) { return; }""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the rebinding halves the time left from its first copy on (Dhcp.hpp waitHalfTheTimeLeft)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        if(retry != retryMax) { return; }""",
        'new': """        if(retry != retryMax && state != State::rebinding) { return; }""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the doubling gives way to the half at 32 s (Dhcp.hpp waitHalfTheTimeLeft)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        if(retry != retryMax) { return; }""",
        'new': """        if(retry < retryMax / 2) { return; }""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the doubling alone, never half the time left (Dhcp.hpp sendExtend)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        awaitResponse(now, retry);
        waitHalfTheTimeLeft(now);
""",
        'new': """        awaitResponse(now, retry);
""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the renewal never halves the time left (Dhcp.hpp waitHalfTheTimeLeft)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        if(over.count() > 0) { responseTimeoutAt += over / 2; }""",
        'new': """        if(over.count() > 0 && state != State::renewing) { responseTimeoutAt += over / 2; }""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the rebinding never halves the time left (Dhcp.hpp waitHalfTheTimeLeft)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        if(over.count() > 0) { responseTimeoutAt += over / 2; }""",
        'new': """        if(over.count() > 0 && state != State::rebinding) { responseTimeoutAt += over / 2; }""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the half shortens the wait below the ceiling (Dhcp.hpp waitHalfTheTimeLeft)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        if(over.count() > 0) { responseTimeoutAt += over / 2; }""",
        'new': """        if(over.count() < 0) { responseTimeoutAt += over / 2; }""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the half is added whether or not it is longer (Dhcp.hpp waitHalfTheTimeLeft)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        if(over.count() > 0) { responseTimeoutAt += over / 2; }""",
        'new': """        responseTimeoutAt += over / 2;""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the whole time left, not half of it (Dhcp.hpp waitHalfTheTimeLeft)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        if(over.count() > 0) { responseTimeoutAt += over / 2; }""",
        'new': """        if(over.count() > 0) { responseTimeoutAt += over; }""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the ceiling taken off once, not twice (Dhcp.hpp waitHalfTheTimeLeft)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        auto const over = until - now - 2 * retryMax;""",
        'new': """        auto const over = until - now - retryMax;""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'half the time left is not randomized (Dhcp.hpp waitHalfTheTimeLeft)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        if(over.count() > 0) { responseTimeoutAt += over / 2; }""",
        'new': """        if(over.count() > 0) { responseTimeoutAt = now + (until - now) / 2; }""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "the renewal halves the time to the lease's end, not to T2 (Dhcp.hpp waitHalfTheTimeLeft)",
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        time_point const until = state == State::renewing ? rebindAt : leaseExpiresAt.at();""",
        'new': """        time_point const until = leaseExpiresAt.at();""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "the rebinding halves the time to T2, not to the lease's end (Dhcp.hpp waitHalfTheTimeLeft)",
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        time_point const until = state == State::renewing ? rebindAt : leaseExpiresAt.at();""",
        'new': """        time_point const until = rebindAt;""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the question of a new attachment halves the time left (Dhcp.hpp sendVerify)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        NET_LOG_D("dhcp: attached anew, asking for {}", drv.host.ip.octets);
        awaitResponse(now, retry);""",
        'new': """        NET_LOG_D("dhcp: attached anew, asking for {}", drv.host.ip.octets);
        awaitResponse(now, retry);
        waitHalfTheTimeLeft(now);""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
]

# Neighbour cache: unreachability detection by default, frames from an address that went dropped, a poisoned
# ARP reply let go (NeighborCache.hpp).
MUTANTS += [
    {
        'name': 'service drops nothing whose source went',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '''            if(!parked.used || self.dropFromGoneSource(parked)) { continue; }''',
        'new': '''            if(!parked.used) { continue; }''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'an answer releases a frame whose source went',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '''            if(dropFromGoneSource(*oldest)) { continue; }''',
        'new': '''''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the drop is not counted',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '''        ++host().stats.neighborParkedSourceGone;
        parked.frame = Packet<Traits>{};''',
        'new': '''        parked.frame = Packet<Traits>{};''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the dropped frame keeps its place',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '''        ++host().stats.neighborParkedSourceGone;
        parked.frame = Packet<Traits>{};
        parked.used  = false;
        return true;''',
        'new': '''        ++host().stats.neighborParkedSourceGone;
        parked.frame = Packet<Traits>{};
        return true;''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'an IPv4 source is never gone',
        'file': 'src/kvasir/Net/Host.hpp',
        'old': '''        return !source.isUnspecified() && !isOurUnicast(IpAddr{source});
    }
''',
        'new': '''        return false;
    }
''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'an IPv4 source is always gone',
        'file': 'src/kvasir/Net/Host.hpp',
        'old': '''        return !source.isUnspecified() && !isOurUnicast(IpAddr{source});
    }
''',
        'new': '''        return true;
    }
''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'an IPv4 source is read from the destination',
        'file': 'src/kvasir/Net/Host.hpp',
        'old': '''type == EtherType::arp ? 14 : 12;''',
        'new': '''type == EtherType::arp ? 14 : 16;''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'onLinkLost clears the ARP cache before the addresses',
        'file': 'src/kvasir/Net/NetStack.hpp',
        'old': '''        tcp.abortAll(now);
        if constexpr(hasDhcp) {''',
        'new': '''        tcp.abortAll(now);
        arp.clear();
        if constexpr(hasDhcp) {''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'service looks at a gone source only when the frame retries',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '''            if(!parked.used || self.dropFromGoneSource(parked)) { continue; }''',
        'new': '''            if(!parked.used
               || (now >= parked.nextRetry && self.dropFromGoneSource(parked))) { continue; }''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'a new attachment leaves a renewal in its long wait (the old code)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': 'case State::rebinding: askAgainFromTheStart(now, now + firstRequestDelay); break;',
        'new': 'case State::rebinding: break;',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'a confirm leaves a renewal in its long wait',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '        if(state == State::bound) { renewAt = now; }\n        askAgainFromTheStart(now, now);',
        'new': '        if(state == State::bound) { renewAt = now; }',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the asking again keeps the exchange',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '        xid   = newXid(now);\n        retry = std::chrono::seconds{0};',
        'new': '        (void)now;\n        retry = std::chrono::seconds{0};',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the asking again also inside the first rungs',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': 'if(retry != retryMax || responseTimeoutAt <= first + retryMax) { return; }',
        'new': 'if(responseTimeoutAt <= first) { return; }',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the asking again waits out the wait it is in',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '        responseTimeoutAt = first;\n    }',
        'new': '        (void)first;\n    }',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the asking again goes on doubling',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': 'retry = retry == std::chrono::seconds{0}\n                    ? retryMin\n                    : ((retry * 2 > retryMax) ? retryMax : retry * 2);',
        'new': 'retry = (retry * 2 > retryMax) ? retryMax : retry * 2;',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the asking again leaves the rebinding in its wait',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': 'if(state != State::renewing && state != State::rebinding) { return; }',
        'new': 'if(state != State::renewing) { return; }',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    # The test link's responder (NeighborResponder, test/net/HostEnvironment.hpp): what this test needs of the
    # peer that answers the stack's ARP requests and Neighbor Solicitations, each call site on its own.
    {
        'name': "the board's responder sees no frame",
        'file': 'test/net/test_dhcp_client.cpp',
        'old': '''        neighbors.look(d);
''',
        'new': '''''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "the board's tick hands no answer to the stack",
        'file': 'test/net/test_dhcp_client.cpp',
        'old': '''        neighbors.answer(stack);
        FuzzClock::advance(by);''',
        'new': '''        FuzzClock::advance(by);''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the granting server answers for no address',
        'file': 'test/net/test_dhcp_client.cpp',
        'old': '''        neighbors.answerFor(IpAddr{serverIp}, serverMac);
''',
        'new': '''''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the other server answers for no address',
        'file': 'test/net/test_dhcp_client.cpp',
        'old': '''        neighbors.answerFor(IpAddr{otherServerIp}, otherServerMac);
''',
        'new': '''''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    # RFC 2131 section 4.4.5: the fuzz of T1 and T2 the server did not send (DhcpClient::timerFuzz, commit).
    {
        'name': "the client's T1 is not fuzzed (Dhcp.hpp commit)",
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        if(!t1Given) { t1 -= timerFuzz(lease, draw); }
""",
        'new': """""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "the client's T2 is not fuzzed (Dhcp.hpp commit)",
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """                t2 -= timerFuzz(lease, draw >> 16U);
""",
        'new': """""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "the server's T1 is fuzzed too (Dhcp.hpp commit)",
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        if(!t1Given) { t1 -= timerFuzz(lease, draw); }""",
        'new': """        { t1 -= timerFuzz(lease, draw); }""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "the server's T2 is fuzzed too (Dhcp.hpp commit)",
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        if(!t2Given) {
            // T2 drawn from""",
        'new': """        if(!t2Given || g.t2 != Seconds32{0}) {
            // T2 drawn from""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'T1 is fuzzed upwards (Dhcp.hpp commit)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        if(!t1Given) { t1 -= timerFuzz(lease, draw); }""",
        'new': """        if(!t1Given) { t1 += timerFuzz(lease, draw); }""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'T2 is fuzzed upwards (Dhcp.hpp commit)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """                t2 -= timerFuzz(lease, draw >> 16U);""",
        'new': """                t2 += timerFuzz(lease, draw >> 16U);""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the fuzz is 1/8 of the lease (Dhcp.hpp timerFuzz)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        return std::chrono::milliseconds{static_cast<std::int64_t>((scaled * 125U) >> 17U)};""",
        'new': """        return std::chrono::milliseconds{static_cast<std::int64_t>((scaled * 125U) >> 16U)};""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the fuzz is 1/32 of the lease (Dhcp.hpp timerFuzz)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        return std::chrono::milliseconds{static_cast<std::int64_t>((scaled * 125U) >> 17U)};""",
        'new': """        return std::chrono::milliseconds{static_cast<std::int64_t>((scaled * 125U) >> 18U)};""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the fuzz is scaled in 32 bits (Dhcp.hpp timerFuzz)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        std::uint64_t const scaled = static_cast<std::uint64_t>(lease.count()) * (draw & 0xFFFFU);""",
        'new': """        std::uint64_t const scaled = lease.count() * static_cast<std::uint32_t>(draw & 0xFFFFU);""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the fuzz takes 15 bits of the draw (Dhcp.hpp timerFuzz)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        std::uint64_t const scaled = static_cast<std::uint64_t>(lease.count()) * (draw & 0xFFFFU);""",
        'new': """        std::uint64_t const scaled = static_cast<std::uint64_t>(lease.count()) * (draw & 0x7FFFU);""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'T1 and T2 are one fuzz (Dhcp.hpp commit)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """                t2 -= timerFuzz(lease, draw >> 16U);""",
        'new': """                t2 -= timerFuzz(lease, draw);""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the fuzz is drawn without the key (Dhcp.hpp commit)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        std::uint64_t const draw = keyedDraw(drv.host.secret, requestedAt, timerFuzzSalt);""",
        'new': """        std::uint64_t const draw = keyedDraw(SecretKey{}, requestedAt, timerFuzzSalt);""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the fuzz is drawn without the time (Dhcp.hpp commit)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        std::uint64_t const draw = keyedDraw(drv.host.secret, requestedAt, timerFuzzSalt);""",
        'new': """        std::uint64_t const draw = keyedDraw(drv.host.secret, time_point{}, timerFuzzSalt);""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "a server's T2 is screened against the drawn T1 (Dhcp.hpp commit)",
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """        bool const t2Given = g.t2 != Seconds32{0} && g.t2 < lease && g.t2 > t1;""",
        'new': """        bool const t2Given = g.t2 != Seconds32{0} && g.t2 < lease
                          && g.t2 > t1 - timerFuzz(lease, keyedDraw(drv.host.secret, requestedAt, timerFuzzSalt));""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    # A T2 the client draws comes from (T1 + the margin, 7/8], the margin 1/16 of the lease and at least the first
    # retransmission's wait: narrowed by a server's T1 past 3/4, lateRebinding's at or past 13/16 (commit).
    {
        'name': "a server's T1 at or past 13/16 keeps the drawn T2 when after it, the old rule (Dhcp.hpp commit)",
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """            if(room.count() <= 0) {""",
        'new': """            if(t2 <= t1) {""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "a server's T1 exactly at 13/16 leaves T2 at 7/8 (Dhcp.hpp commit)",
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """            if(room.count() <= 0) {""",
        'new': """            if(room.count() < 0) {""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'T2 after a late T1 is half way to the end (LeaseTimers.hpp lateRebinding)',
        'file': 'src/kvasir/Net/LeaseTimers.hpp',
        'old': """std::chrono::milliseconds           t2   = lease - left / 4;""",
        'new': """std::chrono::milliseconds           t2   = lease - left / 2;""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "T2 keeps no margin after a server's T1 (Dhcp.hpp commit)",
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """            std::chrono::milliseconds const room = t2 - t1 - renewalMargin(whole, firstWaitMax);""",
        'new': """            std::chrono::milliseconds const room = t2 - t1;""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "a server's T1 past 3/4 does not narrow T2's range (Dhcp.hpp commit)",
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """            } else if(room < whole / 16) {""",
        'new': """            } else if(room < whole / 16 && room.count() < 0) {""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "a server's T1 below 3/4 widens T2's range below 13/16 (Dhcp.hpp commit)",
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """            } else if(room < whole / 16) {""",
        'new': """            } else if(room < whole / 8) {""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the narrowed T2 range takes 15 bits of the draw (Dhcp.hpp commit)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """(room.count() * static_cast<std::int64_t>((draw >> 16U) & 0xFFFFU)) >> 16U};""",
        'new': """(room.count() * static_cast<std::int64_t>((draw >> 16U) & 0x7FFFU)) >> 16U};""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the narrowed T2 range is twice the room (Dhcp.hpp commit)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """(room.count() * static_cast<std::int64_t>((draw >> 16U) & 0xFFFFU)) >> 16U};""",
        'new': """(room.count() * static_cast<std::int64_t>((draw >> 16U) & 0xFFFFU)) >> 15U};""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the narrowed T2 is fuzzed upwards (Dhcp.hpp commit)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """                t2 -= std::chrono::milliseconds{
                  (room.count()""",
        'new': """                t2 += std::chrono::milliseconds{
                  (room.count()""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "a drawn T2 keeps 1/16 of the lease alone after T1 (Dhcp.hpp commit)",
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """room = t2 - t1 - renewalMargin(whole, firstWaitMax);""",
        'new': """room = t2 - t1 - whole / 16;""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "the first wait is without its jitter (Dhcp.hpp firstWaitMax)",
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """firstWaitMax = retryMin + std::chrono::seconds{1};""",
        'new': """firstWaitMax = retryMin;""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "a late T2 keeps the wait without its jitter (Dhcp.hpp commit)",
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """lateRebinding(whole, t1, t2, firstWaitMax);""",
        'new': """lateRebinding(whole, t1, t2, retryMin);""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "a late T2 may be before 7/8 (Dhcp.hpp commit)",
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """lateRebinding(whole, t1, t2, firstWaitMax);""",
        'new': """lateRebinding(whole, t1, t1, firstWaitMax);""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "the margin is 1/16 of the lease alone (LeaseTimers.hpp renewalMargin)",
        'file': 'src/kvasir/Net/LeaseTimers.hpp',
        'old': """if(share.count() < firstWait.count()) { return firstWait; }""",
        'new': """if(share.count() < firstWait.count() - firstWait.count()) { return firstWait; }""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "the margin is the first wait alone (LeaseTimers.hpp renewalMargin)",
        'file': 'src/kvasir/Net/LeaseTimers.hpp',
        'old': """share = lease / 16;""",
        'new': """share = lease / 4096;""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "the margin is the shorter of the two (LeaseTimers.hpp renewalMargin)",
        'file': 'src/kvasir/Net/LeaseTimers.hpp',
        'old': """if(share.count() < firstWait.count()) { return firstWait; }""",
        'new': """if(share.count() > firstWait.count()) { return firstWait; }""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "the 1/16 never yields to the first wait (LeaseTimers.hpp lateRebinding)",
        'file': 'src/kvasir/Net/LeaseTimers.hpp',
        'old': """if(left.count() < (margin + firstWait).count()) { margin = firstWait; }""",
        'new': """if(left.count() < (margin - margin).count()) { margin = firstWait; }""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "the 1/16 takes the rebinding's first wait (LeaseTimers.hpp lateRebinding)",
        'file': 'src/kvasir/Net/LeaseTimers.hpp',
        'old': """if(left.count() < (margin + firstWait).count()) { margin = firstWait; }""",
        'new': """if(left.count() < margin.count()) { margin = firstWait; }""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "the 1/16 yields with a first wait left behind it (LeaseTimers.hpp lateRebinding)",
        'file': 'src/kvasir/Net/LeaseTimers.hpp',
        'old': """if(left.count() < (margin + firstWait).count()) { margin = firstWait; }""",
        'new': """if(left.count() <= (margin + firstWait).count()) { margin = firstWait; }""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "T2 is put at the lease's end (LeaseTimers.hpp lateRebinding)",
        'file': 'src/kvasir/Net/LeaseTimers.hpp',
        'old': """if(t2.count() < after.count() && (after + rebindingLeast).count() <= lease.count()) {""",
        'new': """if(t2.count() < after.count() && (after + rebindingLeast * 0).count() <= lease.count()) {""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "the first wait yields with a second left behind it (LeaseTimers.hpp lateRebinding)",
        'file': 'src/kvasir/Net/LeaseTimers.hpp',
        'old': """if(t2.count() < after.count() && (after + rebindingLeast).count() <= lease.count()) {""",
        'new': """if(t2.count() < after.count() && (after + rebindingLeast).count() < lease.count()) {""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "a late T2 is the margin after T1, three quarters or not (LeaseTimers.hpp lateRebinding)",
        'file': 'src/kvasir/Net/LeaseTimers.hpp',
        'old': """if(t2.count() < after.count() && (after + rebindingLeast).count() <= lease.count()) {""",
        'new': """if(t2.count() != after.count() && (after + rebindingLeast).count() <= lease.count()) {""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "a late T2 keeps no margin, three quarters alone (LeaseTimers.hpp lateRebinding)",
        'file': 'src/kvasir/Net/LeaseTimers.hpp',
        'old': """after = t1 + margin;""",
        'new': """after = t1 + margin - margin;""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "a late T2 is not held at the usual one (LeaseTimers.hpp lateRebinding)",
        'file': 'src/kvasir/Net/LeaseTimers.hpp',
        'old': """if(t2.count() < usual.count()) { t2 = usual; }""",
        'new': """if(usual.count() < t1.count() && t2.count() < usual.count()) { t2 = usual; }""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "a server's T2 at the lease's end is taken (Dhcp.hpp commit)",
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """g.t2 < lease && g.t2 > t1;""",
        'new': """g.t2 <= lease && g.t2 > t1;""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': "a server's T2 at its T1 is taken (Dhcp.hpp commit)",
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': """g.t2 < lease && g.t2 > t1;""",
        'new': """g.t2 < lease && g.t2 >= t1;""",
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'a lease without a router is refused',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''        if(!(mask && ownIp)) {''',
        'new': '''        if(!(gw && mask && ownIp)) {''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'a lease without a router keeps the gateway of the one before',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''        granted.gateway = gw.value_or(Gateway{});''',
        'new': '''        granted.gateway = gw.value_or(drv.host.gateway);''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the resolver outlives its lease',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''        if(dnsFromLease) { drv.host.dnsServer = unspecified; }
''',
        'new': '''''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the end of a lease takes the resolver the application wrote',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''        if(dnsFromLease) { drv.host.dnsServer = unspecified; }
''',
        'new': '''        drv.host.dnsServer = unspecified;
''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'a lease that names no resolver keeps the one of the lease before',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''        if(g.hasDns || dnsFromLease) {''',
        'new': '''        if(g.hasDns) {''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'a lease that names no resolver takes the one the application wrote',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''        if(g.hasDns || dnsFromLease) {''',
        'new': '''        {''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    # The wait before the first question on a link that came up (LeaseTimers.hpp, firstQuestion).
    {
        'name': 'the first DISCOVER goes at once',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''firstQuestion(newXid(now)));''',
        'new': '''firstRequestDelay);''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'a client whose link came back waits as long as a new one',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''                       : previousIp    ? farEndUp
''',
        'new': '''                       : previousIp    ? firstQuestion(newXid(now))
''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'every client asks at the same time',
        'file': 'src/kvasir/Net/LeaseTimers.hpp',
        'old': '''    return farEndUp
         + std::chrono::milliseconds{static_cast<std::int64_t>(
           draw % static_cast<std::uint64_t>((most - farEndUp).count() + 1))};
''',
        'new': '''    (void)draw;
    (void)most;
    return farEndUp;
''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the first question may go at once',
        'file': 'src/kvasir/Net/LeaseTimers.hpp',
        'old': '''farEndUp{200};''',
        'new': '''farEndUp{0};''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'the first question may wait two seconds',
        'file': 'src/kvasir/Net/LeaseTimers.hpp',
        'old': '''most{1000};''',
        'new': '''most{2000};''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'a restart leaves the address of its lease with the host (Dhcp.hpp restart)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''        if(leaseExpiresAt.set()) { drv.host.ip = unspecified; }''',
        'new': '''''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'a restart takes the address only from a client that counts as bound (Dhcp.hpp restart)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''        if(leaseExpiresAt.set()) { drv.host.ip = unspecified; }''',
        'new': '''        if(ready()) { drv.host.ip = unspecified; }''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
    {
        'name': 'a restart takes an address no lease brought (Dhcp.hpp restart)',
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''        if(leaseExpiresAt.set()) { drv.host.ip = unspecified; }''',
        'new': '''        drv.host.ip = unspecified;''',
        'target': 'test_dhcp_client',
        'command': ['{build}/net/test_dhcp_client'],
    },
]

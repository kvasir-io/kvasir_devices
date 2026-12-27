"""Mutants the test `test_sim_addresses` has to notice (tools/net_mutate.py)."""


def _mutant(name, file, old, new, profile='squatter'):
    return {
        'name': name,
        'file': file,
        'old': old,
        'new': new,
        'target': 'test_sim_addresses',
        'command': ['{build}/net/test_sim_addresses', '--profile', profile],
    }


def _drop_each(name, file, old, new):
    return {
        'name': 'drop each: ' + name,
        'file': file,
        'old': old,
        'new': new,
        'target': 'test_sim_addresses',
        'command': ['{build}/net/test_sim_addresses', '--drop-each'],
    }


MUTANTS = [
    _mutant('squatter: an assigned address is used untested', 'src/kvasir/Net/Dhcpv6.hpp',
            '''            drv.host.v6DhcpTentative = true;''',
            '''            drv.host.v6DhcpTentative = false;'''),
    _mutant('squatter: a Decline names no address', 'src/kvasir/Net/Dhcpv6.hpp',
            '''            std::ranges::copy((givingUp ? givenUp : drv.host.v6Dhcp).bytes,''',
            '''            std::ranges::copy(drv.host.v6Dhcp.bytes,'''),
    _mutant('squatter: the server keeps a declined address in its pool', 'src/kvasir/Net/Dhcpv6Server.hpp',
            '''                        leases.decline(*index, now + declinePoison);''',
            '''                        leases.release(*index);'''),
    _mutant('squatter: a conflict on the assigned address is not noted', 'src/kvasir/Net/Slaac.hpp',
            '''            host().v6DhcpConflict = true;''',
            '''            host().v6DhcpConflict = false;'''),
    _mutant('squatter: a duplicate address probe for an address of ours is not answered',
            'src/kvasir/Net/Icmpv6.hpp',
            '''                if(!ipv6.replyBudget.allow(now)) { return; }''',
            '''                if(srcaddr.isUnspecified()) { return; }'''),
    # The resolver asking from 0.0.0.0 after a lease ran out (189 and 242 of 'everything' when the class was found,
    # 236 of 'loss 20 %' until the DHCP timer fuzz moved the draws) pins no seed now: with the guard off no seed of
    # 1..600 of 'loss 20 %' or 'everything' fails. Its mutants in test_udp_port and test_host_services hold it.
    # RFC 2131 section 3.1, step 5: without the REQUEST's copies a host at 20 % loss can be left without a lease
    # for 600 s. The client as it was: one REQUEST, on the DISCOVER's interval. Its copies alone taken out leave the
    # first wait 4 s, and a seed another run that need not fail. The seeds: tools/net_find_seeds.py.
    {
        'name': "loss 20 %: the REQUEST after an OFFER is sent once, on the DISCOVER's interval",
        'file': 'src/kvasir/Net/Dhcp.hpp',
        'old': '''        requestCopiesLeft = requestRetransmissions;
        awaitResponse(now, requestWait());''',
        'new': '''        awaitResponse(now, retry);''',
        'target': 'test_sim_addresses',
        'command': ['{build}/net/test_sim_addresses', '--profile', 'loss 20 %',
                    '--seed', '136', '--seed', '160', '--seed', '303'],
    },
    # Seed 209 of 'everything' once lost a lease to an ARP answer with a flipped sender address, believed for its
    # whole 60 s by stations without unreachability detection. On the current draws no seed of 'everything' up to
    # 1200 fails with the detection switched off (Sizing::neighborReachability), so no seed judges that switch; what
    # holds the detection's bound is NeighborCheck, and the two stack mutants below show it.
    # The stack's side of the same: a poisoned entry in use that nothing ends. A frame sent confirming its neighbour
    # keeps a host on an address an ARP packet named long after ReachableTime and the probes: WireCheck's frame to a
    # hardware address named a minute before.
    {
        'name': 'everything: a frame sent confirms its neighbour',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '''            if(!entry->reach.probeAt.set() && !reachable(*entry, now)) {
                entry->reach.reachableUntil = now;
                entry->reach.probeAt        = now + Policy::delayFirstProbe;
                entry->reach.probes         = 0;
            }''',
        'new': '''            confirmEntry(*entry, now);''',
        'target': 'test_sim_addresses',
        'command': ['{build}/net/test_sim_addresses', '--profile', 'everything',
                    '--seed', '149', '--seed', '204', '--seed', '556'],
    },
    # NeighborCheck's wiring into the simulation (watchNeighbors, received, sent): a cache that probes three times too
    # often still ends a poisoned entry - every visit comes back exact, the lease holds, and what fails the seed is
    # the router's frames to the false address long after the answer that named it.
    {
        'name': 'everything: an entry nobody answers is probed six times before it is dropped',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '''        if(entry.reach.probes >= Policy::maxProbes) {''',
        'new': '''        if(entry.reach.probes >= Policy::maxProbes + 3) {''',
        'target': 'test_sim_addresses',
        'command': ['{build}/net/test_sim_addresses', '--profile', 'everything',
                    '--seed', '35', '--seed', '94', '--seed', '233'],
    },
    # Seed 2 of 'loss 20 %' (42 when the class was found, 72 until round four's merge, 149 until the DHCP timer fuzz,
    # 11 until the retransmission timer's restart of RFC 6298 section 5.7 moved the draws; visit 8 runs out): the
    # wire lost six SYNs of a visit, and a connect bounded by a minute ran out (one in 7 800 at 20 % loss). The
    # visits as they were: a minute to connect.
    {
        'name': "loss 20 %: a visit's connect given up after a minute",
        'file': 'test/net/test_sim_addresses.cpp',
        'old': '''    static constexpr std::chrono::milliseconds connectTimeout{0};''',
        'new': '''    static constexpr std::chrono::milliseconds connectTimeout{60000};''',
        'target': 'test_sim_addresses',
        'command': ['{build}/net/test_sim_addresses', '--profile', 'loss 20 %', '--seed', '37', '--seed', '905'],
    },
    # With the stack's SYN budget a visit's connect may take minutes: the two faults the visits first found still
    # leave a visit without its bytes inside the wire's limit.
    _mutant('a DHCPv6 address answers no Neighbor Solicitation', 'src/kvasir/Net/Icmpv6.hpp',
            '''             && (target == host.v6LinkLocal || host.ownsV6(target) || host.ownsDhcpV6(target));''',
            '''             && (target == host.v6LinkLocal || host.ownsV6(target));''',
            profile='clean'),
    _mutant('a SYN|ACK leaves from the address source selection picks', 'src/kvasir/Net/Tcp.hpp',
            '''        return sendRawSegment(half.localIp(),''',
            '''        return sendRawSegment(host().sourceFor(half.remoteIp),''',
            profile='clean'),
    # ... and a fault that only slows a handshake past a minute is the wire's to explain (Visits::unexplainedHandshake):
    # the budget alone passed it on every seed. Its twin, a lost SYN|ACK repeated after a minute, no seed shows now:
    # a repeated SYN draws the SYN|ACK again and restarts the handshake's timer, so a client that goes on asking is
    # answered whatever that timer waits (no seed of 1..600 of 'loss 20 %' or 1..300 of 'everything' fails with it).
    # test_tcp_discards holds it (testARepeatedSynRestartsTheHandshakesTimer).
    _mutant("a lost SYN is repeated after a minute (the timer's start without a round trip)",
            'src/kvasir/Net/TcpCongestion.hpp',
            '''                                      Traits::tcpRtoStart,
''',
            '''                                      Traits::tcpRtoMax,
''',
            profile='loss 20 %'),
]

# What explains a slow handshake (Visits::unexplainedHandshake), its pieces asked on every run.
_ADDR = 'test/net/test_sim_addresses.cpp'


def _check(name, old, new):
    return {
        'name': 'the check: ' + name,
        'file': _ADDR,
        'old': old,
        'new': new,
        'target': 'test_sim_addresses',
        'command': ['{build}/net/test_sim_addresses', '--profile', 'clean', '--seed', '1'],
    }


MUTANTS += [
    _check('a handshake of exactly a minute needs explaining',
           '''    return took <= slowHandshake || !seen.heldAllAlong || seen.misled''',
           '''    return took < slowHandshake || !seen.heldAllAlong || seen.misled'''),
    _check('one frame fewer explains it',
           '''        || seen.spoiled >= explainingFrames;''',
           '''        || seen.spoiled + 1 >= explainingFrames;'''),
    _check('one frame more is needed',
           '''        || seen.spoiled >= explainingFrames;''',
           '''        || seen.spoiled > explainingFrames;'''),
    _check('a damaged ARP message explains nothing',
           '''    return took <= slowHandshake || !seen.heldAllAlong || seen.misled''',
           '''    return took <= slowHandshake || !seen.heldAllAlong'''),
    _check('an address let go of explains nothing',
           '''    return took <= slowHandshake || !seen.heldAllAlong || seen.misled''',
           '''    return took <= slowHandshake || seen.misled'''),
    _check('a damaged Neighbor Discovery message is taken for a misleading one',
           '''[[nodiscard]] bool isArp(std::span<std::byte const> frame) { return typeOf(frame) == 0x0806U; }''',
           '''[[nodiscard]] bool isArp(std::span<std::byte const> frame) {
    return typeOf(frame) == 0x0806U || isNeighborDiscovery(frame);
}'''),
    _check("an ARP message's sender is not looked at",
           '''            return holdsAt(frame, arpSenderIp, ip) || holdsAt(frame, arpTargetIp, ip);''',
           '''            return holdsAt(frame, arpTargetIp, ip);'''),
    _check("an ARP message's target is not looked at",
           '''            return holdsAt(frame, arpSenderIp, ip) || holdsAt(frame, arpTargetIp, ip);''',
           '''            return holdsAt(frame, arpSenderIp, ip);'''),
    _check('any IPv4 protocol is taken for TCP',
           '''        return typeOf(frame) == 0x0800U && octet(frame, ipv4Protocol) == protocolTcp''',
           '''        return typeOf(frame) == 0x0800U'''),
    _check('IPv4 TCP from the address is not counted',
           '''            && (holdsAt(frame, ipv4Source, ip) || holdsAt(frame, ipv4Dest, ip));''',
           '''            && holdsAt(frame, ipv4Dest, ip);'''),
    _check('Neighbor Discovery for the address is not counted',
           '''    if(isNeighborDiscovery(frame)) { return holdsAt(frame, ndTarget, ip); }''',
           '''    if(isNeighborDiscovery(frame)) { return false; }'''),
    _check('IPv6 TCP to the address is not counted',
           '''        && (holdsAt(frame, ipv6Source, ip) || holdsAt(frame, ipv6Dest, ip));''',
           '''        && holdsAt(frame, ipv6Source, ip);'''),
    # The wiring: without the wire's word, seed 2's handshake of over a minute is unexplained.
    {
        'name': 'the check: the wire is not asked what it spoiled',
        'file': _ADDR,
        'old': '''        visits.spoiled(frame, damaged);
''',
        'new': '',
        'target': 'test_sim_addresses',
        'command': ['{build}/net/test_sim_addresses', '--profile', 'loss 20 %', '--seed', '37', '--seed', '905'],
    },
]

# The wait for the visits (visitTrouble): the bytes within the wire's limit, then every connection ended within
# closeLimit, each half on its own. The full run holds the three deterministic visits and the seeds that once failed.
_HARNESS = 'test/net/test_sim_addresses.cpp'
_FULL_RUN = ['{build}/net/test_sim_addresses']
_FIXED_MINUTE = {
    'old': '''constexpr std::chrono::milliseconds closeLimit
  = StackTraits::tcpUserTimeout + StackTraits::tcpFinWait2 + StackTraits::tcpTimeWait;''',
    'new': '''constexpr std::chrono::milliseconds closeLimit = std::chrono::seconds{60};''',
}
MUTANTS += [
    {'name': 'visits: the closes get the fixed minute they had', 'file': _HARNESS, **_FIXED_MINUTE,
     'target': 'test_sim_addresses', 'command': _FULL_RUN},
    # No seed pins it on its own since round four's merge (no seed of 1..300 of 'loss 20 %', 'loss 5 %' or
    # 'everything' fails with the old minute, nor once DHCPv4 drew the renewal times the server did not send): the full
    # run's deterministic 61 s close holds it.
    {'name': 'visits: the wait stops once the bytes are back', 'file': _HARNESS,
     'old': '''    (void)run(wire, closeLimit, pass, [&] { return visits.ended(); }, 1);
''',
     'new': '',
     'target': 'test_sim_addresses', 'command': _FULL_RUN},
    {'name': 'visits: the wait for the closes stops halfway to closeLimit', 'file': _HARNESS,
     'old': '''    (void)run(wire, closeLimit, pass, [&] { return visits.ended(); }, 1);''',
     'new': '''    (void)run(wire, closeLimit / 2, pass, [&] { return visits.ended(); }, 1);''',
     'target': 'test_sim_addresses', 'command': _FULL_RUN},
    {'name': 'visits: a connection still open at closeLimit is not named', 'file': _HARNESS,
     'old': '''                     + (jobs_[i]->ended()''',
     'new': '''                     + (jobs_[i]->started()''',
     'target': 'test_sim_addresses', 'command': _FULL_RUN},
    {'name': "visits: bytes back after the wire's limit count", 'file': _HARNESS,
     'old': '''    if(back && visits.allRight()) { return end; }''',
     'new': '''    if(visits.allRight()) { return end; }''',
     'target': 'test_sim_addresses', 'command': _FULL_RUN},
    # What the wait is for: a FIN that is never sent again leaves the close to the user timeout, and the visit
    # ends failed.
    {'name': 'loss 20 %: a lost FIN is not sent again on the retransmission timer', 'file': 'src/kvasir/Net/Tcp.hpp',
     'old': '''                if(handedOn(
                     emit(connection, tcp_flag::fin | tcp_flag::ack, connection.finSeq, {}, now))
                   && connection.rtoRecovery)
                {
                    connection.repairNext = connection.finSeq + 1U;
                }''',
     'new': '''                sendAck(connection, now);''',
     'target': 'test_sim_addresses',
     'command': ['{build}/net/test_sim_addresses', '--profile', 'loss 20 %', '--seeds', '1', '10']},
]

# Seed 4 of 'loss 20 %' (the repeat cut short by black-hole detection whose acknowledgement echoed the original's
# TSval, Tcp::recordRepeat) pins nothing since round four's merge: no seed of 1..300 of 'loss 20 %', 'loss 5 %' or
# 'everything' fails without the fix. Its mutants in test_tcp_discards, test_tcp_options, test_tcp_side_channel and
# fuzz_tcp hold it.

# Neighbour cache: unreachability detection by default, frames from an address that went dropped, a poisoned
# ARP reply let go (NeighborCache.hpp).
MUTANTS += [
    {
        'name': 'detection off by default',
        'file': 'src/kvasir/Net/NetTraits.hpp',
        'old': '''    static constexpr bool                      neighborReachability = true;''',
        'new': '''    static constexpr bool                      neighborReachability = false;''',
        'target': 'test_sim_addresses',
        'command': ['{build}/net/test_sim_addresses', '--profile', 'poisoned'],
    },
    {
        'name': 'demandDetection is ignored',
        'file': 'test/net/SimNet.hpp',
        'old': '''.detection         = Traits::neighborReachability || demandDetection,''',
        'new': '''.detection         = Traits::neighborReachability && demandDetection,''',
        'target': 'test_sim_addresses',
        'command': ['{build}/net/test_sim_addresses', '--profile', 'poisoned'],
    },
    {
        'name': 'the wire does not tamper',
        'file': 'test/net/SimWire.hpp',
        'old': '''                if(tamper_) {
                    tamper_(port,
                            std::span<std::byte>{buffer_}.first(static_cast<std::size_t>(count)));
                }''',
        'new': '''''',
        'target': 'test_sim_addresses',
        'command': ['{build}/net/test_sim_addresses', '--profile', 'poisoned'],
    },
    {
        'name': 'an unanswered neighbour is never dropped',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '''        if(entry.reach.probes >= Policy::maxProbes) {''',
        'new': '''        if(false) {''',
        'target': 'test_sim_addresses',
        'command': ['{build}/net/test_sim_addresses', '--profile', 'poisoned'],
    },
    {
        'name': 'a neighbour given up stays in use',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '''            ++self.host_.get().stats.neighborUnreachable;
            entry.valid = false;''',
        'new': '''            ++self.host_.get().stats.neighborUnreachable;
            entry.reach = {};''',
        'target': 'test_sim_addresses',
        'command': ['{build}/net/test_sim_addresses', '--profile', 'poisoned'],
    },
    # One frame lost (--drop-each): each conversation's retransmission held to its RFC's interval. B068's shape: a
    # lost OFFER that costs 8 s where RFC 2131 section 4.1 says 4 +- 1.
    _drop_each('a DHCPv4 client that waits 8 s before its first retransmission', 'src/kvasir/Net/Dhcp.hpp',
               '''    static constexpr std::chrono::seconds retryMin{4};''',
               '''    static constexpr std::chrono::seconds retryMin{8};'''),
    _drop_each('a DHCPv6 client that waits 2 s before its first retransmission', 'src/kvasir/Net/Dhcpv6.hpp',
               '''    static constexpr std::chrono::seconds retryMin{1};''',
               '''    static constexpr std::chrono::seconds retryMin{2};'''),
    # RFC 2131 section 3.1, step 2: the offered address held for its client (DhcpServer::offerHold). Offered to the
    # next client too, three that DISCOVER together were offered one address and two NAKed; one REQUEST lost then
    # met a second NAK and the client's wait after two in a row: its lease 8.2 s late (seed 1, frame 61, when found).
    _drop_each('the server offers an address it has just offered to another client', 'src/kvasir/Net/DhcpServer.hpp',
               '''                if(!leases.used(*i, now)) {
                    leases.commit(*i,
                                  req->mac,
                                  now + std::min<std::chrono::seconds>(offerHold, cfg.leaseTime));
                }''',
               ''''''),
    _drop_each('Router Solicitations twice RTR_SOLICITATION_INTERVAL apart', 'src/kvasir/Net/Slaac.hpp',
               '''                nextAt = now + Traits::slaacRsRetry;''',
               '''                nextAt = now + (2 * Traits::slaacRsRetry);'''),
    # The router answers names and the time in this run: a lost query costs the resolver's retransmission interval
    # (RFC 1035 section 4.2.1), a lost time request its timeout and RFC 4330 section 10's 15 s.
    _drop_each('a resolver that asks again after twice dnsTimeout', 'src/kvasir/Net/Dns.hpp',
               '''        q.retryAt = now + Traits::dnsTimeout * (1U << std::min<unsigned>(q.tries - 1U, 3U));''',
               '''        q.retryAt = now + Traits::dnsTimeout * (2U << std::min<unsigned>(q.tries - 1U, 3U));'''),
    _drop_each('a time client that asks again a poll interval after a lost reply (the old code)',
               'src/kvasir/Net/Sntp.hpp',
               '''            nextQuery_ = now + std::min(retry_, Traits::sntpPoll);''',
               '''            nextQuery_ = now + Traits::sntpPoll;'''),
]

# Seed 58 of 'loss 20 %' (found on the merge of round four: a SYN sent three times answered with the echo of its first
# copy, the host's first sample stretched to 9 s, its lost FIN again past the router's FIN-WAIT-2) pins nothing on the
# current draws: with echoBeforeTheLastSyn off no seed of 1..600 of 'loss 20 %' or 1..300 of 'everything' or 'loss 5 %'
# fails. Its mutants in test_tcp_handshake_rtt hold it.

# C01: the network changes while transfers run (changeCell), judged by the rules TCP keeps when an address goes.
MUTANTS += [
    _mutant('changes: a connection on an address that went goes on', 'src/kvasir/Net/Tcp.hpp',
            '            if(connection.state == TcpState::closed || holdsLocal(connection.localIp())) {',
            '            if(true) {', profile='changes'),
    _mutant('changes: a withdrawn prefix takes the address at once (no two hours)', 'src/kvasir/Net/Slaac.hpp',
            '        if(remaining <= twoHours) { return; }',
            '        if(remaining <= twoHours) {\n            entry.validUntil = validUntil;\n            return;\n        }',
            profile='changes'),
    _mutant('changes: black-hole detection halves the segment size at every timeout', 'src/kvasir/Net/Tcp.hpp',
            '            } else if(connection.retries == blackHoleRetries && connection.mss > minProbeMss) {\n',
            '            } else if(connection.retries >= blackHoleRetries && connection.mss > minProbeMss) {\n'
            '                connection.mss = std::max<std::uint16_t>(static_cast<std::uint16_t>(connection.mss / 2),\n'
            '                                                         minProbeMss);\n',
            profile='changes'),
    _mutant('changes: the flows of an address that went are still judged', 'test/net/test_sim_addresses.cpp',
            '                host->forgetFlowsOf(*lost);\n', '', profile='changes'),
    _mutant('changes: a NAK to a renewal is ignored (the address goes when its lease runs out)',
            'src/kvasir/Net/Dhcp.hpp',
            '''            NET_LOG_W("dhcp: NAK - address withdrawn, starting over");''',
            '''            if(state == State::renewing || state == State::rebinding) { return; }
            NET_LOG_W("dhcp: NAK - address withdrawn, starting over");''', profile='changes'),
    _mutant('changes: a renewal answered with another address keeps the old one', 'src/kvasir/Net/Dhcpv6.hpp',
            '            Listed const granted = held.present ? held : offered;',
            '            if(renewing && !held.present) { return; }\n'
            '            Listed const granted = held.present ? held : offered;', profile='changes'),
]

# The log gate per case (test/net/shims/uc_log/uc_log.hpp): the squatter's lines counted at its cell.
MUTANTS += [
    _mutant('a DHCPv6 address found taken is said twice', 'src/kvasir/Net/Slaac.hpp',
            '            NET_LOG_W("dhcpv6: DAD conflict on {} - it will be declined", address);',
            '            NET_LOG_W("dhcpv6: DAD conflict on {} - it will be declined", address);\n'
            '            NET_LOG_W("dhcpv6: DAD conflict on {} - said again", address);'),
]


# What explains a connection that ended early, and what a node said in its log (explained(TcpCloseReason, ...),
# Verdicts): the pieces on every run, then the stack ending things early on the seeds that need the explanation.
def _seed(name, file, old, new, *seeds):
    return {
        'name': name,
        'file': file,
        'old': old,
        'new': new,
        'target': 'test_sim_addresses',
        'command': ['{build}/net/test_sim_addresses', '--profile', 'loss 20 %',
                    *(argument for seed in seeds for argument in ('--seed', str(seed)))],
    }


_FIN_LOST = '''        return allBack && !seen.finArrived && seen.hostsFin.inVain(failedAt);'''
_IN_VAIN = '''        return last && end - *last <= 2 * longestGap && wait <= within;'''
MUTANTS += [
    _check('a side that stopped asking is excused', _IN_VAIN,
           _IN_VAIN.replace(' && end - *last <= 2 * longestGap', '')),
    _check('a question that arrived needs no answer', _IN_VAIN,
           _IN_VAIN.replace('wait <= within', 'wait <= within + 8760h')),
    _check('an answer however late will do',
           '''        if(waiting) { longestWait = std::max(longestWait, now - *waiting); }
''', '''        (void)now;
'''),
    _check('a FIN that arrived is passed over', _FIN_LOST,
           _FIN_LOST.replace('!seen.finArrived && ', '')),
    _check('FIN-WAIT-2 ended with bytes missing is explained', _FIN_LOST,
           _FIN_LOST.replace('allBack && !seen.finArrived', '!(allBack && seen.finArrived)')),
    _check('a user timeout a moment early is explained',
           '''end - *gaveUp.heardAt >= HostConfig::Traits::tcpUserTimeout''',
           '''end - *gaveUp.heardAt >= HostConfig::Traits::tcpUserTimeout - 1s'''),
    _check('what follows a reset is still counted',
           '''        if(hostsReset) { return; }
''', ''),
    _check('a keep-alive probe is taken for an acknowledgement',
           '''        if(probe) { return; }
''', '''        (void)probe;
'''),
    _check("the router's silence is asked where the host gave up",
           '''hosts ? seen.host : seen.router;''',
           '''hosts ? seen.router : seen.host;'''),
    # The user timeout ending a connection at half its time: seed 294 showed it until the draws moved. It is held by
    # test_tcp_active_open's testAPeerThatNeverLetsUsDeliverIsGivenUpOn, which draws nothing.
    _seed('loss 20 %, seed 439: FIN-WAIT-2 ends on the first pass', 'src/kvasir/Net/Tcp.hpp',
          '''                if(connection.timeWaitDeadline.reached(now)) {
                    ++host().stats.tcpFinWait2Timeouts;''',
          '''                if(connection.timeWaitDeadline.reached(now + Traits::tcpFinWait2)) {
                    ++host().stats.tcpFinWait2Timeouts;''', 439),
    # In the full run, whose close with the router's frames lost for 32 s needs the FIN more often: no draw moves that
    # one. Seed 1358 on its own no longer shows it.
    {'name': 'a FIN is sent again once and no more', 'file': 'src/kvasir/Net/Tcp.hpp',
     'old': '''                if(handedOn(
                     emit(connection, tcp_flag::fin | tcp_flag::ack, connection.finSeq, {}, now))
                   && connection.rtoRecovery)
                {
                    connection.repairNext = connection.finSeq + 1U;
                }''',
     'new': '''                if(connection.retries <= 1) {
                    emit(connection, tcp_flag::fin | tcp_flag::ack, connection.finSeq, {}, now);
                }''',
     'target': 'test_sim_addresses', 'command': _FULL_RUN},
    _seed('loss 20 %: a link is called silent before the last probe is out', 'src/kvasir/Net/LinkSilence.hpp',
          '''        if(probesOut_ < probeCount) {''',
          '''        if(probesOut_ == 0) {''', 3, 5, 16),
    _seed('loss 20 %: a lease is let go at seven eighths', 'src/kvasir/Net/Dhcp.hpp',
          '''        leaseExpiresAt = requestedAt + lease;''',
          '''        leaseExpiresAt = requestedAt + lease * 7 / 8;''', 16, 42, 57),
    # The check giving a DHCP answer the time of an acknowledgement (inVain() after 500 ms): seed 2633 showed it until the
    # draws moved, none of 1 to 6000 does now. It makes the check speak too early, never too late.
    _seed('loss 20 %: the check counts a lease from the last copy of its request', _ADDR,
          ''' && !answers(frame, requests_[i])) {''', ''') {''', 3884),
]

"""Mutants the test `test_dhcpv6_client` has to notice (tools/net_mutate.py)."""

_DHCPV6 = 'src/kvasir/Net/Dhcpv6.hpp'
_LEASE_TIMERS = 'src/kvasir/Net/LeaseTimers.hpp'
_HOST = 'src/kvasir/Net/Host.hpp'


def _mutant(name, file, old, new):
    return {
        'name': name,
        'file': file,
        'old': old,
        'new': new,
        'target': 'test_dhcpv6_client',
        'command': ['{build}/net/test_dhcpv6_client'],
    }


MUTANTS = [
    _mutant('an assigned address is used untested', _DHCPV6,
            '''            drv.host.v6DhcpTentative = true;''',
            '''            drv.host.v6DhcpTentative = false;'''),
    _mutant('no duplicate address probe is sent for an assigned address', _DHCPV6,
            '''            probesLeft = Traits::dadTransmits;''',
            '''            probesLeft = 0;'''),
    _mutant('the test of an assigned address takes ten times as long', _DHCPV6,
            '''        return drv.ndp.sendDadProbes(drv.host.v6Dhcp,
                                     probesLeft,
                                     dadUntil,
                                     dadUntil.reached(now),
                                     now + Traits::dadWait);
''',
            '''        return drv.ndp.sendDadProbes(drv.host.v6Dhcp,
                                     probesLeft,
                                     dadUntil,
                                     dadUntil.reached(now),
                                     now + Traits::dadWait * 10);
'''),
    _mutant('a renewed address is tested again', _DHCPV6,
            '''        bool const fresh = !drv.host.v6HasDhcp || drv.host.v6Dhcp != address;''',
            '''        bool const fresh = true;'''),
    _mutant('a Decline is sent five times', _DHCPV6,
            '''    static constexpr std::uint8_t declineMaxTransmits = 4;''',
            '''    static constexpr std::uint8_t declineMaxTransmits = 5;'''),
    _mutant('the Reply to a Decline is not taken', _DHCPV6,
            '''            if(state == State::declining) {''',
            '''            if(state == State::start) {'''),
    _mutant('dhcpv6DeclinesSent is not counted', _DHCPV6,
            '''{ ++drv.host.stats.dhcpv6DeclinesSent; }''',
            '''{ }'''),
    _mutant('a Decline asks for options', _DHCPV6,
            '''type != Dhcpv6MessageType::release && type != Dhcpv6MessageType::decline''',
            '''type != Dhcpv6MessageType::release'''),
    _mutant('a Decline and a Release name the address the host has, which is none', _DHCPV6,
            '''            std::ranges::copy((givingUp ? givenUp : drv.host.v6Dhcp).bytes,''',
            '''            std::ranges::copy(drv.host.v6Dhcp.bytes,'''),
    _mutant('a declined address stays in the host', _DHCPV6,
            '''        givenUp = drv.host.v6Dhcp;
        drv.host.clearV6Dhcp();
        drv.host.dropStagedFromGoneSource();
        dadUntil.clear();''',
            '''        givenUp = drv.host.v6Dhcp;
        drv.host.v6DhcpConflict = false;
        dadUntil.clear();'''),
    _mutant('a released address stays in the host', _DHCPV6,
            '''            givenUp = drv.host.v6Dhcp;
            drv.host.clearV6Dhcp();
            if(sock''',
            '''            givenUp = drv.host.v6Dhcp;
            if(sock'''),
    _mutant('a lease is released in the bound state only', _DHCPV6,
            '''        if(drv.host.v6HasDhcp) {
            givenUp''',
            '''        if(drv.host.v6HasDhcp && state == State::bound) {
            givenUp'''),
    _mutant('a conflict on the assigned address is not noted', 'src/kvasir/Net/Slaac.hpp',
            '''            host().v6DhcpConflict = true;''',
            '''            host().v6DhcpConflict = false;'''),
    _mutant('the address being tested counts as ours', _HOST,
            '''        return v6HasDhcp && !v6DhcpTentative && address == v6Dhcp;''',
            '''        return v6HasDhcp && address == v6Dhcp;'''),
    _mutant('the address being tested is a source of ours', _HOST,
            '''        if(v6HasDhcp && !v6DhcpTentative) { return IpAddr{v6Dhcp}; }''',
            '''        if(v6HasDhcp) { return IpAddr{v6Dhcp}; }'''),
    _mutant('an assigned address stays tentative for ever in the eyes of neighbour discovery', _HOST,
            '''        return (v6HasDhcp && v6DhcpTentative && address == v6Dhcp)''',
            '''        return (v6HasDhcp && address == v6Dhcp)'''),
    _mutant('a packet to the address being tested is taken', 'src/kvasir/Net/Ipv6.hpp',
            '''        if(host().ownsDhcpV6(dst)) { return true; }''',
            '''        if(host().v6HasDhcp && dst == host().v6Dhcp) { return true; }'''),
    _mutant('a solicitation for the address being tested is answered', 'src/kvasir/Net/Icmpv6.hpp',
            '''host.ownsV6(target) || host.ownsDhcpV6(target));''',
            '''host.ownsV6(target) || (host.v6HasDhcp && target == host.v6Dhcp));'''),
    # RFC 8415 sections 6.2 and 18.2.10.1: the valid lifetime is kept, however short; an address with one of 0
    # is discarded, whichever place it has in the IA.
    _mutant('an address with a valid lifetime of 0 is installed (Dhcpv6.hpp onMessage)', _DHCPV6,
            '''                        if(valid == Seconds32{0}) {
                            withdrawn = withdrawn || ours;
                        } else if(ours) {''',
            '''                        if(false) {
                            withdrawn = withdrawn || ours;
                        } else if(ours) {'''),
    _mutant('a held address given a valid lifetime of 0 is kept (Dhcpv6.hpp onMessage)', _DHCPV6,
            '''            } else if(withdrawn) {
                discard(now);
            }''',
            '''            }'''),
    _mutant('an address not held with a valid lifetime of 0 restarts the solicit at once (Dhcpv6.hpp onMessage)',
            _DHCPV6,
            '''                            withdrawn = withdrawn || ours;''',
            '''                            withdrawn = true;'''),
    _mutant('the last IA Address decides: an address withdrawn after the one offered takes it away', _DHCPV6,
            '''            Listed const granted = held.present ? held : offered;
            if(granted.present) {''',
            '''            Listed const granted = held.present ? held : offered;
            if(granted.present && !withdrawn) {'''),
    _mutant('another address listed alive is taken in place of the one held', _DHCPV6,
            '''            Listed const granted = held.present ? held : offered;''',
            '''            Listed const granted = offered.present ? offered : held;'''),
    _mutant('the held address listed alive is not recognised as held', _DHCPV6,
            '''                        bool const ours = holding && address == drv.host.v6Dhcp;''',
            '''                        (void)holding;
                        bool const ours = false;'''),
    # RFC 8415 section 14.1: a server that refuses, an address that is declined - the next SOLICIT waits.
    _mutant('a refused exchange solicits again at once (Dhcpv6.hpp solicitAfterRefusal)', _DHCPV6,
            '''        resendAt = now + jittered(wait, now);''',
            '''        resendAt = now;'''),
    _mutant('the refusal back-off does not grow (Dhcpv6.hpp solicitAfterRefusal)', _DHCPV6,
            '''        if(wait < retryMax) { ++refusals; }''',
            ''''''),
    _mutant('the refusal back-off is not capped at retryMax (Dhcpv6.hpp solicitAfterRefusal)', _DHCPV6,
            '''        wait = std::min(wait, retryMax);''',
            '''        wait = wait * 2;'''),
    _mutant('a NoAddrsAvail Reply solicits again at once', _DHCPV6,
            '''                          std::to_underlying(status));
                solicitAfterRefusal(now);''',
            '''                          std::to_underlying(status));
                serverIdentifier.clear();
                beginExchange(State::soliciting, /*renewal*/ false, now);'''),
    _mutant('the Reply to a Decline solicits again at once', _DHCPV6,
            '''                NET_LOG_D("dhcpv6: decline acknowledged - soliciting again");
                solicitAfterRefusal(now);''',
            '''                NET_LOG_D("dhcpv6: decline acknowledged - soliciting again");
                serverIdentifier.clear();
                beginExchange(State::soliciting, /*renewal*/ false, now);'''),
    _mutant('the back-off does not start again when an address passes its test', _DHCPV6,
            '''                drv.host.v6DhcpTentative = false;
                refusals                 = 0;''',
            '''                drv.host.v6DhcpTentative = false;'''),
    _mutant('the back-off starts again at every address granted, tested or not', _DHCPV6,
            '''        if(!drv.host.v6DhcpTentative) { refusals = 0; }''',
            '''        refusals = 0;'''),
    # RFC 4862 section 5.5.4: the connections on an address that went end with it (Tcp::followAddress).
    _mutant('an address replaced by another at a renewal is not counted as lost (Dhcpv6.hpp install)', _DHCPV6,
            '''        if(fresh) {
            drv.host.clearV6Dhcp();
            drv.host.dropStagedFromGoneSource();
        }''',
            ''''''),
    _mutant('the DHCPv6 address given up is not counted as lost (Host.hpp clearV6Dhcp)', _HOST,
            '''        if(v6HasDhcp) { ++v6AddressesLost; }''',
            ''''''),
    _mutant('TCP does not look at its connections when an IPv6 address went (Tcp.hpp followAddress)',
            'src/kvasir/Net/Tcp.hpp',
            '''        if(host().ip == addressSeen_ && host().v6AddressesLost == v6LostSeen_) { return; }''',
            '''        if(host().ip == addressSeen_) { return; }'''),
    _mutant('valid lifetimes under a minute are an hour again (Dhcpv6.hpp install)', _DHCPV6,
            '''        Seconds32 const valid = validLifetime;''',
            ('        Seconds32 const valid = validLifetime < std::chrono::minutes{1} ? Seconds32{3600}'
             ' : validLifetime;')),
    _mutant('the default T1 is half the lifetime in whole seconds (Dhcpv6.hpp install)', _DHCPV6,
            '''        std::chrono::milliseconds       renew = whole / 2;''',
            '''        std::chrono::milliseconds       renew = std::chrono::milliseconds{valid / 2U};'''),
    # RFC 8415 section 18.2.4: a RENEW at T1, also when the server's T1 is near or past the 0.8 of a T2 not taken, and
    # the margin after it: 1/16 of the lifetime, REN_TIMEOUT at least. The rule itself: LeaseTimers.hpp, all its
    # mutants in test_dhcp_client.py, here those that 10 s in place of 5 could hide.
    _mutant('a late T1 leaves T2 at the 0.8 (Dhcpv6.hpp install)', _DHCPV6,
            '} else if(rebind - renew < renewalMargin(whole, renewTimeout)) {',
            '} else if(rebind - renew < renewalMargin(whole, renewTimeout) && renew > whole) {'),
    _mutant('only a T1 at or past the 0.8 moves T2 (Dhcpv6.hpp install)', _DHCPV6,
            '} else if(rebind - renew < renewalMargin(whole, renewTimeout)) {',
            '} else if(rebind <= renew) {'),
    _mutant('a 0.8 exactly the margin after T1 is moved (Dhcpv6.hpp install)', _DHCPV6,
            '} else if(rebind - renew < renewalMargin(whole, renewTimeout)) {',
            '} else if(rebind - renew <= renewalMargin(whole, renewTimeout)) {'),
    _mutant('the 0.8 stands without 1/16 of the lifetime after T1 (Dhcpv6.hpp install)', _DHCPV6,
            '} else if(rebind - renew < renewalMargin(whole, renewTimeout)) {',
            '} else if(rebind - renew < renewTimeout) {'),
    _mutant('the 0.8 stands without REN_TIMEOUT after T1 (Dhcpv6.hpp install)', _DHCPV6,
            '} else if(rebind - renew < renewalMargin(whole, renewTimeout)) {',
            '} else if(rebind - renew < whole / 16) {'),
    _mutant('a late T2 keeps the first resend of this client, not REN_TIMEOUT (Dhcpv6.hpp install)', _DHCPV6,
            'rebind = lateRebinding(whole, renew, rebind, renewTimeout);',
            'rebind = lateRebinding(whole, renew, rebind, retryMin);'),
    _mutant('a late T2 may be before the 0.8 (Dhcpv6.hpp install)', _DHCPV6,
            'rebind = lateRebinding(whole, renew, rebind, renewTimeout);',
            'rebind = lateRebinding(whole, renew, renew, renewTimeout);'),
    _mutant('REN_TIMEOUT is a second short (Dhcpv6.hpp renewTimeout)', _DHCPV6,
            'renewTimeout{10};',
            'renewTimeout{9};'),
    _mutant("a server's T2 nearer than the margin is replaced (Dhcpv6.hpp install)", _DHCPV6,
            'if(t2 > renew && t2 < valid) {',
            'if(t2 >= renew + renewTimeout && t2 < valid) {'),
    _mutant("a server's T2 at the lifetime's end is taken (Dhcpv6.hpp install)", _DHCPV6,
            'if(t2 > renew && t2 < valid) {',
            'if(t2 > renew && t2 <= valid) {'),
    _mutant("a server's T2 at its T1 is taken (Dhcpv6.hpp install)", _DHCPV6,
            'if(t2 > renew && t2 < valid) {',
            'if(t2 >= renew && t2 < valid) {'),
    _mutant('T2 after a late T1 is half way to the end (LeaseTimers.hpp lateRebinding)', _LEASE_TIMERS,
            'std::chrono::milliseconds           t2   = lease - left / 4;',
            'std::chrono::milliseconds           t2   = lease - left / 2;'),
    _mutant("the 1/16 takes the rebinding's first wait (LeaseTimers.hpp lateRebinding)", _LEASE_TIMERS,
            'if(left.count() < (margin + firstWait).count()) { margin = firstWait; }',
            'if(left.count() < margin.count()) { margin = firstWait; }'),
    _mutant("T2 is put at the lifetime's end (LeaseTimers.hpp lateRebinding)", _LEASE_TIMERS,
            'if(t2.count() < after.count() && (after + rebindingLeast).count() <= lease.count()) {',
            'if(t2.count() < after.count() && (after + rebindingLeast * 0).count() <= lease.count()) {'),
    # What follows a refusal is a fresh exchange: Elapsed Time 0 in its first SOLICIT, a wait drawn per client, and
    # the back-off after a Decline nobody answered too.
    _mutant('the first SOLICIT after a refusal counts its Elapsed Time from the exchange before (Dhcpv6.hpp sendMsg)',
            _DHCPV6,
            '''        if(attempts == 0) { exchangeBegan = now; }\n''',
            ''''''),
    _mutant('the refusal back-off has no jitter (Dhcpv6.hpp solicitAfterRefusal)', _DHCPV6,
            '''        resendAt = now + jittered(wait, now);''',
            '''        resendAt = now + wait;'''),
    _mutant('an unanswered Decline solicits again at once (Dhcpv6.hpp service)', _DHCPV6,
            '''                    NET_LOG_D("dhcpv6: decline unanswered - soliciting again");
                    solicitAfterRefusal(now);''',
            '''                    NET_LOG_D("dhcpv6: decline unanswered - soliciting again");
                    serverIdentifier.clear();
                    beginExchange(State::soliciting, /*renewal*/ false, now);'''),
    # RFC 4291 sections 2.5.2 and 2.7: neither :: nor a group is an address a node may hold.
    _mutant('an IA Address of :: or of a group is offered (the old code)', _DHCPV6,
            '''                        bool const assignable = !address.isUnspecified() && !address.isMulticast();''',
            '''                        bool const assignable = true;'''),
    _mutant('an IA Address of :: is offered', _DHCPV6,
            '''                        bool const assignable = !address.isUnspecified() && !address.isMulticast();''',
            '''                        bool const assignable = !address.isMulticast();'''),
    _mutant('an IA Address of a group is offered', _DHCPV6,
            '''                        bool const assignable = !address.isUnspecified() && !address.isMulticast();''',
            '''                        bool const assignable = !address.isUnspecified();'''),
]

# Neighbour cache: unreachability detection by default, frames from an address that went dropped, a poisoned
# ARP reply let go (NeighborCache.hpp).
MUTANTS += [
    {
        'name': 'service drops nothing whose source went (v6)',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '''            if(!parked.used || self.dropFromGoneSource(parked)) { continue; }''',
        'new': '''            if(!parked.used) { continue; }''',
        'target': 'test_dhcpv6_client',
        'command': ['{build}/net/test_dhcpv6_client'],
    },
    {
        'name': 'an answer releases a frame whose source went (v6)',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '''            if(dropFromGoneSource(*oldest)) { continue; }''',
        'new': '''''',
        'target': 'test_dhcpv6_client',
        'command': ['{build}/net/test_dhcpv6_client'],
    },
    {
        'name': 'an IPv6 source is never gone (DHCPv6)',
        'file': 'src/kvasir/Net/Host.hpp',
        'old': '''            return !source.isUnspecified() && !isOurUnicast(IpAddr{source});
        }''',
        'new': '''            return false;
        }''',
        'target': 'test_dhcpv6_client',
        'command': ['{build}/net/test_dhcpv6_client'],
    },
    {
        'name': 'an IPv6 source is always gone',
        'file': 'src/kvasir/Net/Host.hpp',
        'old': '''            return !source.isUnspecified() && !isOurUnicast(IpAddr{source});
        }''',
        'new': '''            return true;
        }''',
        'target': 'test_dhcpv6_client',
        'command': ['{build}/net/test_dhcpv6_client'],
    },
    {
        'name': 'an IPv6 source is read from the destination',
        'file': 'src/kvasir/Net/Host.hpp',
        'old': '''packet.subspan(8).template first<16>()''',
        'new': '''packet.subspan(24).template first<16>()''',
        'target': 'test_dhcpv6_client',
        'command': ['{build}/net/test_dhcpv6_client'],
    },
    {
        'name': 'service looks at a gone source only when the frame retries (v6)',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '''            if(!parked.used || self.dropFromGoneSource(parked)) { continue; }''',
        'new': '''            if(!parked.used
               || (now >= parked.nextRetry && self.dropFromGoneSource(parked))) { continue; }''',
        'target': 'test_dhcpv6_client',
        'command': ['{build}/net/test_dhcpv6_client'],
    },
    # The test link's responder (NeighborResponder, test/net/HostEnvironment.hpp): what this test needs of the
    # peer that answers the stack's ARP requests and Neighbor Solicitations, each call site on its own.
    {
        'name': "the board's responder sees no frame",
        'file': 'test/net/test_dhcpv6_client.cpp',
        'old': '''        neighbors.look(view);
''',
        'new': '''''',
        'target': 'test_dhcpv6_client',
        'command': ['{build}/net/test_dhcpv6_client'],
    },
    {
        'name': "the board's tick hands no answer to the stack",
        'file': 'test/net/test_dhcpv6_client.cpp',
        'old': '''        neighbors.answer(stack);
        FuzzClock::advance(by);''',
        'new': '''        FuzzClock::advance(by);''',
        'target': 'test_dhcpv6_client',
        'command': ['{build}/net/test_dhcpv6_client'],
    },
    {
        'name': 'the TCP peer answers for no address',
        'file': 'test/net/test_dhcpv6_client.cpp',
        'old': '''        neighbors.answerFor(IpAddr{tcpPeer}, tcpPeerMac);
''',
        'new': '''''',
        'target': 'test_dhcpv6_client',
        'command': ['{build}/net/test_dhcpv6_client'],
    },
    {
        'name': 'the resolver a DHCPv6 server named outlives its address',
        'file': 'src/kvasir/Net/Host.hpp',
        'old': '''        if(v6DnsFromDhcp) { clearV6DnsServer(); }
        if(v6HasDhcp)''',
        'new': '''        if(v6HasDhcp)''',
        'target': 'test_dhcpv6_client',
        'command': ['{build}/net/test_dhcpv6_client'],
    },
    {
        'name': 'a reply that names no resolver keeps the one before',
        'file': 'src/kvasir/Net/Dhcpv6.hpp',
        'old': '''                } else if(drv.host.v6DnsFromDhcp) {
                    drv.host.clearV6DnsServer();
                }''',
        'new': '''                }''',
        'target': 'test_dhcpv6_client',
        'command': ['{build}/net/test_dhcpv6_client'],
    },
    {
        'name': 'a reply that names no resolver takes the one a router advertised',
        'file': 'src/kvasir/Net/Dhcpv6.hpp',
        'old': '''                } else if(drv.host.v6DnsFromDhcp) {''',
        'new': '''                } else {''',
        'target': 'test_dhcpv6_client',
        'command': ['{build}/net/test_dhcpv6_client'],
    },
    {
        'name': 'a DHCPv6 server that is gone keeps the resolver of a router advertisement out',
        'file': 'src/kvasir/Net/Host.hpp',
        'old': '''        v6DnsFromDhcp = false;
    }

    // The DHCPv6 address is gone''',
        'new': '''    }

    // The DHCPv6 address is gone''',
        'target': 'test_dhcpv6_client',
        'command': ['{build}/net/test_dhcpv6_client'],
    },
    # The wait before the first question on a link that came up (LeaseTimers.hpp, firstQuestion).
    {
        'name': 'the first Solicit goes at once',
        'file': 'src/kvasir/Net/Dhcpv6.hpp',
        'old': '''            resendAt = now + firstQuestion(entropy(now));
''',
        'new': '''''',
        'target': 'test_dhcpv6_client',
        'command': ['{build}/net/test_dhcpv6_client'],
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
        'target': 'test_dhcpv6_client',
        'command': ['{build}/net/test_dhcpv6_client'],
    },
    {
        'name': 'the first question may go at once',
        'file': 'src/kvasir/Net/LeaseTimers.hpp',
        'old': '''farEndUp{200};''',
        'new': '''farEndUp{0};''',
        'target': 'test_dhcpv6_client',
        'command': ['{build}/net/test_dhcpv6_client'],
    },
    {
        'name': 'the first question may wait two seconds',
        'file': 'src/kvasir/Net/LeaseTimers.hpp',
        'old': '''most{1000};''',
        'new': '''most{2000};''',
        'target': 'test_dhcpv6_client',
        'command': ['{build}/net/test_dhcpv6_client'],
    },
]

# The CONFIRM after a move (RFC 8415 sections 18.2.3, 18.2.10.3, 18.2.12).
MUTANTS += [
    _mutant('a client switched off asks to confirm', _DHCPV6,
            '''        if(!enabled || !drv.host.v6HasDhcp''',
            '''        if(!drv.host.v6HasDhcp'''),
    _mutant('a move during a renewal asks nothing', _DHCPV6,
            '''        bool const renewal = state == State::requesting && renewing;''',
            '''        bool const renewal = false;'''),
    _mutant('a REQUEST exchange is taken for a renewal', _DHCPV6,
            '''        bool const renewal = state == State::requesting && renewing;''',
            '''        bool const renewal = state == State::requesting;'''),
    _mutant('a second move during the question asks nothing new', _DHCPV6,
            '''(state != State::bound && state != State::confirming && !renewal))''',
            '''(state != State::bound && !renewal))'''),
    _mutant('a move replaces whatever exchange is under way with a CONFIRM', _DHCPV6,
            '''        if(!enabled || !drv.host.v6HasDhcp
           || (state != State::bound && state != State::confirming && !renewal))''',
            '''        (void)renewal;
        if(!enabled || !drv.host.v6HasDhcp)'''),
    _mutant('the first CONFIRM goes at once', _DHCPV6,
            '''        beginExchange(State::confirming, /*renewal*/ false, now);
        resendAt = now + firstQuestion(entropy(now));
''',
            '''        beginExchange(State::confirming, /*renewal*/ false, now);
'''),
    _mutant('the question is over before the first CONFIRM', _DHCPV6,
            '''        exchangeBegan = resendAt;
''', ''''''),
    _mutant('a NotOnLink of an earlier question counts for the next', _DHCPV6,
            '''        notOnLink     = false;
''', ''''''),
    _mutant('a question answered in this pass is asked again and judged', _DHCPV6,
            '''            if(state != State::confirming) { break; }
''', ''''''),
    _mutant('an unanswered question never ends', _DHCPV6,
            '''            if(now - exchangeBegan >= confirmMaxDuration || (notOnLink && now >= resendAt)) {''',
            '''            if(notOnLink && now >= resendAt) {'''),
    _mutant('NotOnLink ends the address at once', _DHCPV6,
            '''(notOnLink && now >= resendAt)) {''',
            '''notOnLink) {'''),
    _mutant('NotOnLink ends the address only when the question is over', _DHCPV6,
            '''(notOnLink && now >= resendAt)) {''',
            '''false) {'''),
    _mutant('an unanswered question ends the address', _DHCPV6,
            '''                if(notOnLink) {''',
            '''                if(notOnLink || attempts != 0) {'''),
    _mutant('CONFIRMs back off as far as Solicits', _DHCPV6,
            '''          = state == State::confirming ? confirmMaxInterval : retryMax;''',
            '''          = retryMax;'''),
    _mutant('a CONFIRM names no address', _DHCPV6,
            '''         || ((type == Dhcpv6MessageType::renew || type == Dhcpv6MessageType::confirm)''',
            '''         || (type == Dhcpv6MessageType::renew'''),
    _mutant('a CONFIRM asks for options', _DHCPV6,
            '''
           && type != Dhcpv6MessageType::confirm)''', ''')'''),
    _mutant('a CONFIRM names the server', _DHCPV6,
            '''sendMsg(now, Dhcpv6MessageType::confirm, /*with_server*/ false,''',
            '''sendMsg(now, Dhcpv6MessageType::confirm, /*with_server*/ true,'''),
    _mutant('any answer but NotOnLink confirms', _DHCPV6,
            '''                if(status == Dhcpv6StatusCode::success) {''',
            '''                if(status != Dhcpv6StatusCode::notOnLink) {'''),
    _mutant('any answer but Success counts as NotOnLink', _DHCPV6,
            '''                } else if(status == Dhcpv6StatusCode::notOnLink) {''',
            '''                } else {'''),
    _mutant('a Reply that comes while bound is taken', _DHCPV6,
            '''            if(state == State::bound) { return; }
            if(state == State::declining) {''',
            '''            if(state == State::declining) {'''),
]

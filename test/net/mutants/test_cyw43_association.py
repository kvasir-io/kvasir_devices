"""Mutants the test `test_cyw43_association` has to notice (tools/net_mutate.py)."""

_RAW = 'src/kvasir/Net/drivers/Cyw43/Cyw43Raw.hpp'
_LL = 'src/kvasir/Net/drivers/Cyw43/Cyw43Ll.hpp'
_SILENCE = 'src/kvasir/Net/LinkSilence.hpp'


def _mutant(name, old, new, file=_RAW):
    return {'name': name, 'file': file, 'old': old, 'new': new, 'target': 'test_cyw43_association',
            'command': ['{build}/net/test_cyw43_association']}


MUTANTS = [
    # The way of an event through the bus.
    _mutant('an event of the receive pump is not handed on',
            '''            if(rx.kind == Kind::event) {
                onEvent(rx.event);''', '''            if(rx.kind == Kind::event) {'''),
    _mutant('an event ahead of an ioctl reply is lost',
            '''                    return true;
                }
                dispatch(pkt);''', '''                    return true;
                }''', _LL),
    _mutant('an event\'s flags are read two octets on',
            'pkt.event.flags  = loadBe<std::uint16_t>(m + 2);',
            'pkt.event.flags  = loadBe<std::uint16_t>(m + 4);', _LL),
    _mutant('an event\'s status is its reason',
            'pkt.event.status = loadBe<std::uint32_t>(m + 8);',
            'pkt.event.status = loadBe<std::uint32_t>(m + 12);', _LL),
    _mutant('an event\'s reason is its status',
            'pkt.event.reason = loadBe<std::uint32_t>(m + 12);',
            'pkt.event.reason = loadBe<std::uint32_t>(m + 8);', _LL),
    _mutant('a control reply is matched to no request',
            'if(age > span) {', 'if(age <= span) {', _LL),
    _mutant('credit the chip grants is not taken', 'if(credit <= 20) { txCredit = p[9]; }',
            'if(credit <= 20) { }', _LL),
    # The join.
    _mutant('the passphrase is not written',
            'if(!open) { writePmk(0); }', 'if(open) { writePmk(0); }'),
    _mutant('the name is put over its length',
            'std::ranges::transform(name.substr(0, 32), request.begin() + 4, [](char character) {',
            'std::ranges::transform(name.substr(0, 32), request.begin(), [](char character) {'),
    _mutant('a join is complete without the keys', 'if(joinFlags == joinAll) {',
            'if((joinFlags | joinKeyed) == joinAll) {'),
    _mutant('a key exchange that timed out waits out the attempt',
            '''                  std::string_view{ev.status == 8 ? " (a wrong passphrase, or a poor link)" : ""});
                pendRejoin = true;
            } else {''',
            '''                  std::string_view{ev.status == 8 ? " (a wrong passphrase, or a poor link)" : ""});
            } else {'''),
    _mutant('a loss recorded before a join ends the new association',
            'if(s == State::joinSsid || s == State::joinWait) { linkLost = false; }', ''),
    _mutant('failed joins never restart the chip', 'if(joinRetries >= retriesBeforeReset) {',
            'if(joinRetries >= retriesBeforeReset + 100) {'),
    _mutant("a link-up ahead of the trigger's reply leaves the old loss standing",
            'if(s == State::joinSsid || s == State::joinWait) { linkLost = false; }',
            'if(s == State::joinWait) { linkLost = false; }'),
    _mutant('a loss in the pass that completes the join is not counted',
            '''                if(linkLost) { ++health_.linkLosses; }
''', ''),
    _mutant('a join that completes is a loss',
            '''                if(linkLost) { ++health_.linkLosses; }''',
            '''                ++health_.linkLosses;'''),
    _mutant('the end that disconnect() asks for is an error',
            '''                to(State::idle);
                if(joining) { leaveOldJoin(); }''',
            '''                if(joining) { leaveOldJoin(); }
                to(State::idle);'''),
    # The running link.
    _mutant('a lost link is not joined again',
            'if(linkLost || pendRejoin) {', 'if(pendRejoin) {'),
    _mutant('a join that was asked for is not made',
            'if(linkLost || pendRejoin) {', 'if(linkLost) {'),
    _mutant('the join follows the loss at once',
            'to(joinedAsGiven() ? State::joinSsid : State::joinCfg, linkLossSettle);',
            'to(joinedAsGiven() ? State::joinSsid : State::joinCfg);'),
    # Another network, or another passphrase, stored while the station was joined.
    _mutant('another network after a lost link is joined with the settings of the one before',
            'to(joinedAsGiven() ? State::joinSsid : State::joinCfg, linkLossSettle);',
            'to(State::joinSsid, linkLossSettle);'),
    _mutant('another passphrase for the same network is no news', '''
                && joined_.passView() == sta_.passView();''', ';'),
    _mutant('another name with the same passphrase is no news',
            'joined_.valid && sta_.valid && joined_.ssidView() == sta_.ssidView()', 'joined_.valid && sta_.valid'),
    _mutant('a join of another network keeps the addresses',
            'if(addressed_ && joined_.ssidView() != sta_.ssidView()) { forgetAddressing(); }', ''),
    _mutant('a join of the same network drops the addresses',
            'if(addressed_ && joined_.ssidView() != sta_.ssidView()) {', 'if(addressed_) {'),
    # connect() while on a network.
    _mutant('the network is left inside connect()',
            'if(s == State::run) {\n                rejoinAt_', 'if(false) {\n                rejoinAt_'),
    _mutant('the network is never left',
            'else if(rejoinAt_ && now >= *rejoinAt_) {', 'else if(false) {'),
    _mutant('it is left at the next poll',
            'else if(rejoinAt_ && now >= *rejoinAt_) {', 'else if(rejoinAt_) {'),
    _mutant('the address of the network left is kept by a held change',
            'if(joined_.ssidView() != sta_.ssidView()) { forgetAddressing(); }\n                to(', 'to('),
    _mutant('a held change outlives the network it was to leave',
            'if(s != State::run) {\n                rejoinAt_.reset();\n            } else if', 'if'),
    _mutant('what a join failed for stands after connect()',
            '''            // What the last attempt failed for says nothing about this one.
            lastJoinError_ = JoinError::none;
''', ''),
    _mutant('a silent link restarts nothing', 'if(stack.silentLinkRestart()) {',
            'if(stack.silentLinkRestart() && false) {'),
    _mutant('no DHCP reply is nothing', '''                ++health_.dhcpSilenceRejoins;''',
            '''                ++health_.dhcpSilenceRejoins;
                return;'''),
    _mutant('the DHCP client is not told of an association',
            'stack.attachedAgain(now);', ''),
    _mutant('a stalled transmitter is left alone', '''                     txStallTimeout);
            restart();''', '''                     txStallTimeout);'''),
    _mutant('a station\'s transmit bound counts the outage before its association',
            '''                // The transmit bound is this association's (see txProgressAt_).
                txProgressAt_.clear();''',
            '''                // The transmit bound is this association's (see txProgressAt_).'''),
    _mutant('an access point\'s transmit bound counts the role switch before it',
            '''                // The transmit bound is this access point's (see txProgressAt_).
                txProgressAt_.clear();''',
            '''                // The transmit bound is this access point's (see txProgressAt_).'''),
    # The silent-link window runs on across a new association on the same network: started again at each one, the
    # DHCP client's silence (which makes one anew) came first every time once both windows were at 8 x.
    _mutant('a new association starts the silent-link window again',
            '''        watching_ = on;
        if(!on) {
            silenced_  = false;
            sending_   = false;
            probesOut_ = 0;
        }''',
            '''        watching_  = on;
        sending_   = false;
        probesOut_ = 0;
        if(!on) { silenced_ = false; }''', _SILENCE),
    _mutant('a roam is not served',
            'if(s == State::run) { serviceRoam(now); }', ''),
    _mutant('a roam is announced once', 'case Due::repeat: stack.announcePresence(now); break;',
            'case Due::repeat: break;'),
    _mutant('the keys do not complete a roam', 'roam_.onKeyed();', ''),
    # The access point.
    _mutant('an access point has no prefix on its link',
            'host.v6Prefix = apV6_;', ''),
    _mutant('an access point reports no group',
            '''                // and the address is announced to them.
                stack.onLinkUp(now);''', '''                // and the address is announced to them.'''),
    _mutant('a rejoined station does not say who it is',
            '''                // loss, is announced with them.
                stack.onLinkUp(now);''', '''                // loss, is announced with them.'''),
    _mutant('a roam is announced four times', 'stack.attachmentChanged(now);',
            'stack.attachmentChanged(now); stack.arp.announce(now);'),
    _mutant('an access point sends as a station',
            'dataItf_                 = apItf;', ''),
    _mutant('an access point asks for a lease',
            'stack.dhcpClient.enabled = false;', ''),
    # The lamp.
    _mutant('the lamp is waited for', '''if(ll.postIovar("gpioout", 1U << 0, ledWanted ? 1U << 0 : 0U)) {
                ledActual = ledWanted;
            }''',
            '(void)ll.iovar("gpioout", 1U << 0, ledWanted ? 1U << 0 : 0U); ledActual = ledWanted;'),
    _mutant('a lamp not taken is forgotten',
            '''if(ll.postIovar("gpioout", 1U << 0, ledWanted ? 1U << 0 : 0U)) {
                ledActual = ledWanted;
            }''',
            '(void)ll.postIovar("gpioout", 1U << 0, ledWanted ? 1U << 0 : 0U); ledActual = ledWanted;'),
    _mutant('the lamp\'s reply ends nothing', '''                        postedId.reset();
                        if(loadLe<std::uint32_t>(cdc + 12) != 0) { ++ioctlFailures_; }''',
            '''                        if(loadLe<std::uint32_t>(cdc + 12) != 0) { ++ioctlFailures_; }''', _LL),
    # What the chip answers an ioctl with (Cyw43Harness.hpp, Firmware::replyStatus).
    _mutant('the interface is not put down before the down-only settings (B094)',
            '''            ll.doIoctl(C::IoctlKind::set, C::Wlc::down, 0);
            applyIovars(busConfig);''', '''            applyIovars(busConfig);'''),
    _mutant('a refused ioctl is a success (B093)',
            'return lastIoctlStatus_ == 0;', 'return true;', _LL),
    _mutant('a refusal is not counted where the reply is read', '''                        ++ioctlFailures_;
                        auto const cmd''', '''                        auto const cmd''', _LL),
    _mutant('a refused setting is counted twice', '''            if(!ll.iovar(table[i].name, table[i].value)) {
                UC_LOG_W''', '''            if(!ll.iovar(table[i].name, table[i].value)) {
                ++health_.ioctlFailures;
                UC_LOG_W'''),
    _mutant('a refused join trigger waits for events that do not come',
            'if(ll.lastIoctlStatus_ != 0) { joinError = JoinError::fail; }', ''),
    _mutant('an unanswered join trigger is a failed attempt',
            'if(ll.lastIoctlStatus_ != 0) { joinError = JoinError::fail; }', 'joinError = JoinError::fail;'),
    _mutant('a refused access point is not restarted', '''                    UC_LOG_W("cyw43: AP bss-up rejected - restarting");
                    restart();''', '''                    UC_LOG_W("cyw43: AP bss-up rejected - restarting");'''),
    _mutant('an authentication that timed out is bad credentials (B086)',
            '} else if(ev.status == 2 || ev.status == 5) {', '} else if(ev.status == 5) {'),
]

# B091: every access point start joined its address's solicited-node group once more, one of four group slots each
# time (testAnAccessPointStartedFiveTimes, by the census).
MUTANTS += [
    _mutant('every access point start joins its solicited-node group again',
            '''                    (void)host.setStaticV6Address(apV6_);''',
            '''                    (void)host.setStaticV6Address(apV6_);
                    (void)stack.joinMulticast(Kvasir::Net::IpAddr{apV6_.solicitedNode()});'''),
]

# A chip that says nothing any more (Cyw43Raw::watchChip, Ll::silent).
MUTANTS += [
    _mutant('one lost reply is a silent chip',
            'silentAfter = 2;', 'silentAfter = 1;', _LL),
    _mutant('three questions before a chip is silent',
            'silentAfter = 2;', 'silentAfter = 3;', _LL),
    _mutant('a frame does not end the count of what stayed unanswered', '''            unanswered_ = 0;
            heard_      = true;
            return parseSdpcm''', '''            heard_      = true;
            return parseSdpcm''', _LL),
    _mutant('a frame is no word of the chip', '''            unanswered_ = 0;
            heard_      = true;
            return parseSdpcm''', '''            unanswered_ = 0;
            return parseSdpcm''', _LL),
    _mutant('a silent chip is asked every setting',
            'if(silent()) { return false; }', '', _LL),
    _mutant('the chip of a restart is as silent as the one before',
            '''            hadPacket   = false;
            unanswered_ = 0;''', '''            hadPacket   = false;''', _LL),
    _mutant('a quiet chip is not asked',
            '(void)ll.getIovar("cur_etheraddr", address);', '(void)address;'),
    _mutant('a link that is up is not watched', '''            watchChip(now);
        }
    }''', '''        }
    }'''),
    _mutant('only a link that is up is watched',
            'if(!ready_) { watchChip(now); }', ''),
    _mutant('a chip without credit is silent at the first question',
            'silent = now - quietSince_ >= askAfter + txStallTimeout;', 'silent = true;'),
    _mutant('a chip without credit is waited for',
            'silent = now - quietSince_ >= askAfter + txStallTimeout;', ''),
    _mutant('the restart for a silence is not told from the others',
            '++health_.silentRestarts;', ''),
    _mutant('joins that failed before a restart count after it',
            'joinRetries = 0;   // they are counted towards a restart', ''),
]

# The join before this one is left first (Cyw43Raw::oldJoinLeft), and the chip's word for it is waited for.
MUTANTS += [
    _mutant('a join is given on top of the one before', 'case OldJoin::held: leaveOldJoin(); break;',
            'case OldJoin::held: oldJoin_ = OldJoin::none; return true;'),
    _mutant('a join does not wait for the chip to have left', '''        oldJoin_ = OldJoin::leaving;
''', '''        oldJoin_ = OldJoin::none;
'''),
    _mutant('the end the chip reports is not taken for its leave',
            'if(ev.type == Event::disassoc) { oldJoin_ = OldJoin::none; }', ''),
    _mutant('a leave the chip says nothing about is waited for without end',
            'if(oldJoin_ == OldJoin::leaving && now >= leaveBy_) {',
            'if(oldJoin_ == OldJoin::leaving && now < leaveBy_ && false) {'),
    _mutant('nobody reads what the chip says while it leaves', '''            pumpRx(now, false);
            if(oldJoin_ == OldJoin::leaving''', '''            if(oldJoin_ == OldJoin::leaving'''),
    _mutant('a leave is waited for no time at all', 'leaveBy_ = Clock::now() + leaveTimeout;',
            'leaveBy_ = Clock::now();'),
    _mutant('a refused leave is waited for', '''Kvasir::CYW43::Wlc::disassoc, 0)) {
            oldJoin_ = OldJoin::none;''', '''Kvasir::CYW43::Wlc::disassoc, 0)) {'''),
    _mutant('a link that ended by itself is left once more',
            'if(linkLost) { oldJoin_ = OldJoin::none; }', ''),
    _mutant('an association that stands is taken for one that ended',
            'if(linkLost) { oldJoin_ = OldJoin::none; }', 'oldJoin_ = OldJoin::none;'),
    _mutant('a restarted chip is told to leave', '''        oldJoin_    = OldJoin::none;
''', ''),
    _mutant('a failed attempt is left only when the next one is due',
            'if(oldJoinLeft(now) && now >= deadline) {', 'if(now >= deadline && oldJoinLeft(now)) {'),
    _mutant('disconnect() forgets an attempt that connect() was about to leave',
            '''
                                  || oldJoin_ == OldJoin::held;''', ';'),
]

# An authentication the chip aborts, and keys that time out.
MUTANTS += [
    _mutant('an aborted authentication is a wrong passphrase', '} else if(ev.status == 4) {',
            '} else if(ev.status == 1004) {'),
    _mutant('an aborted authentication ends the attempt',
            'UC_LOG_W("cyw43: auth aborted by the chip (status {} reason {}) - it tries again",',
            'joinError = JoinError::fail;\n                '
            'UC_LOG_W("cyw43: auth aborted by the chip (status {} reason {}) - it tries again",'),
    _mutant('keys that timed out are a wrong passphrase', '''                pendRejoin = true;
            } else {''', '''                pendRejoin = true;
                joinError  = JoinError::badauth;
            } else {'''),
]

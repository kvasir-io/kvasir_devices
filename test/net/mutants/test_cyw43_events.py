"""Mutants the test `test_cyw43_events` has to notice (tools/net_mutate.py)."""

_RAW = 'src/kvasir/Net/drivers/Cyw43/Cyw43Raw.hpp'


def _mutant(name, old, new):
    return {'name': name, 'file': _RAW, 'old': old, 'new': new, 'target': 'test_cyw43_events',
            'command': ['{build}/net/test_cyw43_events']}


_ICV_LINE = '''            UC_LOG_W(
              "cyw43: a frame failed its integrity check (status {} reason {}) - the association "
              "stands",
              ev.status,
              ev.reason);
'''

MUTANTS = [
    # A frame that failed its integrity check.
    _mutant('an integrity error asks for the join again',
            '''            ++health_.integrityErrors;
''', '''            ++health_.integrityErrors;
            pendRejoin = true;
'''),
    _mutant('an integrity error is a lost link',
            '''            ++health_.integrityErrors;
''', '''            ++health_.integrityErrors;
            linkLost = true;
'''),
    _mutant('an integrity error is not counted',
            '''            ++health_.integrityErrors;
''', ''''''),
    _mutant('an integrity error is not said', _ICV_LINE, ''''''),
    # A lost link.
    _mutant('a link that goes down is not a loss',
            '''(~joinLink);
                    associationEnded();''',
            '''(~joinLink);'''),
    _mutant('every report of one loss is counted',
            '''if(s == State::run && !linkLost) { ++health_.linkLosses; }''',
            '''if(s == State::run) { ++health_.linkLosses; }'''),
    _mutant('the end of a network left on purpose is counted',
            '''if(s == State::run && !linkLost) { ++health_.linkLosses; }''',
            '''if(!linkLost) { ++health_.linkLosses; }'''),
    _mutant('a link that goes down keeps its step of the join',
            '''                    joinFlags &= static_cast<std::uint8_t>(~joinLink);
''', ''''''),
    _mutant('a deauthentication is not a loss',
            '''            associationEnded();
            break;''',
            '''            break;'''),
    _mutant('a loss is not counted',
            '''        if(s == State::run && !linkLost) { ++health_.linkLosses; }
''', ''''''),
    _mutant('a loss is counted again where it is acted on',
            '''                    UC_LOG_E("cyw43: connection lost - rejoining");
''',
            '''                    UC_LOG_E("cyw43: connection lost - rejoining");
                    ++health_.linkLosses;
'''),
    # An end that is no loss.
    _mutant('a client that leaves the access point is a lost link',
            '''            if(isApState(s)) {
                UC_LOG_D("cyw43: a client left''',
            '''            if(isApState(s) && ev.status != 0) {
                UC_LOG_D("cyw43: a client left'''),
    _mutant("the access point's link is the station's",
            '''} else if(isApState(s)) {
                    // The access point's own''',
            '''} else if(isApState(s) && ev.status != 0) {
                    // The access point's own'''),
    _mutant('the end of a network left on purpose is an error',
            '''(s == State::joinWait && (joinFlags & joinLink) != 0);''',
            '''!isApState(s);'''),
    _mutant('the end of the network before is an error of the join that follows',
            '''(s == State::joinWait && (joinFlags & joinLink) != 0);''',
            '''s == State::joinWait;'''),
    _mutant("the end of a join's own association is not said as an error",
            '''return s == State::run || (s == State::joinWait && (joinFlags & joinLink) != 0);''',
            '''return s == State::run;'''),
    _mutant('a disassociation indication is no event of the driver',
            '''        case Event::disassoc:
        case Event::disassocInd:''',
            '''        case Event::disassoc:'''),
    _mutant('a link event that reports a failure is acted on',
            '''        case Event::link:
            if(ev.status == 0) {''',
            '''        case Event::link:
            if(ev.status == 0 || ev.status == 1) {'''),
    # A loss recorded before a join.
    _mutant('a loss recorded before a join ends the new association',
            '''                    if(s == State::joinSsid || s == State::joinWait) { linkLost = false; }
''', ''''''),
    _mutant('any link-up report takes a loss back',
            '''                    if(s == State::joinSsid || s == State::joinWait) { linkLost = false; }''',
            '''                    linkLost = false;'''),
    # The steps of a join, and why one fails.
    _mutant('an authentication sets no step',
            '''                joinFlags |= joinAuth;
''', ''''''),
    _mutant('a link that comes up sets no step',
            '''                    joinFlags |= joinLink;
''', ''''''),
    _mutant('the keys set no step',
            '''                joinFlags |= joinKeyed;
''', ''''''),
    _mutant('an authentication that timed out is bad credentials',
            '''            } else if(ev.status == 2 || ev.status == 5) {''',
            '''            } else if(ev.status == 200 || ev.status == 5) {'''),
    _mutant('an authentication nobody acknowledged is bad credentials',
            '''            } else if(ev.status == 2 || ev.status == 5) {''',
            '''            } else if(ev.status == 2 || ev.status == 500) {'''),
    _mutant('any key exchange that timed out is said to be the passphrase',
            'ev.status == 8 ? "', 'ev.status != 1008 ? "'),
    _mutant('an aborted authentication is bad credentials',
            '} else if(ev.status == 4) {', '} else if(ev.status == 1004) {'),
    _mutant('an aborted authentication is said to have timed out',
            '} else if(ev.status == 2 || ev.status == 5) {',
            '} else if(ev.status == 2 || ev.status == 4 || ev.status == 5) {'),
    _mutant('an unsolicited authentication is bad credentials',
            '''            } else if(ev.status != 6) {   // 6: unsolicited, ignore''',
            '''            } else if(ev.status != 600) {   // 6: unsolicited, ignore'''),
    _mutant('an authentication that was refused is no error',
            '''                joinError = JoinError::badauth;
            }
            break;
        case Event::link:''',
            '''            }
            break;
        case Event::link:'''),
    _mutant('a key exchange that timed out does not ask for the join again',
            '''                  std::string_view{ev.status == 8 ? " (a wrong passphrase, or a poor link)" : ""});
                pendRejoin = true;''',
            '''                  std::string_view{ev.status == 8 ? " (a wrong passphrase, or a poor link)" : ""});
'''),
    _mutant('a key exchange that timed out is not counted',
            '''                ++health_.pskTimeouts;
''', ''''''),
    _mutant('the timeout reason in any state of the supplicant is a timeout',
            '''            } else if((ev.status == 4 || ev.status == 8 || ev.status == 10) && ev.reason == 15) {''',
            '''            } else if(ev.reason == 15) {'''),
    _mutant('any reason in a key exchange state is a timeout',
            '''            } else if((ev.status == 4 || ev.status == 8 || ev.status == 10) && ev.reason == 15) {''',
            '''            } else if(ev.status == 4 || ev.status == 8 || ev.status == 10) {'''),
    _mutant('the first key exchange state is not one of them',
            '''            } else if((ev.status == 4 || ev.status == 8 || ev.status == 10) && ev.reason == 15) {''',
            '''            } else if((ev.status == 8 || ev.status == 10) && ev.reason == 15) {'''),
    _mutant('the last key exchange state is not one of them',
            '''            } else if((ev.status == 4 || ev.status == 8 || ev.status == 10) && ev.reason == 15) {''',
            '''            } else if((ev.status == 4 || ev.status == 8) && ev.reason == 15) {'''),
    _mutant('a network that is not there is a join that failed',
            '''                joinError = (ev.status == 3 && ev.reason == 0) ? JoinError::nonet : JoinError::fail;''',
            '''                joinError = JoinError::fail;'''),
    _mutant('"no networks" with a reason is an absent network',
            '''                joinError = (ev.status == 3 && ev.reason == 0) ? JoinError::nonet : JoinError::fail;''',
            '''                joinError = (ev.status == 3) ? JoinError::nonet : JoinError::fail;'''),
    _mutant('a join that was taken is an error',
            '''        case Event::setSsid:
            if(ev.status != 0) {''',
            '''        case Event::setSsid:
            if(ev.status != 1000) {'''),
    # The end of a scan: "has scanned" is asked of when the last one ended, not of the count of sweeps.
    _mutant('having scanned is the count of sweeps, which wraps',
            'return scanCompletedAt_.set();', 'return scanGeneration_ != 0;'),
    # LogCapture (this test's capture of the driver's lines) hands a warning to the host tests' verdict too.
    {'name': 'LogCapture records a warning but the verdict on warnings never sees it',
     'file': 'test/net/LogCapture.hpp',
     'old': '''    (::UcLogShim::gate.log("warning", #__VA_ARGS__, __FILE__, __LINE__), \\
     ::LogCapture::record(__VA_ARGS__))''',
     'new': '''    (::LogCapture::record(__VA_ARGS__))''',
     'target': 'test_cyw43_events', 'command': ['{build}/net/test_cyw43_events']},
]

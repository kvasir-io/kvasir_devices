"""Mutants the test `test_cyw43_roam` has to notice (tools/net_mutate.py)."""

_ROAM = 'src/kvasir/Net/drivers/Cyw43/Cyw43Roam.hpp'
_LL = 'src/kvasir/Net/drivers/Cyw43/Cyw43Ll.hpp'


def _mutant(name, file, old, new):
    return {'name': name, 'file': file, 'old': old, 'new': new, 'target': 'test_cyw43_roam',
            'command': ['{build}/net/test_cyw43_roam']}


MUTANTS = [
    _mutant('the announcement does not wait for the keys', _ROAM,
            '''        if(secured) {
            state_   = State::keying;''',
            '''        if(secured && false) {
            state_   = State::keying;'''),
    _mutant('no second announcement', _ROAM,
            '''repeatsLeft_ = announcements - 1;''', '''repeatsLeft_ = 0;'''),
    _mutant('the second announcement at once', _ROAM,
            '''            repeatAt_    = now + announceInterval;''', '''            repeatAt_    = now;'''),
    _mutant('a third announcement', _ROAM,
            '''            --repeatsLeft_;
''', ''''''),
    _mutant('keys that report nothing hold the announcement for ever', _ROAM,
            '''        if(state_ == State::keying && now >= waitUntil_) { complete(); }
''', ''''''),
    _mutant('the wait for the keys is the wait for an attempt', _ROAM,
            '''waitUntil_ = now + (state_ == State::keying ? keyWait : attemptWait);''',
            '''waitUntil_ = now + attemptWait;'''),
    _mutant('a failed reassociation is a roam', _ROAM,
            '''            if(event.status != 0) { return abandon(); }
''', ''''''),
    _mutant('an attempt that reports nothing is never given up', _ROAM,
            '''        if(state_ == State::attempting && now >= waitUntil_) {''', '''        if(false) {'''),
    _mutant('any key exchange completes a roam', _ROAM,
            '''        if(state_ == State::keying) { complete(); }''', '''        complete();'''),
    _mutant('a reset keeps the roam', _ROAM,
            '''    void reset() { *this = RoamTracker{}; }''', '''    void reset() {}'''),
    _mutant('a BSSID report alone completes nothing', _ROAM,
            '''            if(state_ == State::attempting) { return arrive(event, secured); }
''', ''''''),
    _mutant('a BSSID report with a failure status is taken', _ROAM,
            '''            if(event.status != 0) { return Step::nothing; }
''', ''''''),
    _mutant('the access point of a reassociation is not kept', _ROAM,
            '''        accessPoint_ = event.address;
        if(secured) {''', '''        (void)event;
        if(secured) {'''),
    _mutant('the access point of a BSSID report is not kept', _ROAM,
            '''            accessPoint_ = event.address;
            return Step::nothing;''', '''            return Step::nothing;'''),
    _mutant('the address is read two octets early', _LL,
            '''std::copy_n(m + 24, pkt.event.address.size(), pkt.event.address.begin());''',
            '''std::copy_n(m + 22, pkt.event.address.size(), pkt.event.address.begin());'''),
    _mutant('the reassociation has another number', _LL,
            '''        reassoc     = 9,''', '''        reassoc     = 10,'''),
    _mutant('the roam being prepared has another number', _LL,
            '''        roamPrep    = 32,''', '''        roamPrep    = 33,'''),
    _mutant('the changed BSSID has another number', _LL,
            '''        bssid       = 125,''', '''        bssid       = 124,'''),
]

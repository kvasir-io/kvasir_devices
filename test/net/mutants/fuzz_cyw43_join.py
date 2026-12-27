"""Mutants the replay of fuzz_cyw43_join has to notice (tools/net_mutate.py).

The replay is what the test suite runs (ctest net_fuzz_fuzz_cyw43_join): the committed seeds once, -runs=0. Each
mutant brings back one of the join's event-ordering bugs; the target's final-state rule judges it, and a hand-made
seed reaches it.
"""

_RAW = 'src/kvasir/Net/drivers/Cyw43/Cyw43Raw.hpp'
REPLAY = ['{repo}/test/net_fuzz/seeds/fuzz_cyw43_join',
          '-runs=0', '-timeout=10', '-rss_limit_mb=2048']


def _mutant(name, old, new):
    return {'name': name, 'file': _RAW, 'old': old, 'new': new, 'target': 'fuzz_cyw43_join',
            'command': ['{build}/net_fuzz/fuzz_cyw43_join', *REPLAY]}


MUTANTS = [
    # hand_auth_timeout_then_the_chips_retry
    _mutant('an authentication that timed out is a wrong passphrase',
            '} else if(ev.status == 2 || ev.status == 5) {', '} else if(ev.status == 5) {'),
    # hand_integrity_error_during_the_join
    _mutant('an integrity error asks for a rejoin', '''            ++health_.integrityErrors;
''', '''            ++health_.integrityErrors;
            pendRejoin = true;
'''),
    # hand_old_loss_after_the_join_began
    _mutant("a loss before the join's link-up stands", 'if(s == State::joinSsid || s == State::joinWait) { linkLost = false; }',
            'if(s == State::run) { linkLost = false; }'),
    # hand_auth_refused (liveness): a refusal that is never retried
    _mutant('a failed join is never retried',
            'auto const wait = joinError == JoinError::badauth ? badAuthBackoff : retryBackoff;',
            'auto const wait = std::chrono::hours{1};'),
]

"""Mutants of the rules RtoAudit judges a repair by, and of F-RTO's verdict, that `test_sim_options_recovery` has to
notice (tools/net_mutate.py)."""

MUTANTS = [
    # A range of seeds for each of these: which seed reaches a rule moves with every change to what the stack sends. Two
    # hundred take a minute with the sanitizers; one or two of them reach the rule. A run past the runner's patience
    # counts as killed and says nothing: look elsewhere (tools/net_mutate.py --patience) before a range is widened.
    # RtoAudit (P10): a duplicate acknowledgement the wire lost, its SACK block past SND.UNA, explains the timeout that
    # waited for it (F-RTO's step 3).
    {
        'name': 'RtoAudit: a lost report past SND.UNA explains nothing',
        'file': 'test/net/RtoAudit.hpp',
        'old': '''std::span{segment.blocks}.first(segment.blockCount),''',
        'new': '''std::span{segment.blocks}.first(segment.rst ? segment.blockCount : 0U),''',
        'target': 'test_sim_options_recovery',
        'command': ['{build}/net/test_sim_options_recovery', '--pair', 'forward RTO, roomy', '--profile', 'everything',
                    '--family', '6', '--seeds', '1', '200'],
    },
    # RtoAudit: a verdict of spurious (F-RTO step 3b, data sent before the timeout reported after it) calls the repair
    # off; the hole below, damaged before that timeout, explains the next one (seed 1790).
    {
        'name': 'RtoAudit: a loss before a timeout declared spurious explains nothing',
        'file': 'test/net/RtoAudit.hpp',
        'old': '''            Time const window = spurious_ != slot.spurious ? slot.answered : slot.since;''',
        'new': '''            Time const window = slot.since;''',
        'target': 'test_sim_options_recovery',
        'command': ['{build}/net/test_sim_options_recovery', '--pair', 'forward RTO, roomy', '--profile', 'everything',
                    '--family', '6', '--seeds', '1780', '30'],
    },
    # F-RTO step 3 waits for the acknowledgement the new data of step 2b draws; that data lost explains the next
    # timeout (onceFailed: forward RTO, roomy, loss 5 %, IPv6, seed 50).
    {
        'name': 'RtoAudit: F-RTO\'s new data lost in step 3 explains nothing',
        'file': 'test/net/RtoAudit.hpp',
        'old': '''if(ours && probing && segment.length != 0 && !after(*probing, segment.seq)) {''',
        'new': '''if(false && ours && probing && segment.length != 0 && !after(*probing, segment.seq)) {''',
        'target': 'test_sim_options_recovery',
        'command': ['{build}/net/test_sim_options_recovery', '--pair', 'forward RTO, roomy', '--profile', 'loss 5 %',
                    '--family', '6', '--seeds', '151', '200'],
    },
    # The next two are rare, one seed in thousands: a range around the seed that found each. The rules are checked
    # without a seed in test_rto_audit (overtakenByLaterData) and test_tcp_window_recovery
    # (testWhatWasReportedBeforeTheTimeoutIsNoNews).
    # An acknowledgement alone that its sender's later data overtook, refused as old (seed 2652; onceFailed's 2703 and
    # 1315 found it with a timer that ran out at the round trip of a steady path).
    {
        'name': 'RtoAudit: an acknowledgement alone its sender\'s later data overtook explains nothing',
        'file': 'test/net/RtoAudit.hpp',
        'old': '''if(std::ranges::find(alone, segment) == alone.end()) { return; }''',
        'new': '''if(std::ranges::find(alone, segment) == alone.end() || true) { return; }''',
        'target': 'test_sim_options_recovery',
        'command': ['{build}/net/test_sim_options_recovery', '--pair', 'forward RTO, roomy', '--profile', 'everything',
                    '--family', '6', '--seeds', '2640', '30'],
    },
    # The stack's own fault behind onceFailed's seed 1279: only RtoAudit sees it, the bytes all arrive.
    {
        'name': 'F-RTO: what was reported before the timeout calls it spurious',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''if(beyond || acked + Sack::sackedBytes(connection) <= state.reported) {''',
        'new': '''if(beyond || (acked == 0 && state.sackedStep <= 0)) {''',
        'target': 'test_sim_options_recovery',
        'command': ['{build}/net/test_sim_options_recovery', '--pair', 'forward RTO, roomy', '--profile', 'everything',
                    '--family', '6', '--seeds', '1265', '30'],
    },
    # And the audit's rule for one overtaken must not excuse a sender that numbers its acknowledgements behind what it
    # has sent: refused all the same, and the timeout stays unexplained.
    {
        'name': 'an acknowledgement alone is numbered at SND.UNA, behind the data in flight',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''             persisting(connection) ? connection.sndNxt : highestSent(connection),''',
        'new': '''             connection.sndUna,''',
        'target': 'test_sim_options_recovery',
        'command': ['{build}/net/test_sim_options_recovery', '--pair', 'forward RTO, roomy', '--profile', 'everything',
                    '--family', '6', '--seeds', '1', '5'],
    },
]

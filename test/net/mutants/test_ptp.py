"""Mutants the test `test_ptp` has to notice (tools/net_mutate.py)."""

MUTANTS = [
    # The sequenceId wrap, 65535 -> 0: a request counter that stops at 65535 reuses its predecessor's number, and a
    # late reply to that one is paired with the new request's t3.
    {
        'name': 'the Delay_Req sequenceId saturates at 65535 (Ptp.hpp sendDelayReq)',
        'file': 'src/kvasir/Net/Ptp.hpp',
        'old': '''        ++delayReqSequence_;''',
        'new': '''        if(delayReqSequence_ != 0xffff) { ++delayReqSequence_; }''',
        'target': 'test_ptp',
        'command': ['{build}/net/test_ptp'],
    },
    # A "newer Sync only" rule without serial arithmetic: Sync 0 after Sync 65535 reads as old.
    {
        'name': 'a one-step Sync numbered below the held one is ignored, unwrapped (Ptp.hpp onEvent)',
        'file': 'src/kvasir/Net/Ptp.hpp',
        'old': '''            if(!t1) { return; }
            syncSequence_     = loadBigEndian<std::uint16_t>(msg, ptp::sequenceOffset);''',
        'new': '''            if(!t1) { return; }
            if(haveSync_ && loadBigEndian<std::uint16_t>(msg, ptp::sequenceOffset) < syncSequence_) { return; }
            syncSequence_     = loadBigEndian<std::uint16_t>(msg, ptp::sequenceOffset);''',
        'target': 'test_ptp',
        'command': ['{build}/net/test_ptp'],
    },
    {
        'name': 'a two-step Sync numbered below the held one is ignored, unwrapped (Ptp.hpp onEvent)',
        'file': 'src/kvasir/Net/Ptp.hpp',
        'old': '''        if((flags & ptp::flagTwoStep) != 0) {''',
        'new': '''        if((flags & ptp::flagTwoStep) != 0) {
            if(haveSync_ && loadBigEndian<std::uint16_t>(msg, ptp::sequenceOffset) < syncSequence_) { return; }''',
        'target': 'test_ptp',
        'command': ['{build}/net/test_ptp'],
    },
]

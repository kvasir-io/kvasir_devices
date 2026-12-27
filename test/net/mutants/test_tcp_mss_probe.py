"""Mutants the test `test_tcp_mss_probe` has to notice (tools/net_mutate.py)."""


def _mutant(name, old, new, file='src/kvasir/Net/Tcp.hpp', target='test_tcp_mss_probe'):
    return {'name': name, 'file': file, 'old': old, 'new': new, 'target': target,
            'command': ['{build}/net/' + target]}


MUTANTS = [
    _mutant('the full size is never tried again',
            '            if(connection.mssProbeAt.reached(now)) { tryFullSegment(connection); }\n', ''),
    _mutant('a kept halving tries the full size again at once',
            '        if(++connection.mssTrialFails < blackHoleRetries) {\n'
            '            connection.mssProbeAt = now;\n            return;\n        }\n',
            '        if(++connection.mssTrialFails < blackHoleRetries) {\n'
            '            connection.mssProbeAt = now;\n            return;\n        }\n'
            '        connection.mssProbeAt = now;\n'),
    _mutant('a lost full-size segment keeps the full size',
            '        connection.mss        = connection.mssProbeFallback;\n', ''),
    _mutant('an acknowledged full-size segment is never taken as success',
            'seqGt(segment.ack, connection.mssProbeSeq + connection.mssProbeFallback)',
            'seqGt(segment.ack, connection.mssProbeSeq + 65535U)'),
    _mutant('a Packet Too Big leaves the full size to be tried',
            '        connection->mssFull       = 0;\n', ''),
    _mutant('a Packet Too Big leaves the size on trial to be tried',
            '        connection->mssOnTrial    = 0;\n', ''),
    # The trial (suspectBlackHole): RFC 8899 section 4.3, MAX_PROBES.
    _mutant('three timeouts in a row halve the size at once (the detector before the trial)',
            '        connection.mssProbeAt = now;\n        ++host().stats.tcpMssTrials;\n',
            '        connection.mssProbeAt = now + Traits::tcpMssProbeInterval;\n'
            '        connection.mssFull    = connection.mssOnTrial;\n        connection.mssOnTrial = 0;\n'
            '        ++host().stats.tcpPathMtuReductions;\n'),
    # A timeout with SND.UNA short of the try (Linux v6.12 tcp_fastretrans_alert: snd_una == probe_seq_start).
    _mutant('a timeout of what went before the try counts as the try lost',
            '        if(seqLt(connection.sndUna, connection.mssProbeSeq)) {\n'
            '            connection.mssProbeAt = now;\n            return;\n        }\n', ''),
    _mutant('a timeout of what went before the try waits an interval for the next',
            '        if(seqLt(connection.sndUna, connection.mssProbeSeq)) {\n'
            '            connection.mssProbeAt = now;\n',
            '        if(seqLt(connection.sndUna, connection.mssProbeSeq)) {\n'
            '            connection.mssProbeAt = now + Traits::tcpMssProbeInterval;\n'),
    _mutant('the first lost try keeps the halving',
            '        if(++connection.mssTrialFails < blackHoleRetries) {',
            '        if(++connection.mssTrialFails < 1U) {'),
    _mutant('the second lost try keeps the halving',
            '        if(++connection.mssTrialFails < blackHoleRetries) {',
            '        if(++connection.mssTrialFails < 2U) {'),
    _mutant('a lost try is never counted: the size stays on trial for good',
            '        if(++connection.mssTrialFails < blackHoleRetries) {',
            '        if(connection.mssTrialFails < blackHoleRetries) {'),
    _mutant('a kept halving is not counted',
            '        connection.mssTrialFails = 0;\n        ++host().stats.tcpPathMtuReductions;\n',
            '        connection.mssTrialFails = 0;\n'),
    _mutant('the trial tries the largest size ever, not the one on trial',
            '          = connection.mssOnTrial != 0 ? connection.mssOnTrial : connection.mssFull;',
            '          = connection.mssFull;'),
    _mutant('an acknowledged try leaves the trial running',
            '        connection.mssProbing    = false;\n        connection.mssOnTrial    = 0;\n',
            '        connection.mssProbing    = false;\n'),
    _mutant('the trial does not wait for the repair at the smaller size',
            '        if(!sending || connection.fastRecovery || connection.rtoRecovery) { return; }',
            '        if(!sending || connection.fastRecovery) { return; }'),
    # The SACK evidence (fullSizeSacked): RFC 4821 section 6.1.
    _mutant('a full-size segment reported held by SACK is no evidence',
            '                fullSizeSacked(connection, segment, now);\n', ''),
    _mutant('a SACK block of the smaller size is taken as the full size carried',
            '               && block.right - block.left > connection.mssProbeFallback)',
            '               && block.right - block.left > 0U)'),
    _mutant('a SACK block before the full-size segments is taken as evidence',
            '            if(seqGeq(block.left, connection.mssProbeSeq)\n', '            if(true\n'),
    # The clamps of a lower link or path MTU (test_tcp_link_mtu).
    _mutant('a lower link MTU leaves the size on trial',
            '            connection.mssOnTrial = std::min(connection.mssOnTrial, linkMss(connection.remoteIp));\n', '',
            target='test_tcp_link_mtu'),
    _mutant('a lower path MTU leaves the size on trial',
            '            connection.mssOnTrial    = std::min(connection.mssOnTrial, fits);\n', '',
            target='test_tcp_link_mtu'),
]

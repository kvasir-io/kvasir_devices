"""Mutants the test `test_sim_options` has to notice (tools/net_mutate.py).

Each takes an option as agreed that one end never offered. What notices is OptionCheck in the stations: with
both ends ours a wrongly used option is understood - or ignored - by the other end and the bytes still arrive.
"""

MUTANTS = [
    {
        'name': 'a listener takes timestamps as offered, whatever the SYN carried',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''half->tsOk     = segment.tsPresent;''',
        'new': '''half->tsOk     = true;''',
        'target': 'test_sim_options',
        'command': ['{build}/net/test_sim_options'],
    },
    {
        'name': 'an active open takes timestamps as agreed, whatever the SYN-ACK carried',
        'file': 'src/kvasir/Net/TcpOptions.hpp',
        'old': '''connection.ts.ok = segment.tsPresent;''',
        'new': '''connection.ts.ok = true;''',
        'target': 'test_sim_options',
        'command': ['{build}/net/test_sim_options'],
    },
    {
        'name': 'a listener takes selective acknowledgement as permitted, whatever the SYN carried',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''if constexpr(Traits::tcpSack) { half->sackOk = segment.sackPermitted; }''',
        'new': '''if constexpr(Traits::tcpSack) { half->sackOk = true; }''',
        'target': 'test_sim_options',
        'command': ['{build}/net/test_sim_options'],
    },
    {
        'name': 'an active open takes selective acknowledgement as permitted, whatever the SYN-ACK carried',
        'file': 'src/kvasir/Net/TcpOptions.hpp',
        'old': '''if constexpr(Traits::tcpSack) { connection.sack.ok = segment.sackPermitted; }''',
        'new': '''if constexpr(Traits::tcpSack) { connection.sack.ok = true; }''',
        'target': 'test_sim_options',
        'command': ['{build}/net/test_sim_options'],
    },
    # Known bad for the TSval rule (OptionCheck, RFC 7323 section 5.4): a stack whose timestamp clock runs back as its
    # data is acknowledged.
    {
        'name': 'our timestamp clock runs back with every kilobyte acknowledged',
        'file': 'src/kvasir/Net/TcpOptions.hpp',
        'old': '''(Conn const& connection) { return timestampWith(connection.ts.offset); }''',
        'new': '''(Conn const& connection) {
        return timestampWith(connection.ts.offset) - (connection.sndUna.value() & 0xfc00U);
    }''',
        'target': 'test_sim_options',
        'command': ['{build}/net/test_sim_options'],
    },
]

"""Mutants the test `test_net_security` has to notice (tools/net_mutate.py)."""

MUTANTS = [
    {
        'name': 'icmpEchoBroadcastIgnored is not counted (Icmp.hpp:243)',
        'file': 'src/kvasir/Net/Icmp.hpp',
        'old': '''        ++ip.host().stats.icmpEchoBroadcastIgnored;''',
        'new': '''        ''',
        'target': 'test_net_security',
        'command': ['{build}/net/test_net_security'],
    },
    {
        'name': 'ndHopLimitIgnored is not counted (Icmpv6.hpp:256)',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''        ++ipv6.host().stats.ndHopLimitIgnored;''',
        'new': '''        ''',
        'target': 'test_net_security',
        'command': ['{build}/net/test_net_security'],
    },
    {
        'name': 'the broadcast address of our subnet is a source like any other',
        'file': 'src/kvasir/Net/Ipv4.hpp',
        'old': '''(value & hostBits) == hostBits''',
        'new': '''false''',
        'target': 'test_net_security',
        'command': ['{build}/net/test_net_security'],
    },
    {
        'name': 'on a 31-bit subnet the other end is taken for a broadcast address',
        'file': 'src/kvasir/Net/Ipv4.hpp',
        'old': '''hostBits > 1''',
        'new': '''hostBits > 0''',
        'target': 'test_net_security',
        'command': ['{build}/net/test_net_security'],
    },
    {
        'name': 'a full backlog takes over a half-open of any age',
        'file': 'src/kvasir/Net/TcpBacklog.hpp',
        'old': '''now - oldest->lastSynAckAt() < kept)''',
        'new': '''now - oldest->lastSynAckAt() < kept - kept)''',
        'target': 'test_net_security',
        'command': ['{build}/net/test_net_security'],
    },
    {
        'name': 'a half-open exactly as old as the shortest retransmission timeout is still kept',
        'file': 'src/kvasir/Net/TcpBacklog.hpp',
        'old': '''now - oldest->lastSynAckAt() < kept''',
        'new': '''now - oldest->lastSynAckAt() <= kept''',
        'target': 'test_net_security',
        'command': ['{build}/net/test_net_security'],
    },
    {
        'name': 'a half-open is kept until the first SYN-ACK timeout',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''backlog.take(now, Traits::tcpRtoMin, evicted)''',
        'new': '''backlog.take(now, Traits::tcpRtoStart, evicted)''',
        'target': 'test_net_security',
        'command': ['{build}/net/test_net_security'],
    },
    {
        'name': 'a SYN the full backlog drops is not counted',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''                ++host().stats.tcpSynsBacklogFull;''',
        'new': '''''',
        'target': 'test_net_security',
        'command': ['{build}/net/test_net_security'],
    },
]

# The log gate per case (test/net/shims/uc_log/uc_log.hpp): what a case provokes is counted where it is provoked.
MUTANTS += [
    {
        'name': 'every conflicting announcement is said, the ones held back too',
        'file': 'src/kvasir/Net/Arp.hpp',
        'old': '''            if(!hasDefended_ || now - defendedAt_ >= defendInterval) {
                defendedAt_  = now;''',
        'new': '            NET_LOG_W("arp: {} is also claimed by {} - held back", host().ip.octets, '
               'senderMac.octets);\n'
               '''            if(!hasDefended_ || now - defendedAt_ >= defendInterval) {
                defendedAt_  = now;''',
        'target': 'test_net_security',
        'command': ['{build}/net/test_net_security'],
    },
    {
        'name': 'the full pool is said for every refused handshake',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(poolFullReported_) { return; }
        poolFullReported_ = true;''',
        'new': '''        poolFullReported_ = true;
        NET_LOG_E("tcp: connection pool full, refusing inbound connections");''',
        'target': 'test_net_security',
        'command': ['{build}/net/test_net_security'],
    },
    # The listen backlog ages a half-open by its last SYN-ACK (TcpBacklog::take, lastSynAckAt).
    {
        'name': 'the backlog gives up the half-open whose SYN came first',
        'file': 'src/kvasir/Net/TcpBacklog.hpp',
        'old': '''entry.lastSynAckAt() < oldest->lastSynAckAt()''',
        'new': '''entry.openedAt < oldest->openedAt''',
        'target': 'test_net_security',
        'command': ['{build}/net/test_net_security'],
    },
    {
        'name': 'a half-open is kept for the shortest timeout after its SYN, not after its last SYN-ACK',
        'file': 'src/kvasir/Net/TcpBacklog.hpp',
        'old': '''now - oldest->lastSynAckAt() < kept)''',
        'new': '''now - oldest->openedAt < kept)''',
        'target': 'test_net_security',
        'command': ['{build}/net/test_net_security'],
    },
    {
        'name': 'the last SYN-ACK read as the timer deadline',
        'file': 'src/kvasir/Net/TcpBacklog.hpp',
        'old': '''return rtoDeadline - std::chrono::milliseconds{rto};''',
        'new': '''return rtoDeadline;''',
        'target': 'test_net_security',
        'command': ['{build}/net/test_net_security'],
    },
]

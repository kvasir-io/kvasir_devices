"""Mutants the test `test_tcp_address_lost` has to notice (tools/net_mutate.py)."""


def _mutant(name, old, new, file='src/kvasir/Net/Tcp.hpp'):
    return {'name': name, 'file': file, 'old': old, 'new': new, 'target': 'test_tcp_address_lost',
            'command': ['{build}/net/test_tcp_address_lost'], }


MUTANTS = [
    _mutant('a connection outlives its address',
            '        followAddress(now);   // first: nothing below sends from an address that went\n', ''),
    _mutant('the backlog is served before the address is looked at',
            '        followAddress(now);   // first: nothing below sends from an address that went\n'
            '        serviceBacklog(now);\n',
            '        serviceBacklog(now);\n'
            '        followAddress(now);   // first: nothing below sends from an address that went\n'),
    _mutant('a connection over IPv6 ends with the IPv4 address',
            '        if(local.isV4()) { return local.v4() == host().ip; }\n'
            '        return host().isOurUnicast(local);',
            '        return local.isV4() && local.v4() == host().ip;'),
    _mutant('an IPv6 connection is judged by the IPv4 address alone',
            '        if(host().ip == addressSeen_ && host().v6AddressesLost == v6LostSeen_) { return; }',
            '        if(host().ip == addressSeen_) { return; }'),
    _mutant('a connection lost is not counted',
            '            ++host().stats.tcpAddressLost;\n'
            '            abort(connection, now, /*tellPeer=*/false, TcpCloseReason::addressLost);',
            '            abort(connection, now, /*tellPeer=*/false, TcpCloseReason::addressLost);'),
    _mutant('the application is told the link went',
            '            abort(connection, now, /*tellPeer=*/false, TcpCloseReason::addressLost);',
            '            abort(connection, now, /*tellPeer=*/false, TcpCloseReason::linkLost);'),
    _mutant('a handshake on an address that went is kept',
            '            if(!half.active || holdsLocal(half.localIp())) { continue; }',
            '            if(true) { continue; }'),
    _mutant('a handshake dropped is not counted',
            '            ++host().stats.tcpAddressLost;\n'
            '            half.active = false;\n',
            '            half.active = false;\n'),
    # RFC 4862 section 5.5.4: an invalid address ends its connections, a deprecated one keeps them.
    _mutant('a SLAAC address that expires is not counted as lost (Slaac.hpp ageAddresses)',
            '                host().dropV6Address(entry);',
            '                entry = {};',
            file='src/kvasir/Net/Slaac.hpp'),
    _mutant('a SLAAC address deprecated is taken away (Slaac.hpp ageAddresses)',
            '            entry.deprecated = deprecated;',
            '            entry.deprecated = deprecated;\n'
            '            if(deprecated) { host().dropV6Address(entry); }',
            file='src/kvasir/Net/Slaac.hpp'),
    _mutant('an entry of the address table dropped is not counted as lost (Host.hpp dropV6Address)',
            '        entry = Ipv6AddressEntry{};\n'
            '        ++v6AddressesLost;',
            '        entry = Ipv6AddressEntry{};',
            file='src/kvasir/Net/Host.hpp'),
    # RFC 1122 section 3.2.1.3: no open from 0.0.0.0 or ::.
    {
        'name': 'an open takes 0.0.0.0 or :: as its address',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(!host().hasSourceFor(ipAddr)) { return nullptr; }''',
        'new': '''        if(!host().hasSourceFor(ipAddr) && false) { return nullptr; }''',
        'target': 'test_tcp_address_lost',
        'command': ['{build}/net/test_tcp_address_lost'],
    },
    {
        'name': 'an open looks at the IPv4 address alone',
        'file': 'src/kvasir/Net/Host.hpp',
        'old': '''        return local.isV4() ? !local.v4().isUnspecified() : !local.v6().isUnspecified();''',
        'new': '''        return local.isV4() ? !local.v4().isUnspecified() : true;''',
        'target': 'test_tcp_address_lost',
        'command': ['{build}/net/test_tcp_address_lost'],
    },
    {
        'name': 'an open looks at the IPv6 address alone',
        'file': 'src/kvasir/Net/Host.hpp',
        'old': '''        return local.isV4() ? !local.v4().isUnspecified() : !local.v6().isUnspecified();''',
        'new': '''        return local.isV4() ? true : !local.v6().isUnspecified();''',
        'target': 'test_tcp_address_lost',
        'command': ['{build}/net/test_tcp_address_lost'],
    },
    # The test link's responder (NeighborResponder, test/net/HostEnvironment.hpp): what this test needs of the
    # peer that answers the stack's ARP requests and Neighbor Solicitations, each call site on its own.
    {
        'name': "the IPv6 peer's loop hands no answer to the stack",
        'file': 'test/net/test_tcp_address_lost.cpp',
        'old': '''    void run(std::chrono::milliseconds time) {
        for(auto left = time; left.count() > 0; left -= 1ms) {
            board.neighbors.answer(board.stack);
''',
        'new': '''    void run(std::chrono::milliseconds time) {
        for(auto left = time; left.count() > 0; left -= 1ms) {
''',
        'target': 'test_tcp_address_lost',
        'command': ['{build}/net/test_tcp_address_lost'],
    },
    {
        'name': 'the IPv6 peer of the deprecated address answers for no address',
        'file': 'test/net/test_tcp_address_lost.cpp',
        'old': '''    board.neighbors.answerFor(IpAddr{v6Peer}, v6PeerMac);

''',
        'new': '''
''',
        'target': 'test_tcp_address_lost',
        'command': ['{build}/net/test_tcp_address_lost'],
    },
    {
        'name': 'the IPv6 peer of the invalid address answers for no address (the SYN-ACK check loses its peer)',
        'file': 'test/net/test_tcp_address_lost.cpp',
        'old': '''    board.neighbors.answerFor(IpAddr{v6Peer}, v6PeerMac);
    auto syn''',
        'new': '''    auto syn''',
        'target': 'test_tcp_address_lost',
        'command': ['{build}/net/test_tcp_address_lost'],
    },
    {
        'name': 'the silent handshake loop hands no answer to the stack',
        'file': 'test/net/test_tcp_address_lost.cpp',
        'old': '''    auto const silent = [&](std::chrono::milliseconds time) {
        for(auto left = time; left.count() > 0; left -= 1ms) {
            board.neighbors.answer(board.stack);
''',
        'new': '''    auto const silent = [&](std::chrono::milliseconds time) {
        for(auto left = time; left.count() > 0; left -= 1ms) {
''',
        'target': 'test_tcp_address_lost',
        'command': ['{build}/net/test_tcp_address_lost'],
    },
]

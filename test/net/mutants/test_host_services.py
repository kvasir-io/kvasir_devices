"""Mutants the test `test_host_services` has to notice (tools/net_mutate.py)."""

_SERVICES = 'src/kvasir/Net/HostServices.hpp'


def _mutant(name, old, new):
    return {
        'name': name,
        'file': _SERVICES,
        'old': old,
        'new': new,
        'target': 'test_host_services',
        'command': ['{build}/net/test_host_services'],
    }


MUTANTS = [
    _mutant('a resolver named over IPv6 alone is not asked',
            '''          = v4 ? IpAddr{host.dnsServer} : (v6 ? IpAddr{host.v6DnsServer} : IpAddr{});''',
            '''          = v4 ? IpAddr{host.dnsServer} : IpAddr{};'''),
    _mutant('a resolver named over IPv6 is never the second one',
            '''        IpAddr const second = v4 && v6 ? IpAddr{host.v6DnsServer} : IpAddr{};''',
            '''        IpAddr const second = v4 && !v6 ? IpAddr{host.v6DnsServer} : IpAddr{};'''),
    _mutant('the servers are looked at once, when the resolver starts',
            '''        if(resolverStarted_) { pointResolver(); }''',
            '''        '''),
    _mutant('a server the application names is replaced by the network\'s one pass later',
            '''        if(resolverChosen_) { return; }''',
            '''        '''),
    _mutant('a server the application names keeps the network\'s second server beside it',
            '''        dns_.setFallbackServer(IpAddr{});
        resolverStarted_ = true;
        resolverChosen_  = true;''',
            '''        resolverStarted_ = true;
        resolverChosen_  = true;'''),
    _mutant('the network\'s servers are never followed again',
            '''    void followNetworkDnsServers() { resolverChosen_ = false; }''',
            '''    void followNetworkDnsServers() {}'''),
    _mutant('the resolver waits for an IPv4 server',
            '''        if(resolverStarted_ || (host.dnsServer.isUnspecified() && host.v6DnsServer.isUnspecified()))''',
            '''        if(resolverStarted_ || host.dnsServer.isUnspecified())'''),
    # RFC 6762 section 8: a link change starts the probing over.
    _mutant('a link change keeps the mDNS name unasked',
            '''        mdns_.linkChanged();''',
            ''''''),
    dict(_mutant('a link change leaves the responder alone',
                 '''        if(!started_) { return; }
        startOver(Clock::now());''',
                 '''        if(!started_) { return; }'''),
         file='src/kvasir/Net/Mdns.hpp'),
    # RFC 6762 section 20: mDNS takes the link-local address; what needs IPv4 waits for it.
    _mutant('mDNS waits for an IPv4 address',
            '''        if(!mdns_.started() && (eth_.stack.host.hasIp() || eth_.stack.host.hasV6())) {''',
            '''        if(!mdns_.started() && eth_.stack.host.hasIp()) {'''),
    _mutant('mDNS starts with no address at all',
            '''        if(!mdns_.started() && (eth_.stack.host.hasIp() || eth_.stack.host.hasV6())) {''',
            '''        if(!mdns_.started()) {'''),
    _mutant('the services start on the link-local address',
            '''        if(!started_ && eth_.stack.host.hasIp()) { started_ = true; }''',
            '''        if(!started_ && (eth_.stack.host.hasIp() || eth_.stack.host.hasV6())) { started_ = true; }'''),
    # A start that found no free UDP socket is tried again every pass, not once per reset().
    _mutant('a failed mDNS start is not tried again until reset()',
            '''        if(!mdns_.started() && (eth_.stack.host.hasIp() || eth_.stack.host.hasV6())) {''',
            '''        if(!mdnsStartFailed_ && !mdns_.started()
           && (eth_.stack.host.hasIp() || eth_.stack.host.hasV6())) {'''),
    # A lease ran out: the resolver's questions are refused, not sent from 0.0.0.0.
    {
        'name': 'the resolver asks from 0.0.0.0 after the lease ran out',
        'file': 'src/kvasir/Net/Ipv4.hpp',
        'old': '''        if(!host().hasIp()) [[unlikely]] { return unaddressed(); }''',
        'new': '''        if(!host().hasIp() && false) [[unlikely]] { return unaddressed(); }''',
        'target': 'test_host_services',
        'command': ['{build}/net/test_host_services'],
    },
    {
        'name': "the resolver's questions refused with no address are not counted",
        'file': 'src/kvasir/Net/Ipv4.hpp',
        'old': '''        ++host().stats.ipNoSource;
        return Route::none;''',
        'new': '''        return Route::none;''',
        'target': 'test_host_services',
        'command': ['{build}/net/test_host_services'],
    },
    # The test link's responder (NeighborResponder, test/net/HostEnvironment.hpp): what this test needs of the
    # peer that answers the stack's ARP requests and Neighbor Solicitations, each call site on its own.
    {
        'name': "the board's responder sees no frame",
        'file': 'test/net/test_host_services.cpp',
        'old': '''        neighbors.look(d);
''',
        'new': '''''',
        'target': 'test_host_services',
        'command': ['{build}/net/test_host_services'],
    },
    {
        'name': "the board's tick hands no answer to the stack",
        'file': 'test/net/test_host_services.cpp',
        'old': '''        neighbors.answer(stack);
        FuzzClock::advance(by);''',
        'new': '''        FuzzClock::advance(by);''',
        'target': 'test_host_services',
        'command': ['{build}/net/test_host_services'],
    },
    {
        'name': 'the resolver answers for no address',
        'file': 'test/net/test_host_services.cpp',
        'old': '''        neighbors.answerFor(IpAddr{dnsServer}, gatewayMac);
''',
        'new': '''''',
        'target': 'test_host_services',
        'command': ['{build}/net/test_host_services'],
    },
]

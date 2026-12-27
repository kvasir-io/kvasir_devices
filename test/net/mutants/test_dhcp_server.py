"""Mutants the test `test_dhcp_server` has to notice (tools/net_mutate.py)."""

MUTANTS = [
    {
        'name': 'dhcpServerPoolExhausted is not counted (DhcpServer.hpp:265)',
        'file': 'src/kvasir/Net/DhcpServer.hpp',
        'old': '''                ++drv.host.stats.dhcpServerPoolExhausted;''',
        'new': '''                ''',
        'target': 'test_dhcp_server',
        'command': ['{build}/net/test_dhcp_server'],
    },
    {
        'name': 'a declined address is held by the chaddr 00:00:00:00:00:00 (LeasePool.hpp)',
        'file': 'src/kvasir/Net/LeasePool.hpp',
        'old': '''        leases_[index] = {Key{}, until};
        held_[index]   = false;''',
        'new': '''        leases_[index] = {Key{}, until};
        held_[index]   = true;''',
        'target': 'test_dhcp_server',
        'command': ['{build}/net/test_dhcp_server'],
    },
    {
        'name': 'a lease given back is held by the chaddr 00:00:00:00:00:00 (LeasePool.hpp)',
        'file': 'src/kvasir/Net/LeasePool.hpp',
        'old': '''        leases_[index] = {};
        held_[index]   = false;''',
        'new': '''        leases_[index] = {};
        held_[index]   = true;''',
        'target': 'test_dhcp_server',
        'command': ['{build}/net/test_dhcp_server'],
    },
    {
        'name': "a group address as 'chaddr' is answered (the old code)",
        'file': 'src/kvasir/Net/DhcpServer.hpp',
        'old': '''        if(isGroupMac(request.mac)) { return std::nullopt; }''',
        'new': '''''',
        'target': 'test_dhcp_server',
        'command': ['{build}/net/test_dhcp_server'],
    },
    {
        'name': "only the broadcast address as 'chaddr' is refused",
        'file': 'src/kvasir/Net/DhcpServer.hpp',
        'old': '''        if(isGroupMac(request.mac)) { return std::nullopt; }''',
        'new': '''        if(request.mac == broadcastMac) { return std::nullopt; }''',
        'target': 'test_dhcp_server',
        'command': ['{build}/net/test_dhcp_server'],
    },
    {
        'name': 'an offered address is not held: offered to the next client too (DhcpServer.hpp offerHold)',
        'file': 'src/kvasir/Net/DhcpServer.hpp',
        'old': '''                if(!leases.used(*i, now)) {
                    leases.commit(*i,
                                  req->mac,
                                  now + std::min<std::chrono::seconds>(offerHold, cfg.leaseTime));
                }''',
        'new': '''''',
        'target': 'test_dhcp_server',
        'command': ['{build}/net/test_dhcp_server'],
    },
    {
        'name': 'an offered address is held for a whole lease (DhcpServer.hpp offerHold)',
        'file': 'src/kvasir/Net/DhcpServer.hpp',
        'old': '''                                  now + std::min<std::chrono::seconds>(offerHold, cfg.leaseTime));''',
        'new': '''                                  now + cfg.leaseTime);''',
        'target': 'test_dhcp_server',
        'command': ['{build}/net/test_dhcp_server'],
    },
]

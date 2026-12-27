"""Mutants the tests `test_attachment_change` and `test_dhcp_client` have to notice (tools/net_mutate.py)."""

_STACK = 'src/kvasir/Net/NetStack.hpp'


def _mutant(name, file, old, new, test='test_attachment_change'):
    return {'name': name, 'file': file, 'old': old, 'new': new, 'target': test, 'command': ['{build}/net/' + test]}


MUTANTS = [
    _mutant('no ARP announcement', _STACK,
            '''        arp.announceOnce(now);
        advertisementsOwed_ = everyAddress;''',
            '''        (void)now;
        advertisementsOwed_ = everyAddress;'''),
    _mutant('the link-local address is not advertised', _STACK,
            '''        advertise(host.v6LinkLocal, true);''',
            '''        advertise(host.v6LinkLocal, false);'''),
    _mutant('a tentative address is advertised', _STACK,
            '''            advertise(entry.address, entry.inUse && !entry.tentative);''',
            '''            advertise(entry.address, entry.inUse);'''),
    _mutant('the address of a prefix is not advertised', _STACK,
            '''            advertise(entry.address, entry.inUse && !entry.tentative);''',
            '''            advertise(entry.address, entry.inUse && entry.tentative);'''),
    _mutant('the leased address is not advertised', _STACK,
            '''        advertise(host.v6Dhcp, host.v6HasDhcp && !host.v6DhcpTentative);''',
            '''        advertise(host.v6Dhcp, false);'''),
    _mutant('the advertisement claims to be solicited', _STACK,
            '''                                                    ipv6MulticastMac(allNodesMulticast),
                                                    false)''',
            '''                                                    ipv6MulticastMac(allNodesMulticast),
                                                    true)'''),
    _mutant('the groups are not reported again', _STACK,
            '''        advertisementsOwed_ = everyAddress;
        host.oweReports();''',
            '''        advertisementsOwed_ = everyAddress;'''),
    _mutant('the change is not counted', _STACK,
            '''        ++host.stats.attachmentChanges;
''', ''''''),
    _mutant('the routers are not asked', _STACK,
            '''        dhcpv6.confirm(now);
        ndp.solicitRouters();''',
            '''        dhcpv6.confirm(now);'''),
    _mutant('the repeat counts as a change', _STACK,
            '''    void announcePresence(time_point now) {
        arp.announceOnce(now);''',
            '''    void announcePresence(time_point now) {
        ++host.stats.attachmentChanges;
        arp.announceOnce(now);'''),
    _mutant('each announcement of the presence is followed by a second one', _STACK,
            '''        arp.announceOnce(now);
        advertisementsOwed_ = everyAddress;''',
            '''        arp.announce(now);
        advertisementsOwed_ = everyAddress;'''),
    # The link up (NetStack::onLinkUp), RFC 5227 section 2.3.
    _mutant('the address held at a link up is not announced', _STACK,
            '''        arp.announce(now);
        reannounceMulticast();''', '''        (void)now;
        reannounceMulticast();'''),
    _mutant('a link up reports no group', _STACK,
            '''        arp.announce(now);
        reannounceMulticast();''', '''        arp.announce(now);'''),
    _mutant('the second announcement is left for the next link', _STACK,
            '''        arp.stopAnnouncing();
''', ''''''),
    _mutant('one announcement', 'src/kvasir/Net/Arp.hpp',
            '''announcements = 2;''', '''announcements = 1;'''),
    _mutant('three announcements', 'src/kvasir/Net/Arp.hpp',
            '''announcements = 2;''', '''announcements = 3;'''),
    _mutant('the second announcement a second after the first', 'src/kvasir/Net/Arp.hpp',
            '''announceInterval{2};''', '''announceInterval{1};'''),
    _mutant('the second announcement follows on the next pass', 'src/kvasir/Net/Arp.hpp',
            '''        announceAt_ = now + announceInterval;''', '''        announceAt_ = now;'''),
    _mutant('the lease is not asked about', _STACK,
            '''        dhcpClient.confirm(now);
''', '''        (void)now;
''', test='test_dhcp_client'),
    _mutant('the DHCPv6 lease is not asked about', _STACK,
            '''        dhcpv6.confirm(now);
''', ''''''),
    _mutant('confirm does nothing', 'src/kvasir/Net/Dhcp.hpp',
            '''        if(state == State::bound) { renewAt = now; }''', '''        (void)now;''',
            test='test_dhcp_client'),
]

"""Mutants the test `test_neighbor_responder` has to notice (tools/net_mutate.py): the test links' responder
(NeighborResponder, test/net/HostEnvironment.hpp) answering what it was not asked, or not answering what it was.

Left out: the size guards (a mutant reads past the frame - a crash, not a verdict) and the copy of the asker's
hardware and protocol type into the ARP reply (the stack reads neither of a reply).
"""

_ENV = 'test/net/HostEnvironment.hpp'


def _mutant(name, old, new):
    return {
        'name': name,
        'file': _ENV,
        'old': old,
        'new': new,
        'target': 'test_neighbor_responder',
        'command': ['{build}/net/test_neighbor_responder'],
    }


MUTANTS = [
    _mutant('the responder sees no frame of the link',
            '''        neighbors.look(d);''',
            ''''''),
    _mutant('the link hands no answer to the stack',
            '''        neighbors.answer(stack);
        FuzzClock::advance(by);''',
            '''        FuzzClock::advance(by);'''),
    _mutant('answers are not counted',
            '''            ++answered;''',
            ''''''),
    _mutant('a question to everybody does not reach the peer',
            '''            bool const reachesIt = toAGroup || std::ranges::equal(frame.first(6), peer.mac.octets);''',
            '            bool const reachesIt = (toAGroup && frame.empty())'
            ' || std::ranges::equal(frame.first(6), peer.mac.octets);'),
    _mutant('a probe to its own hardware address does not reach the peer',
            '''            bool const reachesIt = toAGroup || std::ranges::equal(frame.first(6), peer.mac.octets);''',
            '            bool const reachesIt = toAGroup'
            ' || (frame.empty() && std::ranges::equal(frame.first(6), peer.mac.octets));'),
    _mutant('a frame to another hardware address reaches the peer',
            '''            if(!reachesIt) { continue; }''',
            '''            if(!reachesIt && frame.empty()) { continue; }'''),
    _mutant('ARP: a reply is answered like a request',
            '''        if(loadBigEndian<std::uint16_t>(arp, 6) != 1) { return; }   // ares_op$REQUEST''',
            ''''''),
    _mutant('ARP: a request for any address is answered',
            '''        if(!(IpAddr{Ipv4Address{arp.subspan(24).first<4>()}} == peer.address)) { return; }''',
            ''''''),
    _mutant('ARP: the family of the address is not looked at',
            '''        if(!(IpAddr{Ipv4Address{arp.subspan(24).first<4>()}} == peer.address)) { return; }''',
            '        if(!std::ranges::equal(arp.subspan(24, 4), std::span{peer.address.bytes}.first(4))) {'
            ' return; }'),
    _mutant('ARP: the reply names the asker\'s address as the peer\'s',
            '''        std::ranges::copy(arp.subspan(24, 4), body.begin() + 14);''',
            '''        std::ranges::copy(arp.subspan(14, 4), body.begin() + 14);'''),
    _mutant('ARP: the reply goes out as a request',
            '''        storeBigEndian<std::uint16_t>(body, 6, 2);       // ares_op$REPLY''',
            '''        storeBigEndian<std::uint16_t>(body, 6, 1);'''),
    _mutant('ARP: the reply names another hardware address',
            '''        std::ranges::copy(peer.mac.octets, body.begin() + 8);''',
            '''        std::ranges::copy(arp.subspan(8, 6), body.begin() + 8);'''),
    _mutant('NDP: another protocol behind the IPv6 header is answered',
            '''        if(ip[6] != std::byte{58} || message[0] != std::byte{135}) { return; }''',
            '''        if(message[0] != std::byte{135}) { return; }'''),
    _mutant('NDP: an advertisement is answered like a solicitation',
            '''        if(ip[6] != std::byte{58} || message[0] != std::byte{135}) { return; }''',
            '''        if(ip[6] != std::byte{58}) { return; }'''),
    _mutant('NDP: a solicitation for any address is answered',
            '''        if(!(IpAddr{target} == peer.address) || source.isUnspecified()) { return; }''',
            '''        if(source.isUnspecified()) { return; }'''),
    _mutant('NDP: the family of the address is not looked at',
            '''        if(!(IpAddr{target} == peer.address) || source.isUnspecified()) { return; }''',
            '''        if(!(target.bytes == peer.address.bytes) || source.isUnspecified()) { return; }'''),
    _mutant('NDP: duplicate address detection is answered',
            '''        if(!(IpAddr{target} == peer.address) || source.isUnspecified()) { return; }''',
            '''        if(!(IpAddr{target} == peer.address)) { return; }'''),
    _mutant('NDP: the advertisement arrives with hop limit 254',
            '''        header[7] = std::byte{255};   // section 7.1.2: an advertisement arrives with hop limit 255''',
            '''        header[7] = std::byte{254};'''),
    _mutant('NDP: the advertisement\'s checksum is over another protocol',
            '''          l4ChecksumIp(IpAddr{target}, IpAddr{source}, 58, std::span<std::byte const>{body}));''',
            '''          l4ChecksumIp(IpAddr{target}, IpAddr{source}, 17, std::span<std::byte const>{body}));'''),
    _mutant('NDP: the advertisement is for another target',
            '''        std::ranges::copy(target.bytes, body.begin() + 8);''',
            '''        std::ranges::copy(source.bytes, body.begin() + 8);'''),
    _mutant('naming an address again keeps its old hardware address',
            '''                peer.mac = mac;
                return;''',
            '''                return;'''),
    _mutant('naming an address again names a second peer',
            '''                peer.mac = mac;
                return;''',
            '''                peer.mac = mac;'''),
    # The form of the answers (testTheAnswersAreWhatTheRfcsSay): the stack takes each of these, so only that
    # test sees them.
    _mutant('NDP: the advertisement does not say Solicited',
            '''        body[4]         = std::byte{0x60};   // Solicited, Override''',
            '''        body[4]         = std::byte{0x20};   // Solicited, Override'''),
    _mutant('NDP: the advertisement says Router',
            '''        body[4]         = std::byte{0x60};   // Solicited, Override''',
            '''        body[4]         = std::byte{0xe0};   // Solicited, Override'''),
    _mutant('NDP: the advertisement does not say Override',
            '''        body[4]         = std::byte{0x60};   // Solicited, Override''',
            '''        body[4]         = std::byte{0x40};   // Solicited, Override'''),
    _mutant('NDP: the option is a Source Link-Layer Address option',
            '''        body[24] = std::byte{2};''',
            '''        body[24] = std::byte{1};'''),
    _mutant('NDP: the advertisement goes to the broadcast',
            '''        std::ranges::copy(frame.subspan(6, 6), out.begin());   // to the asker''',
            '''        std::ranges::fill(out.first(6), std::byte{0xff});'''),
    _mutant('ARP: the reply goes to the broadcast',
            '''        std::ranges::copy(arp.subspan(8, 6), out.begin());   // to the asker''',
            '''        std::ranges::fill(out.first(6), std::byte{0xff});'''),
    _mutant('ARP: the reply names no target hardware address',
            '''        std::ranges::copy(arp.subspan(8, 10), body.begin() + 18);''',
            '''        std::ranges::copy(arp.subspan(14, 4), body.begin() + 24);'''),
]

"""Mutants the test `test_wire_check` has to notice (tools/net_mutate.py)."""


def _mutant(name, old, new):
    return {'name': name, 'file': 'test/net/WireCheck.hpp', 'old': old, 'new': new, 'target': 'test_wire_check',
            'command': ['{build}/net/test_wire_check']}


MUTANTS = [
    # Port 0, a reset too (testAResetFromPortZero).
    _mutant('a reset may carry port 0',
            '        if(segment.u16(0) == 0 || segment.u16(2) == 0) {',
            '        if((segment.u16(0) == 0 || segment.u16(2) == 0) && (segment.u8(13) & 0x04U) == 0) {'),
    _mutant('a segment may come from port 0',
            '        if(segment.u16(0) == 0 || segment.u16(2) == 0) {',
            '        if(segment.u16(2) == 0) {'),
    # A group hardware address under a unicast destination, any group, not only 33:33 or 01:00:5e
    # (testGroupHardwareAddresses).
    _mutant('IPv4: only 01:00:5e is a group hardware address',
            '        bool const macIsV4Group = (destinationMac[0] & 1U) != 0\n',
            '        bool const macIsV4Group = destinationMac[0] == 0x01 && destinationMac[1] == 0x00\n'),
    _mutant('IPv6: only 33:33 is a group hardware address',
            '        bool const macIsV6Group = (destinationMac[0] & 1U) != 0;',
            '        bool const macIsV6Group = destinationMac[0] == 0x33 && destinationMac[1] == 0x33;'),
    _mutant('ARP: a reply may go to a group hardware address',
            '        if(packet.u16(6) == 2 && (destinationMac[0] & 1U) != 0 && !toAll) {',
            '        if(packet.u16(6) == 2 && (destinationMac[0] & 1U) != 0 && !toAll && false) {'),
    _mutant('ARP: a reply may not go to all (an announcement)',
            '        if(packet.u16(6) == 2 && (destinationMac[0] & 1U) != 0 && !toAll) {',
            # toAll stays named: unused, it fails the build under -Werror
            '        (void)toAll;\n        if(packet.u16(6) == 2 && (destinationMac[0] & 1U) != 0) {'),
    # RFC 4861 4.1: a router solicitation from :: (an interface with no address yet, lwIP's), and RFC 4861 4.1, 4.3: no
    # source link-layer option from :: (testWhatLwipSendsPasses, testSolicitationsFromNowhere).
    _mutant('a router solicitation may not come from ::',
            '            if(!(type == 133 || type == 135 || type == 131 || type == 132 || type == 143)) {',
            '            if(!(type == 135 || type == 131 || type == 132 || type == 143)) {'),
    _mutant('a solicitation from :: may carry a source link-layer option',
            '            if((type == 133 || type == 135) && sourceLinkLayerOption(payload, type == 133 ? 8 : 24))\n',
            '            if((type == 133 || type == 135) && sourceLinkLayerOption(payload, type == 133 ? 8 : 24)'
            ' && false)\n'),
    _mutant('only a router solicitation from :: is held to its options',
            '            if((type == 133 || type == 135) && sourceLinkLayerOption(payload, type == 133 ? 8 : 24))\n',
            '            if(type == 133 && sourceLinkLayerOption(payload, 8))\n'),
    _mutant('the option walk starts at the message, not behind its fixed part',
            '            if((type == 133 || type == 135) && sourceLinkLayerOption(payload, type == 133 ? 8 : 24))\n',
            '            if((type == 133 || type == 135) && sourceLinkLayerOption(payload, 8))\n'),
]

"""Mutants the test `test_ip_options` has to notice (tools/net_mutate.py)."""


def _mutant(name, old, new):
    return {'name': name, 'file': 'src/kvasir/Net/Ipv6.hpp', 'old': old, 'new': new, 'target': 'test_ip_options',
            'command': ['{build}/net/test_ip_options']}


MUTANTS = [
    _mutant('an ICMPv6 error behind an atomic fragment is not seen',
            '              || nh == destinationOptionsNextHeader || nh == fragmentNextHeader)',
            '              || nh == destinationOptionsNextHeader)'),
    _mutant('the octets behind a later piece are read as an ICMPv6 header',
            '            if(piece && (loadBigEndian<std::uint16_t>(packet, off + 2) & 0xfff8U) != 0) {',
            '            if(piece && (loadBigEndian<std::uint16_t>(packet, off + 2) & 0x0006U) != 0) {'),
    _mutant('a first piece (offset 0, M set) hides its ICMPv6 error',
            '            if(piece && (loadBigEndian<std::uint16_t>(packet, off + 2) & 0xfff8U) != 0) {',
            '            if(piece && (loadBigEndian<std::uint16_t>(packet, off + 2) & 0xffffU) != 0) {'),
]

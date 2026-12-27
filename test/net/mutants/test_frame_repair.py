"""Mutants the test `test_frame_repair` has to notice (tools/net_mutate.py): each breaks one rule of
test/net/FrameRepair.hpp or one property of test/net/FrameMutator.hpp, the fuzz targets' frame mutator."""


def _mutant(name, file, old, new):
    return {'name': name, 'file': f'test/net/{file}', 'old': old, 'new': new, 'target': 'test_frame_repair',
            'command': ['{build}/net/test_frame_repair']}


MUTANTS = [
    _mutant('an odd last octet is padded on the left', 'FrameRepair.hpp',
            '        if(i < b.size()) { acc += octet(b, i) << 8U; }',
            '        if(i < b.size()) { acc += octet(b, i); }'),
    _mutant('the sum is folded once', 'FrameRepair.hpp',
            '        while((acc >> 16U) != 0) { acc = (acc & 0xffffU) + (acc >> 16U); }',
            '        if((acc >> 16U) != 0) { acc = (acc & 0xffffU) + (acc >> 16U); }'),
    _mutant('the IPv4 pseudo header leaves out the length', 'FrameRepair.hpp',
            '            pseudo = sum(ip.subspan(12, 8), protocol + static_cast<std::uint32_t>(l4.size()));',
            '            pseudo = sum(ip.subspan(12, 8), protocol + (static_cast<std::uint32_t>(l4.size()) >> 16U));'),
    _mutant('the IPv6 pseudo header leaves out the source', 'FrameRepair.hpp',
            '          = sum(ip.subspan(8, 32), next + static_cast<std::uint32_t>(l4.size()));',
            '          = sum(ip.subspan(24, 16), next + static_cast<std::uint32_t>(l4.size()));'),
    _mutant('ICMPv6 keeps its checksum elsewhere', 'FrameRepair.hpp',
            '        case 58:  return v6 ? 2 : 0;   // ICMPv6 (RFC 4443 section 2.1)',
            '        case 58:  return v6 ? 4 : 0;   // ICMPv6 (RFC 4443 section 2.1)'),
    _mutant('an IPv4 total length is not repaired', 'FrameRepair.hpp',
            '            put16(ip, 2, static_cast<unsigned>(ip.size()));',
            '            put16(ip, 2, u16(ip, 2));'),
    _mutant('a piece is summed as a whole', 'FrameRepair.hpp',
            '        if(piece) { return done; }',
            '        if(piece && ihl == 0) { return done; }'),
    _mutant('a zero UDP checksum is computed', 'FrameRepair.hpp',
            '            if(u16(l4, 6) == 0) { return true; }',
            '            if(u16(l4, 6) == 0 && v6) { return true; }'),
    _mutant('the mutator never repairs', 'FrameMutator.hpp',
            '    if(repair && Detail::pick(rng, 16) != 0) {',
            '    if(repair && Detail::pick(rng, 16) == 16) {'),
    _mutant('the mutator always repairs', 'FrameMutator.hpp',
            '    if(repair && Detail::pick(rng, 16) != 0) {',
            '    if(repair && Detail::pick(rng, 16) != 16) {'),
    _mutant('the mutator never moves an address into a group', 'FrameMutator.hpp',
            '''           subnetBroadcast, {224, 0, 0, 1},
           {224, 0, 0, 251},
           {239, 255, 255, 250},''', '''           subnetBroadcast, {192, 0, 2, 1},
           {192, 0, 2, 251},
           {192, 0, 2, 250},'''),
    _mutant('the mutator never hands the whole input to libFuzzer', 'FrameMutator.hpp',
            '    if(frames.empty() || Detail::pick(rng, 8) == 0) { return plain(); }',
            '    if(frames.empty() || Detail::pick(rng, 8) == 8) { return plain(); }'),
    _mutant('options go in behind a header longer than its frame', 'FrameMutator.hpp',
            '        if(ihl < 20 || ihl > 56 || 14 + ihl > f.size() || f.size() + 40 > largestFrame) {',
            '        if(ihl < 20 || ihl > 56 || f.size() + 40 > largestFrame) {'),
]

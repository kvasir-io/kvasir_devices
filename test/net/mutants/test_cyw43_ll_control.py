"""Mutants the test `test_cyw43_ll_control` has to notice (tools/net_mutate.py)."""

_LL = 'src/kvasir/Net/drivers/Cyw43/Cyw43Ll.hpp'
_RAW = 'src/kvasir/Net/drivers/Cyw43/Cyw43Raw.hpp'


def _mutant(name, old, new, file=_LL, target='test_cyw43_ll_control'):
    return {'name': name, 'file': file, 'old': old, 'new': new, 'target': target,
            'command': ['{build}/net/' + target]}


MUTANTS = [
    _mutant('the packet that brings the credit is read over the command',
            'dispatch(pollPacket(behind));', 'dispatch(pollPacket(behind.first(0)));'),
    _mutant('it is read over the last octets of the command',
            '(ioctlData + len + 3) & ~std::size_t{3};', '(ioctlData + len - 1) & ~std::size_t{3};'),
    _mutant('no attempt is made after the time',
            'if(sendIoctl(kind, cmd, len, iface)) { break; }',
            'if(!late && sendIoctl(kind, cmd, len, iface)) { break; }'),
    _mutant('no look is taken after the time',
            '                auto const pkt = pollPacket();\n',
            '                if(late) { break; }\n                auto const pkt = pollPacket();\n'),
    _mutant('a posted setting is given up the first time its time runs out',
            'if(postedLate) {', 'if(postedLate || postedId) {'),
    _mutant('a posted setting is never given up',
            '                    postedId.reset();\n                    ++ioctlTimeouts_;', ''),
    _mutant('the time of a posted setting is not renewed',
            '                postedAt   = now;\n', ''),
    _mutant('a posted setting inherits the one before it',
            '            postedLate = false;\n', ''),
]

# Frames on the event channel that carry no event (Ll::parseSdpcm), and what is a bad header beside them.
MUTANTS += [
    _mutant('every frame without an event is the chip\'s own, whatever its header length',
            '''if(headerLen == SdpcmHeader::size) {
                            ++eventlessFrames_;''', '''if(headerLen >= SdpcmHeader::size) {
                            ++eventlessFrames_;'''),
    _mutant('a bare header is never an event',
            'bool const isEvent = len >= 24 + eventHeaderSize && e[12] == 0x88',
            'bool const isEvent = headerLen != SdpcmHeader::size && len >= 24 + eventHeaderSize && e[12] == 0x88'),
    _mutant('an unknown message behind a right header is a bad header',
            '} else if(len == 0) {', '} else {'),
    _mutant('an offset past the frame is not counted', '''} else if(len == 0) {
                            ++sdpcmBadHeader_;''', '} else if(len == 0) {'),
    _mutant('the count does not reach Health', '''        h.eventlessFrames += ll.eventlessFrames_;
''', '', _RAW, 'test_cyw43_restart'),
]

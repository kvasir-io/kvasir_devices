"""Mutants the test `test_tcp_loss_grid` has to notice (tools/net_mutate.py): RFC 6675's recovery against the grid's
oracles and the independent reference (Rfc6675Reference.hpp)."""

_TCP = 'src/kvasir/Net/Tcp.hpp'


def _mutant(name, old, new, file=_TCP):
    return {'name': name, 'file': file, 'old': old, 'new': new, 'target': 'test_tcp_loss_grid',
            'command': ['{build}/net/test_tcp_loss_grid']}


MUTANTS = [
    # Step (C) rounded up, the engine's departure (Rfc6675Reference::Room::roundedUp).
    _mutant('step (C) as written: a hole goes only with a whole segment\'s room',
            'while(inTheNetwork(connection) + rescued < connection.cwnd) {',
            'while(inTheNetwork(connection) + rescued + effectiveMss(connection) <= connection.cwnd) {'),
    _mutant('(4.3): the rescue may go beside the first hole',
            'connection.sack.rescueAfter = connection.sack.retxPtr;',
            'connection.sack.rescueAfter = connection.sndUna - 1U;'),
    _mutant('NextSeg without a block: the flight is filled from the bottom instead of the rescue',
            '                if(connection.sack.count == 0 && !Sack::overtaken(connection)) {\n'
            '                    std::uint32_t const sent',
            '                if(false) {\n                    std::uint32_t const sent'),
    # B014: a hole that is lost still counted in `pipe` - the second hole repaired a round trip late.
    _mutant('SetPipe: every hole counts as in the network',
            '                std::uint32_t octets = lost ? 0U : length;   // (a)',
            '                std::uint32_t octets = lost ? length : length;   // (a)',
            file='src/kvasir/Net/TcpSack.hpp'),
    _mutant('IsLost: the octet rule needs a fourth segment',
            '|| held > (Traits::tcpDupAckThreshold - 1U)', '|| held > (Traits::tcpDupAckThreshold)',
            file='src/kvasir/Net/TcpSack.hpp'),
]

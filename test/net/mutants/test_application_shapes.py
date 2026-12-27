"""Mutants for the trait sets of an application's shape (test/net/test_application_shapes.cpp): a value the set has and
the library does not take from it, at the limit the value names."""

_NET = 'src/kvasir/Net/'


def _mutant(name, file, old, new):
    return {'name': name, 'file': _NET + file, 'old': old, 'new': new, 'target': 'test_application_shapes',
            'command': ['{build}/net/test_application_shapes']}


MUTANTS = [
    _mutant('the admin session budget is the library default, whatever the traits say', 'LineCommandServer.hpp',
            'TokenBucket<Clock> sessions_{Traits::adminSessionRate};',
            'TokenBucket<Clock> sessions_{BaseNetTraits::adminSessionRate};'),
    _mutant('the UDP dispatch table has room for eight service sockets', 'Udp.hpp',
            'std::size_t MaxSockets = Traits::udpSockets + Traits::udpServiceSockets>',
            'std::size_t MaxSockets = Traits::udpSockets + 8>'),
    _mutant('the listener table has room for four ports', 'Tcp.hpp',
            'std::array<Listener, Traits::tcpListeners> listeners{};',
            'std::array<Listener, 4> listeners{};'),
    _mutant('a DHCP server that found no free socket does not ask again', 'DhcpServer.hpp',
            '                if(!reportedNoSocket) {\n                    reportedNoSocket = true;\n',
            '                if(!reportedNoSocket) {\n                    running          = false;\n'
            '                    reportedNoSocket = true;\n'),
    _mutant('the chunk budget is the default, whatever the driver traits say', 'drivers/Tc6/Tc6Raw.hpp',
            'auto const budget = now + timings.chunkBudget;',
            'auto const budget = now + Timing{}.chunkBudget;'),
    _mutant("the link ring is not divided: each receiver is offered all of it", 'Tcp.hpp',
            'ringForReceivers() / std::max<std::size_t>(1, receivers);',
            'ringForReceivers() + 0 * receivers;'),
    _mutant('a handshake beside other receivers is offered one segment', 'Tcp.hpp',
            '            return 2 * segment;',
            '            return segment;'),
    _mutant('the driver does not tell what its budget left in the chip', 'drivers/Tc6/Tc6Raw.hpp',
            'if(receiveBlocksAvailable_ > 0) { stack.tcp.ringLeftUnread(); }', ''),
    _mutant('the driver always says it left frames in the chip', 'drivers/Tc6/Tc6Raw.hpp',
            'if(receiveBlocksAvailable_ > 0) { stack.tcp.ringLeftUnread(); }', 'stack.tcp.ringLeftUnread();'),
    # testATurnIsToldBetweenTwoFrames
    _mutant('the turn a frame frees waits for the last frame of the pass', 'drivers/Tc6/Tc6Raw.hpp',
            'if(std::exchange(frameRead_, false)) { stack.tcp.tellTurns(now); }', ''),
    _mutant('between two frames no turn is given, only told', 'Tcp.hpp',
            'if(!turnsAreTaken()) { return; }\n            giveTurns(now);',
            'if(!turnsAreTaken()) { return; }'),
    _mutant('a turn given between two frames is not told', 'Tcp.hpp',
            'if(turnToTell(connection) && canReceive(connection.state)\n'
            '                   && connection.rx.freeSpace() >= fullSegment(connection) && !host().stagingFull())',
            'if(false)'),
    _mutant('a turn between two frames is given whatever the ring holds', 'Tcp.hpp',
            'if(others != 0 && others + taken > ring) {',
            'if(others != 0 && others + taken > 100 * ring) {'),
]

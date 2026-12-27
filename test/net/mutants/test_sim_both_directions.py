"""Mutants the test `test_sim_both_directions` has to notice (tools/net_mutate.py).

Uploads beside downloads whose send rings hold the shared arena, on a link whose receive ring holds two frames: each
mutant brings back one of the ways the uploads stood still - a handshake cut to what the arena lends at the moment, less
than a segment left counted as a frame held, a part for connections that send now and then, window updates refused by a
staging ring full of data - or gives turns the ring has no room for.
"""


def _mutant(name, old, new, file='src/kvasir/Net/Tcp.hpp'):
    return {'name': name, 'file': file, 'old': old, 'new': new,
            'target': 'test_sim_both_directions', 'command': ['{build}/net/test_sim_both_directions']}


MUTANTS = [
    _mutant('the handshake offers what the arena lends', 'return kept && room != 0 ? offer : std::min(room, offer);',
            'return kept && room >= offer ? offer : std::min(room, offer);'),
    _mutant('less than a segment left holds a frame',
            'if(!connection.ringTurn.due && partUsedUp(connection)) { return 0; }',
            'if(!connection.ringTurn.due && leftOf(connection) == 0) { return 0; }'),
    # connectionsThatSendNowAndThenLeaveTheRing
    _mutant('a connection that lets its offers stand has a part',
            'canReceive(connection.state) && !connection.ringTurn.idle()\n            && (receiving',
            'canReceive(connection.state)\n            && (receiving'),
    _mutant('one that lets its offers stand waits for a turn',
            'return !connection.ringTurn.idle() && turnsAreTaken();', 'return turnsAreTaken();'),
    _mutant('nothing is kept free for the messages',
            'ring - std::min(ring, messages_));', 'ring - 0 * messages_);'),
    _mutant('a turn is given whatever the ring holds',
            'if(others != 0 && others + taken > ring) {',
            'if(others != 0 && others + taken > 100 * ring) {'),
    # theLineIsTheChips
    _mutant('every chip has the line of a 10BASE-T1S segment', 'medium_{chip.bus.lineByteTime,',
            'medium_{tc6.bus.lineByteTime,', 'test/net/test_sim_both_directions.cpp'),
    # passesLongerThanTheRoundTrip
    # whatShorterSegmentsLeaveOfATurnIsAFrame
    _mutant('what whole segments leave of a turn is no frame',
            'return (promised + sent - 1) / sent * ringSegment;',
            'return std::max<std::size_t>(1, promised / sent) * ringSegment;'),
    # turnsAreNotToldInPairs, datagramsLeaveTheTurns
    _mutant('an offer runs out before its segment is there',
            'if(look_.betweenFrames) {', 'if(false && look_.betweenFrames) {'),
    _mutant('a frame a little late takes a turn from the uploads',
            'fills * segments + fills / 16 * others', 'fills * 3 / 4 * segments + fills / 16 * others'),
]

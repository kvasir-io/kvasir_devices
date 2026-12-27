"""Mutants of the shared receive ring of two frames on a half-duplex segment (10BASE-T1S), and of its medium."""

MUTANTS = [
    # A link that holds two full frames (onASegment, the 10BASE-T1S device of SimChips.hpp): what giveTurns keeps free
    # beside the turns, and the acknowledgement of a lone receiver's last segment of its part.
    {
        'name': 'a turn keeps two segments free whatever the ring',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''taken  = more + turnReserve(ring);''',
        'new': '''taken  = more + 2 * ringSegment;''',
        'target': 'test_sim_ring_segment',
        'command': ['{build}/net/test_sim_ring_segment'],
    },
    {
        'name': "a lone receiver's last segment of its part waits for a second",
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            return seqGt(connection.rcvAdv, connection.rcvNxt)
                && connection.rcvAdv - connection.rcvNxt < 2 * segment;''',
        'new': '''            return false && connection.rcvAdv - connection.rcvNxt < 2 * segment;''',
        'target': 'test_sim_ring_segment',
        'command': ['{build}/net/test_sim_ring_segment'],
    },
    {
        'name': "an answering connection's last segment of its part is acknowledged at once beside its answer",
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''} else if(lastSegmentOfPart(connection) && !answers(connection)) {''',
        'new': '''} else if(lastSegmentOfPart(connection)) {''',
        'target': 'test_sim_ring_segment',
        'command': ['{build}/net/test_sim_ring_segment'],
    },
    {
        'name': 'a ring of three segments keeps two free beside the turns',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''ring > 2 * ringSegment ? ring - 2 * ringSegment''',
        'new': '''ring > 2 * ringSegment ? ring - 1 * ringSegment''',
        'target': 'test_sim_ring_segment',
        'command': ['{build}/net/test_sim_ring_segment'],
    },
    # The half-duplex medium (Impairment.hpp Medium, theMediumTakesTurns) and a device's transmit credits on it.
    {
        'name': 'the medium serves one side first, not in turn',
        'file': 'test/net/Impairment.hpp',
        'old': '''if(!next || at < start || (at == start && side != lastSide_)) {''',
        'new': '''if(!next || at < start) {''',
        'target': 'test_sim_ring_segment',
        'command': ['{build}/net/test_sim_ring_segment'],
    },
    {
        'name': 'a frame ready later holds up one ready earlier',
        'file': 'test/net/Impairment.hpp',
        'old': '''auto const at = std::max(waiting_[side].front().ready, freeAt_);''',
        'new': '''auto const at = std::max('''
               '''waiting_[1].empty() ? waiting_[side].front().ready : waiting_[1].front().ready, freeAt_);''',
        'target': 'test_sim_ring_segment',
        'command': ['{build}/net/test_sim_ring_segment'],
    },
    {
        'name': "a device on a medium writes past its chip's transmit memory",
        'file': 'test/net/DeviceTime.hpp',
        'old': '''             > spec_.txFrames * full;''',
        'new': '''             > 50 * spec_.txFrames * full;''',
        'target': 'test_sim_ring_segment',
        'command': ['{build}/net/test_sim_ring_segment'],
    },
    {
        'name': 'a small frame fills as much of the transmit memory as a full one',
        'file': 'test/net/DeviceTime.hpp',
        'old': '''        if(spec_.ringUnit == 0) {
            return spec_.medium''',
        'new': '''        if(true || spec_.ringUnit == 0) {
            return spec_.medium''',
        'target': 'test_sim_ring_segment',
        'command': ['{build}/net/test_sim_ring_segment'],
    },
    {
        'name': 'a frame takes octets of the transmit memory, not whole buffers',
        'file': 'test/net/Impairment.hpp',
        'old': '''(frame.frame.size() + unit - 1) / unit * unit;''',
        'new': '''frame.frame.size() + unit - unit;''',
        'target': 'test_sim_ring_segment',
        'command': ['{build}/net/test_sim_ring_segment'],
    },
    {
        'name': 'a frame through still holds its transmit buffers',
        'file': 'test/net/Impairment.hpp',
        'old': '''            if(frame.end > now) { add(frame); }''',
        'new': '''            add(frame);''',
        'target': 'test_sim_ring_segment',
        'command': ['{build}/net/test_sim_ring_segment'],
    },
    {
        'name': 'the T1S device takes a millisecond a pass: one echo answers in pairs',
        'file': 'test/net/SimChips.hpp',
        'old': '''    .perWrite           = 70us,
    .perPass            = 15us,''',
        'new': '''    .perWrite           = 70us,
    .perPass            = 1000us,''',
        'target': 'test_sim_ring_segment',
        'command': ['{build}/net/test_sim_ring_segment'],
    },
    {
        'name': 'every echo answer counted as one of a pair',
        'file': 'test/net/SimSharedRing.hpp',
        'old': '''advance < 2 * std::int32_t{segmentPayload} ? 1''',
        'new': '''advance < 2 * std::int32_t{segmentPayload} ? 2''',
        'target': 'test_sim_ring_segment',
        'command': ['{build}/net/test_sim_ring_segment'],
    },
    {
        'name': 'the Linux-like client acknowledges only every second segment',
        'file': 'test/net/test_sim_ring_segment.cpp',
        'old': '''    static constexpr std::chrono::milliseconds tcpDelayedAck{1};''',
        'new': '''    static constexpr std::chrono::milliseconds tcpDelayedAck{40};''',
        'target': 'test_sim_ring_segment',
        'command': ['{build}/net/test_sim_ring_segment'],
    },
]

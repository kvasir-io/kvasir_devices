"""Mutants of the radio's staging ring and of the reserve in front of it, and of the model's bus credit."""

_SIM = {'target': 'test_sim_ring_radio',
        'command': ['{build}/net/test_sim_ring_radio']}

MUTANTS = [
    dict(_SIM, name='new data takes the staging ring to its last frame', file='src/kvasir/Net/Tcp.hpp',
         old='''            if(!host().roomForNewData()) {''',
         new='''            if(false && !host().roomForNewData()) {'''),
    dict(_SIM, name='the reserve is one frame short', file='src/kvasir/Net/Host.hpp',
         old='''staging->size() + (reserve == 0 ? 1 : reserve) < staging->capacity();''',
         new='''staging->size() + (reserve == 0 ? 1 : reserve) <= staging->capacity();'''),
    dict(_SIM, name='the descriptor link stages into no ring the stack sees',
         file='src/kvasir/Net/drivers/Linux/FdLink.hpp',
         old='''        stack.host.stagesInto(txStage);''', new=''),
    dict(_SIM, name='a frame read from the radio brings no credit', file='test/net/DeviceTime.hpp',
         old='''        charge(now, std::span<std::byte const>{frame});
        learnCredit(now);''', new='''        charge(now, std::span<std::byte const>{frame});'''),
    dict(_SIM, name='the radio takes frames past its credit', file='test/net/DeviceTime.hpp',
         old='''        if(spec_.creditFrames != 0 && written_ >= creditEnd_) {''',
         new='''        if(spec_.creditFrames != 0 && written_ > creditEnd_) {'''),
    dict(_SIM, name='a header alone though the chip has no credit to give', file='test/net/DeviceTime.hpp',
         old='''            && sentOn(now) + spec_.creditFrames > creditEnd_;''',
         new='''            && sentOn(now) + spec_.creditFrames >= creditEnd_;'''),
    dict(_SIM, name='new data held back is not counted', file='src/kvasir/Net/Tcp.hpp',
         old='''            if(!host().roomForNewData()) {
                ++host().stats.tcpSendBackpressure;
                break;''',
         new='''            if(!host().roomForNewData()) {
                break;'''),
    dict(_SIM, name='a stack whose driver stages into no ring has no room', file='src/kvasir/Net/Host.hpp',
         old='''        if(staging == nullptr || (reserve == 0 && !questionWaits)) { return true; }''',
         new='''        if(staging == nullptr) { return false; }
        if(reserve == 0 && !questionWaits) { return true; }'''),
    dict(_SIM, name='on a medium the radio grants credit for a frame still waiting for the air',
         file='test/net/DeviceTime.hpp',
         old='''            return sent_ - spec_.medium->pending(spec_.mediumSide, now.time_since_epoch());''',
         new='''            return sent_;'''),
    dict(_SIM, name='a frame of the header alone brings no credit', file='test/net/DeviceTime.hpp',
         old='''                     spec_.byteTime * static_cast<std::int64_t>(creditHeaderBytes) + spec_.perRead);
                learnCredit(now);''',
         new='''                     spec_.byteTime * static_cast<std::int64_t>(creditHeaderBytes) + spec_.perRead);'''),
    dict(_SIM, name='a frame of the header alone costs the bus nothing', file='test/net/DeviceTime.hpp',
         old='''                     spec_.byteTime * static_cast<std::int64_t>(creditHeaderBytes) + spec_.perRead);''',
         new='''                     std::chrono::nanoseconds{0});'''),
    # FlowCheck repeatedAck in the radio's runs: one answer to each segment refused (RFC 7323 section 5.3, R1).
    dict(_SIM, name='a segment refused is answered twice', file='src/kvasir/Net/Tcp.hpp',
         old='''        if(outOfWindowAnswerHeldBack(connection.outOfWindowAckAt, segment, now)) { return; }
        sendAck(connection, now);''',
         new='''        if(outOfWindowAnswerHeldBack(connection.outOfWindowAckAt, segment, now)) { return; }
        sendAck(connection, now);
        sendAck(connection, now);'''),
]

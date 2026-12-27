"""Mutants the test `test_neighbor_full_ring` has to notice (tools/net_mutate.py)."""

CACHE = 'src/kvasir/Net/NeighborCache.hpp'
ARP = 'src/kvasir/Net/Arp.hpp'
IPV6 = 'src/kvasir/Net/Ipv6.hpp'
UDP = 'src/kvasir/Net/Udp.hpp'
HOST = 'src/kvasir/Net/Host.hpp'
STACK = 'src/kvasir/Net/NetStack.hpp'


def _mutant(name, file, old, new):
    return {
        'name': name,
        'file': file,
        'old': old,
        'new': new,
        'target': 'test_neighbor_full_ring',
        'command': ['{build}/net/test_neighbor_full_ring'],
    }


MUTANTS = [
    _mutant('a refused probe is counted as sent', CACHE,
            '''            if(taken) {
                ++self''',
            '''            if(taken || record != nullptr) {
                ++self'''),
    _mutant('a refused probe is waited for', CACHE,
            '''        if(taken) { entry.reach.probeAt = now + Policy::retryInterval; }''',
            '''        entry.reach.probeAt = now + Policy::retryInterval;'''),
    _mutant('a refused probe keeps the record of its question', CACHE,
            '''if(record != nullptr) { record->used = false; }''',
            ''''''),
    _mutant('a refused question to everybody is taken for asked', CACHE,
            '''        record->owed = !self.solicitNeighbor(address);''',
            '''        (void)self.solicitNeighbor(address);'''),
    _mutant('a question owed is never asked', CACHE,
            '''            if(record.owed) { self.askOwed(record, now); }''',
            '''            if(record.owed && !record.used) { self.askOwed(record, now); }'''),
    _mutant('a question owed is asked for ever', CACHE,
            '''            record.owed = false;
            record.at   = now;
        }''',
            '''            record.at   = now;
        }'''),
    _mutant('a question owed is asked once more only', CACHE,
            '''        if(self.solicitNeighbor(record.address)) {
            record.owed = false;''',
            '''        record.owed = false;
        if(self.solicitNeighbor(record.address)) {'''),
    _mutant('a question owed asked nobody, and an answer to it is waited for', CACHE,
            '''            if(record.used && !record.owed && record.address == address''',
            '''            if(record.used && record.address == address'''),
    _mutant('the interval runs from the refusal, not from the question that left', CACHE,
            '''            record.owed = false;
            record.at   = now;
        }''',
            '''            record.owed = false;
        }'''),
    _mutant('an ARP request always says it was sent', ARP,
            '''        return host().asked(frame.send(frameSize));
    }
''',
            '''        (void)host().asked(frame.send(frameSize));
        return true;
    }
'''),
    _mutant('a Neighbor Solicitation always says it was sent', IPV6,
            '''        writeLinkLayerOption(message.subspan(24), icmp6::optSrcLinkAddr, host().mac);
        return host().asked(finishIcmp6(f, src, dst, 32));''',
            '''        writeLinkLayerOption(message.subspan(24), icmp6::optSrcLinkAddr, host().mac);
        (void)host().asked(finishIcmp6(f, src, dst, 32));
        return true;'''),
    _mutant('a refused ARP reply is not counted', ARP,
            '''        ++host().stats.neighborAnswersRefused;''',
            '''        '''),
    _mutant('an ARP reply that left is counted as refused', ARP,
            '''            if(frame.send(frameSize)) { return; }''',
            '''            (void)frame.send(frameSize);'''),
    _mutant('a Neighbor Advertisement that left is counted as refused', IPV6,
            '''        if(!advertise(advertised, destination, dstMac, solicited)) {''',
            '''        (void)advertise(advertised, destination, dstMac, solicited);
        {'''),
    _mutant('a refused Neighbor Advertisement is not counted', IPV6,
            '''        if(!advertise(advertised, destination, dstMac, solicited)) {''',
            '''        if(!advertise(advertised, destination, dstMac, solicited) && false) {'''),
    _mutant('a refused Neighbor Advertisement through the cache is not counted', IPV6,
            '''                return;
            }
        }
        ++host().stats.neighborAnswersRefused;''',
            '''                return;
            }
        }'''),
    _mutant('a flood of datagrams takes the reserve', UDP,
            '''        if(portClass == PortClass::bulk && !host->roomForNewData()) {''',
            '''        if(portClass == PortClass::bulk && !host->roomForNewData() && host->pool == nullptr) {'''),
    _mutant('a service port leaves the reserve free as well', UDP,
            '''        if(portClass == PortClass::bulk && !host->roomForNewData()) {''',
            '''        if(!host->roomForNewData()) {'''),
    _mutant('a datagram refused for the reserve is not counted', UDP,
            '''        if(portClass == PortClass::bulk && !host->roomForNewData()) {
            pkt.reset();
            ++host->stats.udpSendRefused;''',
            '''        if(portClass == PortClass::bulk && !host->roomForNewData()) {
            pkt.reset();'''),
    _mutant('a socket forgets the class it was bound with', STACK,
            '''            socket.portClass = which;''',
            '''            socket.portClass = which == PortClass::service ? PortClass::bulk : which;'''),
    # Nor kept for ever: the place a question gets, and the bound in time where it gets none.
    _mutant('a refused ARP request keeps no place', ARP,
            '''        return host().asked(frame.send(frameSize));
    }
''',
            '''        return frame.send(frameSize);
    }
'''),
    _mutant('a refused Neighbor Solicitation keeps no place', IPV6,
            '''        writeLinkLayerOption(message.subspan(24), icmp6::optSrcLinkAddr, host().mac);
        return host().asked(finishIcmp6(f, src, dst, 32));''',
            '''        writeLinkLayerOption(message.subspan(24), icmp6::optSrcLinkAddr, host().mac);
        return finishIcmp6(f, src, dst, 32);'''),
    _mutant('nobody else may ask while a question is owed', CACHE,
            '''        if(self.solicitNeighbor(record.address)) {
            record.owed = false;
            record.at   = now;
        }''',
            '''        record.at   = now;
        record.owed = !self.solicitNeighbor(record.address);'''),
    _mutant('a probe that asked instead leaves the question owed', CACHE,
            '''                free = &record;
                break;''',
            '''                record.at = now;
                return &record;'''),
    _mutant('without a reserve a waiting question keeps no place', HOST,
            '''        if(staging == nullptr || (reserve == 0 && !questionWaits)) { return true; }''',
            '''        if(staging == nullptr || reserve == 0) { return true; }'''),
    _mutant('without a reserve new data leaves a place though nobody asks', HOST,
            '''        if(staging == nullptr || (reserve == 0 && !questionWaits)) { return true; }''',
            '''        if(staging == nullptr) { return true; }'''),
    _mutant('the place kept for a question is not given back', STACK,
            '''        host.questionWaits = false;
''', ''''''),
    _mutant('a refused ARP reply keeps a place', ARP,
            '''            if(frame.send(frameSize)) { return; }''',
            '''            if(host().asked(frame.send(frameSize))) { return; }'''),
    _mutant('a refused advertisement keeps a place', IPV6,
            '''        if(!advertise(advertised, destination, dstMac, solicited)) {''',
            '''        if(!host().asked(advertise(advertised, destination, dstMac, solicited))) {'''),
    _mutant('a probe is refused for ever', CACHE,
            '''                    entry.valid = false;
                    return;''',
            '''                    return;'''),
    _mutant('a probe refused as long as the probes take ends the neighbour', CACHE,
            '''>= Policy::delayFirstProbe + 2 * Policy::maxProbes * Policy::retryInterval)''',
            '''>= Policy::delayFirstProbe + Policy::maxProbes * Policy::retryInterval)'''),
    _mutant('a neighbour given up for refused probes is not counted', CACHE,
            '''                    ++self.host_.get().stats.neighborUnreachable;
                    entry.valid = false;''',
            '''                    entry.valid = false;'''),
]

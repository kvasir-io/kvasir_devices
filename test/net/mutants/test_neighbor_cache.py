"""Mutants the test `test_neighbor_cache` has to notice (tools/net_mutate.py)."""

MUTANTS = [
    {
        'name': 'the first place gives way, whatever waits there',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '''            if(parked.retries > longest->retries
               || (parked.retries == longest->retries && parked.nextRetry < longest->nextRetry))''',
        'new': '''            if(false)''',
        'target': 'test_neighbor_cache',
        'command': ['{build}/net/test_neighbor_cache'],
    },
    {
        'name': 'the frame that waited least gives way',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '''parked.nextRetry < longest->nextRetry''',
        'new': '''parked.nextRetry > longest->nextRetry''',
        'target': 'test_neighbor_cache',
        'command': ['{build}/net/test_neighbor_cache'],
    },
    {
        'name': 'not counted',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '''        ++host().stats.neighborParkedDropped;
        longest->frame = Packet<Traits>{};
''',
        'new': '''        longest->frame = Packet<Traits>{};
''',
        'target': 'test_neighbor_cache',
        'command': ['{build}/net/test_neighbor_cache'],
    },
    {
        'name': 'neighborFlushDropped is not counted (NeighborCache.hpp:392)',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '''        if(!host().sendPacket(std::move(parked.frame))) { ++host().stats.neighborFlushDropped; }''',
        'new': '''        if(!host().sendPacket(std::move(parked.frame))) {  }''',
        'target': 'test_neighbor_cache',
        'command': ['{build}/net/test_neighbor_cache'],
    },
    {
        'name': 'packetPoolExhausted is not counted (NeighborCache.hpp:452)',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '''            ++host().stats.packetPoolExhausted;''',
        'new': '''            ''',
        'target': 'test_neighbor_cache',
        'command': ['{build}/net/test_neighbor_cache'],
    },
    {
        'name': 'ARP: a hardware address length other than six is read as six',
        'file': 'src/kvasir/Net/Arp.hpp',
        'old': '''body[hardwareLengthOffset] != std::byte{hLen}''',
        'new': '''false''',
        'target': 'test_neighbor_cache',
        'command': ['{build}/net/test_neighbor_cache'],
    },
    {
        'name': 'ARP: a protocol address length other than four is read as four',
        'file': 'src/kvasir/Net/Arp.hpp',
        'old': '''body[protocolLengthOffset] != std::byte{pLen}''',
        'new': '''false''',
        'target': 'test_neighbor_cache',
        'command': ['{build}/net/test_neighbor_cache'],
    },
    # probeLastHeard (the silent-link watch's question): an entry learned at the clock's epoch is one learned.
    {
        'name': 'an entry that expires at the epoch reads as never learned',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '''            if(entry.expiry.set() && (last == nullptr || last->expiry.at() < entry.expiry.at())) {''',
        'new': '''            if(entry.expiry.set() && entry.expiry.at() != time_point{}
               && (last == nullptr || last->expiry.at() < entry.expiry.at())) {''',
        'target': 'test_neighbor_cache',
        'command': ['{build}/net/test_neighbor_cache'],
    },
    {
        'name': 'a slot that never held a neighbour is asked',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '''            if(entry.expiry.set() && (last == nullptr || last->expiry.at() < entry.expiry.at())) {''',
        'new': '''            if(last == nullptr || last->expiry.at() < entry.expiry.at()) {''',
        'target': 'test_neighbor_cache',
        'command': ['{build}/net/test_neighbor_cache'],
    },
    {
        'name': 'the neighbour heard from first is asked',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '''(last == nullptr || last->expiry.at() < entry.expiry.at())''',
        'new': '''(last == nullptr || last->expiry.at() > entry.expiry.at())''',
        'target': 'test_neighbor_cache',
        'command': ['{build}/net/test_neighbor_cache'],
    },
    # PacketPool::receiveReserve: a frame waits for its neighbour only beside the answers' two frame slots.
    {
        'name': 'a copied frame is parked in the receive reserve (NeighborCache.hpp parkCopy)',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '''        if(!mayPark(frame.size())) { return false; }   // the packet goes back''',
        'new': '''''',
        'target': 'test_neighbor_cache',
        'command': ['{build}/net/test_neighbor_cache'],
    },
    {
        'name': 'a frame handed over in its packet is parked in the receive reserve (NeighborCache.hpp parkPacket)',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '''        if(host().pool != nullptr && !mayPark(frame.size())) {''',
        'new': '''        if(false) {''',
        'target': 'test_neighbor_cache',
        'command': ['{build}/net/test_neighbor_cache'],
    },
    {
        'name': 'parking leaves one frame slot less than the reserve (NeighborCache.hpp mayPark)',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '''        if(host().pool->leavesReserve(size, /*taken=*/true)) { return true; }''',
        'new': '''        if(host().pool->leavesReserve(size, /*taken=*/false)) { return true; }''',
        'target': 'test_neighbor_cache',
        'command': ['{build}/net/test_neighbor_cache'],
    },
    {
        'name': 'a frame not parked at the reserve is not counted (NeighborCache.hpp mayPark)',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '''        if(host().pool->leavesReserve(size, /*taken=*/true)) { return true; }
        ++host().stats.neighborParkedDropped;''',
        'new': '''        if(host().pool->leavesReserve(size, /*taken=*/true)) { return true; }''',
        'target': 'test_neighbor_cache',
        'command': ['{build}/net/test_neighbor_cache'],
    },
    # Dispatch: what sendResolved says became of the frame - sent, parked (as good as sent), refused.
    {
        'name': 'a frame the driver refused says sent (sendResolved, copy)',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '''return self.host().sendFrame(frame) ? Dispatch::sent : Dispatch::refused;''',
        'new': '''return self.host().sendFrame(frame) ? Dispatch::sent : Dispatch::sent;''',
        'target': 'test_neighbor_cache',
        'command': ['{build}/net/test_neighbor_cache'],
    },
    {
        'name': 'a frame the driver refused says sent (sendResolved, packet)',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '''return self.host().sendPacket(std::move(frame)) ? Dispatch::sent : Dispatch::refused;''',
        'new': '''return self.host().sendPacket(std::move(frame)) ? Dispatch::sent : Dispatch::sent;''',
        'target': 'test_neighbor_cache',
        'command': ['{build}/net/test_neighbor_cache'],
    },
    {
        'name': 'a resolved frame that left says parked (sendResolved, copy)',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '''return self.host().sendFrame(frame) ? Dispatch::sent : Dispatch::refused;''',
        'new': '''return self.host().sendFrame(frame) ? Dispatch::parked : Dispatch::refused;''',
        'target': 'test_neighbor_cache',
        'command': ['{build}/net/test_neighbor_cache'],
    },
    {
        'name': 'a copied frame that waits says sent',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '''        bool const parked = self.parkCopy(nexthop, frame, now);
        self.solicit(nexthop, now);
        return parked ? Dispatch::parked : Dispatch::refused;''',
        'new': '''        bool const parked = self.parkCopy(nexthop, frame, now);
        self.solicit(nexthop, now);
        return parked ? Dispatch::sent : Dispatch::refused;''',
        'target': 'test_neighbor_cache',
        'command': ['{build}/net/test_neighbor_cache'],
    },
    {
        'name': 'a copied frame with no place to wait says parked',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '''        bool const parked = self.parkCopy(nexthop, frame, now);
        self.solicit(nexthop, now);
        return parked ? Dispatch::parked : Dispatch::refused;''',
        'new': '''        bool const parked = self.parkCopy(nexthop, frame, now);
        self.solicit(nexthop, now);
        return parked ? Dispatch::parked : Dispatch::parked;''',
        'target': 'test_neighbor_cache',
        'command': ['{build}/net/test_neighbor_cache'],
    },
    {
        'name': 'a packet that waits says sent',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '''        bool const parked = self.parkPacket(nexthop, std::move(frame), now);
        self.solicit(nexthop, now);
        return parked ? Dispatch::parked : Dispatch::refused;''',
        'new': '''        bool const parked = self.parkPacket(nexthop, std::move(frame), now);
        self.solicit(nexthop, now);
        return parked ? Dispatch::sent : Dispatch::refused;''',
        'target': 'test_neighbor_cache',
        'command': ['{build}/net/test_neighbor_cache'],
    },
    {
        'name': 'a packet with no place to wait says parked',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '''        bool const parked = self.parkPacket(nexthop, std::move(frame), now);
        self.solicit(nexthop, now);
        return parked ? Dispatch::parked : Dispatch::refused;''',
        'new': '''        bool const parked = self.parkPacket(nexthop, std::move(frame), now);
        self.solicit(nexthop, now);
        return parked ? Dispatch::parked : Dispatch::parked;''',
        'target': 'test_neighbor_cache',
        'command': ['{build}/net/test_neighbor_cache'],
    },
    {
        'name': 'parkCopy says parked without a pool',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '''        if(host().pool == nullptr) { return false; }''',
        'new': '''        if(host().pool == nullptr) { return true; }''',
        'target': 'test_neighbor_cache',
        'command': ['{build}/net/test_neighbor_cache'],
    },
    {
        'name': 'parkCopy says parked when the pool had no packet',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '''            return false;   // pool exhausted: drop, exactly as a full queue would''',
        'new': '''            return true;   // pool exhausted: drop, exactly as a full queue would''',
        'target': 'test_neighbor_cache',
        'command': ['{build}/net/test_neighbor_cache'],
    },
    {
        'name': 'parkCopy says parked for a frame refused the receive reserve',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '''        if(!mayPark(frame.size())) { return false; }   // the packet goes back''',
        'new': '''        if(!mayPark(frame.size())) { return true; }   // the packet goes back''',
        'target': 'test_neighbor_cache',
        'command': ['{build}/net/test_neighbor_cache'],
    },
    {
        'name': 'parkCopy says not parked for a frame it parked',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '''        arm(*slot, nexthop, now);
        return true;
    }

    // Park a packet''',
        'new': '''        arm(*slot, nexthop, now);
        return false;
    }

    // Park a packet''',
        'target': 'test_neighbor_cache',
        'command': ['{build}/net/test_neighbor_cache'],
    },
    {
        'name': 'parkPacket says parked for a packet refused the receive reserve',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '''            frame.reset();
            return false;''',
        'new': '''            frame.reset();
            return true;''',
        'target': 'test_neighbor_cache',
        'command': ['{build}/net/test_neighbor_cache'],
    },
    {
        'name': 'parkPacket says not parked for a packet it parked',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '''        arm(*slot, nexthop, now);
        return true;
    }
};''',
        'new': '''        arm(*slot, nexthop, now);
        return false;
    }
};''',
        'target': 'test_neighbor_cache',
        'command': ['{build}/net/test_neighbor_cache'],
    },
]

# Neighbour cache: unreachability detection by default, frames from an address that went dropped, a poisoned
# ARP reply let go (NeighborCache.hpp).
MUTANTS += [
    {
        'name': 'any frame is read as IPv4',
        'file': 'src/kvasir/Net/Host.hpp',
        'old': '''        if((type != EtherType::ipv4 && type != EtherType::arp) || packet.size() < at + 4) {''',
        'new': '''        if(packet.size() < at + 4) {''',
        'target': 'test_neighbor_cache',
        'command': ['{build}/net/test_neighbor_cache'],
    },
    {
        'name': 'any frame is read as IPv6',
        'file': 'src/kvasir/Net/Host.hpp',
        'old': '''        if(type == EtherType::ipv6) {''',
        'new': '''        if(type != EtherType::ipv4 && type != EtherType::arp) {''',
        'target': 'test_neighbor_cache',
        'command': ['{build}/net/test_neighbor_cache'],
    },
    {
        'name': 'a link-local IPv6 source is read as gone',
        'file': 'src/kvasir/Net/Host.hpp',
        'old': '''            return !source.isUnspecified() && !isOurUnicast(IpAddr{source});
        }''',
        'new': '''            return !source.isUnspecified() && !(ownsV6(source) || ownsDhcpV6(source));
        }''',
        'target': 'test_neighbor_cache',
        'command': ['{build}/net/test_neighbor_cache'],
    },
    # A group hardware address is no neighbour's (testAnArpSenderWithAGroupAddressIsNoNeighbour).
    {
        'name': 'a group hardware address is learned',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '        if(isGroupMac(hardwareAddress)) {\n            ++host_.get().stats.neighborGroupMacRefused;\n            return;\n        }\n',
        'new': '',
        'target': 'test_neighbor_cache',
        'command': ['{build}/net/test_neighbor_cache'],
    },
    {
        'name': 'a group hardware address is refused uncounted',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '        if(isGroupMac(hardwareAddress)) {\n            ++host_.get().stats.neighborGroupMacRefused;\n            return;\n        }\n',
        'new': '        if(isGroupMac(hardwareAddress)) {\n            return;\n        }\n',
        'target': 'test_neighbor_cache',
        'command': ['{build}/net/test_neighbor_cache'],
    },
    {
        'name': 'only the broadcast address is refused',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '        if(isGroupMac(hardwareAddress)) {',
        'new': '        if(hardwareAddress == broadcastMac) {',
        'target': 'test_neighbor_cache',
        'command': ['{build}/net/test_neighbor_cache'],
    },
    {
        'name': 'an ARP request from a group hardware address is answered',
        'file': 'src/kvasir/Net/Arp.hpp',
        'old': '        if(operation == opRequest && addressedToUs && !isGroupMac(senderMac)) {',
        'new': '        if(operation == opRequest && addressedToUs) {',
        'target': 'test_neighbor_cache',
        'command': ['{build}/net/test_neighbor_cache'],
    },
    # Parked frames for one neighbour leave in the order they were parked (flushPending), not in the order of their
    # places: two SYN-ACKs of one handshake left newest first (fuzz_sim's syn_acks_released_newest_first).
    {
        'name': 'parked frames leave in the order of their places',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '''                       || static_cast<std::int16_t>(parked.order - oldest->order) < 0))''',
        'new': '''                       || false))''',
        'target': 'test_neighbor_cache',
        'command': ['{build}/net/test_neighbor_cache'],
    },
    {
        'name': 'the parking order is compared as plain numbers',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '''                       || static_cast<std::int16_t>(parked.order - oldest->order) < 0))''',
        'new': '''                       || parked.order < oldest->order))''',
        'target': 'test_neighbor_cache',
        'command': ['{build}/net/test_neighbor_cache'],
    },
    {
        'name': 'the parking order is not counted',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '''        slot.order = parked_++;''',
        'new': '''        slot.order = parked_;''',
        'target': 'test_neighbor_cache',
        'command': ['{build}/net/test_neighbor_cache'],
    },
    {
        'name': 'service releases a resolved frame alone, in the order of the places',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '''                self.flushPending(parked.nexthop, *hardwareAddress);''',
        'new': '''                std::ranges::copy(hardwareAddress->octets, parked.frame.data().begin());
                self.sendParked(parked);''',
        'target': 'test_neighbor_cache',
        'command': ['{build}/net/test_neighbor_cache'],
    },
]

"""Mutants the test `test_refused_probes` has to notice (tools/net_mutate.py)."""


def _mutant(name, file, old, new):
    return {
        'name': name,
        'file': f'src/kvasir/Net/{file}',
        'old': old,
        'new': new,
        'target': 'test_refused_probes',
        'command': ['{build}/net/test_refused_probes'],
    }


MUTANTS = [
    # Probes: counted when they left, waited for from the last, by every one of the four that ask.
    _mutant('a refused ARP probe counts as asked', 'Arp.hpp',
            '''        if(now < next || !sendProbe()) { return false; }''',
            '''        if(now < next) { return false; }
        (void)sendProbe();'''),
    _mutant('ARP probes go back to back', 'Arp.hpp',
            '''        if(now < next || !sendProbe()) { return false; }''',
            '''        if(!sendProbe()) { return false; }'''),
    _mutant('ARP probes are a fixed time apart', 'Arp.hpp',
            '''        next = now + unit + (left == 0 ? unit : spread);''',
            '''        (void)spread;
        next = now + unit + (left == 0 ? unit : unit / 2);'''),
    _mutant('the wait for an ARP objection is not counted from the last probe', 'Arp.hpp',
            '''        next = now + unit + (left == 0 ? unit : spread);''',
            '''        if(left != 0) { next = now + unit + spread; }'''),
    _mutant('an offered address whose probes are refused is not counted', 'Dhcp.hpp',
            '''        if(probesLeft == probes) { ++drv.host.stats.addressProbesRefused; }
''', ''''''),
    _mutant('an offered address is counted with every refused probe', 'Dhcp.hpp',
            '''        return drv.arp.sendProbes(probesLeft, probeUntil, now);''',
            '''        bool const all = drv.arp.sendProbes(probesLeft, probeUntil, now);
        if(!all && now >= probeUntil) { ++drv.host.stats.addressProbesRefused; }
        return all;'''),
    _mutant('the leased address is taken with probes still to go', 'Dhcp.hpp',
            '''            if(probesLeft == 0 && now >= probeUntil) {''',
            '''            if(now >= probeUntil) {'''),
    _mutant('refused ARP probes are not repeated', 'Dhcp.hpp',
            '''            if((!probed(now) && now >= probeUntil + declineWait)''',
            '''            if((probesLeft != 0 && now >= probeUntil + declineWait)'''),
    _mutant('a lease that ran out unasked is taken', 'Dhcp.hpp',
            '''               || requestedAt + pending_.lease <= now)''',
            '''               || false)'''),
    _mutant('an address the link takes no probe for is waited for to the end of its lease', 'Dhcp.hpp',
            '''            if((!probed(now) && now >= probeUntil + declineWait)''',
            '''            if((!probed(now) && false)'''),
    _mutant('a lease given up unasked is not counted', 'Dhcp.hpp',
            '''            {
                ++drv.host.stats.dhcpLeasesRefused;
                NET_LOG_W("dhcp: {} could not''',
            '''            {
                NET_LOG_W("dhcp: {} could not'''),
    _mutant('a refused solicitation counts as asked', 'Ipv6.hpp',
            '''        if(left != 0 && due && sendDadNs(target)) {''',
            '''        if(left != 0 && due) {
            (void)sendDadNs(target);'''),
    _mutant('solicitations of duplicate address detection go back to back', 'Ipv6.hpp',
            '''        if(left != 0 && due && sendDadNs(target)) {''',
            '''        (void)due;
        if(left != 0 && sendDadNs(target)) {'''),
    _mutant('the wait of duplicate address detection is not counted from the last probe', 'Ipv6.hpp',
            '''            next = after;''',
            '''            if(left != 0) { next = after; }'''),
    _mutant('a link-local address whose solicitation is refused is not counted', 'Slaac.hpp',
            '''        if(Traits::dadTransmits != 0 && linkLocalProbesLeft == Traits::dadTransmits) {''',
            '''        if(false) {'''),
    _mutant('an address of a prefix whose solicitation is refused is not counted', 'Slaac.hpp',
            '''            if(Traits::dadTransmits != 0 && fresh->probesLeft == Traits::dadTransmits) {''',
            '''            if(false) {'''),
    _mutant('an assigned address whose solicitation is refused is not counted', 'Dhcpv6.hpp',
            '''            if(probesLeft == Traits::dadTransmits) { ++drv.host.stats.addressProbesRefused; }
''', ''''''),
    # What announcePresence() says, one by one.
    _mutant('a refused advertisement is not owed', 'NetStack.hpp',
            '''                if(room) { advertisementsOwed_ &= ~mark; }''',
            '''                advertisementsOwed_ &= ~mark;'''),
    _mutant('an advertisement that left stays owed', 'NetStack.hpp',
            '''                if(room) { advertisementsOwed_ &= ~mark; }
''', ''''''),
    _mutant('what is behind a refused advertisement is said before it', 'NetStack.hpp',
            '''            if(room && (advertisementsOwed_ & mark) != 0) {''',
            '''            if((advertisementsOwed_ & mark) != 0) {'''),
    _mutant('what is behind a refused report is said before it', 'NetStack.hpp',
            '''{ return room && (host.reportsOwed''',
            '''{ return (host.reportsOwed'''),
    _mutant('the link back forgets the advertisements owed', 'NetStack.hpp',
            '''    void reannounceMulticast() {
''',
            '''    void reannounceMulticast() {
        advertisementsOwed_ = 0;
'''),
    _mutant('an owed advertisement is offered every pass', 'NetStack.hpp',
            '''(host.placeToAsk(ndp.ndpFrameBytes(32))''',
            '''(true'''),
    # The reports: whose has not left is owed, no other.
    _mutant('a refused report is not owed', 'Host.hpp',
            '''left ? reportsOwed & ~mark : reportsOwed | mark;''',
            '''(reportsOwed & ~mark) | (left ? 0U : 0U);'''),
    _mutant('a report that left stays owed', 'Host.hpp',
            '''left ? reportsOwed & ~mark : reportsOwed | mark;''',
            '''left ? reportsOwed : reportsOwed | mark;'''),
    _mutant('for one refused report every group is owed', 'Host.hpp',
            '''left ? reportsOwed & ~mark : reportsOwed | mark;''',
            '''left ? reportsOwed & ~mark : ~std::uint32_t{0};'''),
    _mutant('the group of all IPv4 hosts is reported', 'Host.hpp',
            '''allHosts{"224.0.0.1"};''',
            '''allHosts{"224.0.0.99"};'''),
    _mutant('the group of all IPv6 nodes is reported', 'Host.hpp',
            '''group != Ipv6Address{"ff02::1"};''',
            '''group != Ipv6Address{"ff02::99"};'''),
    _mutant('a group of the reserved or the node-local scope is reported', 'Host.hpp',
            '''        return (std::to_integer<unsigned>(group.bytes[1]) & 0x0fU) > 1U
            && group''',
            '''        return group'''),
    _mutant('a group of the node-local scope is reported', 'Host.hpp',
            '''& 0x0fU) > 1U''', '''& 0x0fU) > 0U'''),
    _mutant('the flags of a group are taken into its scope', 'Host.hpp',
            '''(std::to_integer<unsigned>(group.bytes[1]) & 0x0fU) > 1U''',
            '''std::to_integer<unsigned>(group.bytes[1]) > 1U'''),
    _mutant('joining the group of all IPv4 hosts is reported', 'NetStack.hpp',
            '''            if(ok && host.hasIp() && group.v4() != allHostsMulticast) {''',
            '''            if(ok && host.hasIp()) {'''),
    _mutant('joining the group of all IPv6 nodes is reported', 'NetStack.hpp',
            '''        if(ok && host.hasV6() && host.isReported(group.v6())) {''',
            '''        if(ok && host.hasV6()) {'''),
    _mutant('a Leave names the group of all IPv4 hosts', 'NetStack.hpp',
            '''            if(left == GroupLeave::left && host.hasIp() && group.v4() != allHostsMulticast) {''',
            '''            if(left == GroupLeave::left && host.hasIp()) {'''),
    _mutant('a Done names the group of all IPv6 nodes', 'NetStack.hpp',
            '''        if(left == GroupLeave::left && host.isReported(group.v6())) {''',
            '''        if(left == GroupLeave::left) {'''),
    _mutant('a refused IGMP report is not owed', 'Ipv4.hpp',
            '''        host().reported(group, left);
''', ''''''),
    _mutant('a refused MLD report is not owed', 'Ipv6.hpp',
            '''        host().reported(group, left);
''', ''''''),
    _mutant('an IGMP report is offered without a place', 'Ipv4.hpp',
            '''host().placeToAsk(igmpFrameBytes)''', '''true'''),
    _mutant('an MLD report is offered without a place', 'Ipv6.hpp',
            '''host().placeToAsk(mldFrameBytes)''', '''true'''),
    _mutant('a group left takes the mark of the one behind it along', 'NetStack.hpp',
            '''        if(host.reportsOwed != 0) { host.reportsOwed = ~std::uint32_t{0}; }
''', ''''''),
    _mutant('the marks of groups that are gone stay', 'NetStack.hpp',
            '''        if(room) { host.reportsOwed = 0; }
''', ''''''),
    _mutant('the link-local address is taken with probes still to go', 'Slaac.hpp',
            '''            if(linkLocalProbed(now) && now >= linkLocalDadUntil) {''',
            '''            (void)linkLocalProbed(now);
            if(now >= linkLocalDadUntil) {'''),
    _mutant('an address from a prefix is taken with probes still to go', 'Slaac.hpp',
            '''                if(!probed(entry, now) || at < entry.dadUntil) { continue; }''',
            '''                (void)probed(entry, now);
                if(at < entry.dadUntil) { continue; }'''),
    _mutant('a tentative address outlives its lifetime', 'Slaac.hpp',
            '''            if(entry.validUntil != Host::infiniteLifetime && at >= entry.validUntil) {''',
            '''            if(!entry.tentative && entry.validUntil != Host::infiniteLifetime'''
            ''' && at >= entry.validUntil) {'''),
    _mutant('an address of DHCPv6 is taken with probes still to go', 'Dhcpv6.hpp',
            '''            } else if(probed(now) && dadUntil.reached(now)) {''',
            '''            } else if((void)probed(now), dadUntil.reached(now) || !dadUntil.set()) {'''),
    _mutant('a refused mDNS probe counts as asked', 'Mdns.hpp',
            '''                    if(stack_.host.asked(left == due)) {''',
            '''                    if(true) {'''),
    _mutant('a refused mDNS probe is repeated on every pass', 'Mdns.hpp',
            '''                    nextProbe_ = now + mdns::refusedRetry;
''', ''''''),
    _mutant('a refused mDNS probe asks for no place', 'Mdns.hpp',
            '''                    if(stack_.host.asked(left == due)) {''',
            '''                    if(left == due) {'''),
    _mutant('a zone that took the mDNS probe is asked again', 'Mdns.hpp',
            '''                    auto const due  = static_cast<std::uint8_t>(to & ~probeTaken_);''',
            '''                    auto const due  = to;'''),
    _mutant('an objection to a probe that left in one zone is not heard', 'Mdns.hpp',
            '''                    if(probedAt_.set()) {''',
            '''                    if(probesSent_ != 0) {'''),
    _mutant('a refused mDNS announcement counts as made', 'Mdns.hpp',
            '''            if(stack_.host.asked(left == to)) {''',
            '''            if(true) {'''),
    _mutant('a refused mDNS announcement is repeated on every pass', 'Mdns.hpp',
            '''            nextAnnounce_ = now + mdns::refusedRetry;
''', ''''''),
    _mutant('a zone that took the mDNS announcement gets it again', 'Mdns.hpp',
            '''zones_ & ~asking_ & ~announceTaken_);''',
            '''zones_ & ~asking_);'''),
    _mutant('a refused mDNS announcement counts as said in its zone', 'Mdns.hpp',
            '''            stamp(now, left);''',
            '''            stamp(now, to);'''),
    # What nobody asks for again.
    _mutant('a refused announcement is not owed', 'Arp.hpp',
            '''        if(!host().asked(frame.send(frameSize))) { return; }
        --announcementsLeft_;''',
            '''        (void)frame.send(frameSize);
        --announcementsLeft_;'''),
    _mutant('an announcement is owed for ever', 'Arp.hpp',
            '''        --announcementsLeft_;
        announceAt_ = now + announceInterval;''',
            '''        announceAt_ = now + announceInterval;'''),
    _mutant('an announcement is owed for an address that went', 'Arp.hpp',
            '''            announcementsLeft_ = 0;
            return;''',
            '''            return;'''),
    _mutant('what ARP owes is not served', 'NetStack.hpp',
            '''        arp.sendOwed(now);
''', ''''''),
    _mutant('what neighbour discovery owes is not served', 'NetStack.hpp',
            '''        ndp.sendOwed();
''', ''''''),
    _mutant('a refused router solicitation is not owed', 'Ipv6.hpp',
            '''    void solicitRouters() { routersOwed_ = host().hasV6() && !sendRs(); }''',
            '''    void solicitRouters() { (void)sendRs(); }'''),
    _mutant('a refused router solicitation uses up an attempt', 'Slaac.hpp',
            '''                if(!ndp().sendRs()) { break; }   // not sent: the next pass''',
            '''                (void)ndp().sendRs();'''),
    # Sent is what the link took.
    _mutant('a refused DHCPv6 Decline counts as sent', 'Dhcpv6.hpp',
            '''                if(sendMsg(now, Dhcpv6MessageType::decline,''',
            '''                if(attempts == 0) { ++drv.host.stats.dhcpv6DeclinesSent; }
                if(sendMsg(now, Dhcpv6MessageType::decline,'''),
    _mutant('every copy of a DHCPv6 Decline is counted', 'Dhcpv6.hpp',
            '''                    if(attempts == 1) { ++drv.host.stats.dhcpv6DeclinesSent; }''',
            '''                    ++drv.host.stats.dhcpv6DeclinesSent;'''),
    _mutant('a refused DHCPv6 message is a transmission', 'Dhcpv6.hpp',
            '''        if(!drv.host.asked(ok(result))) { return false; }''',
            '''        if(!drv.host.asked(ok(result))) { ++attempts; return false; }'''),
    _mutant('a refused reset counts as sent', 'Tcp.hpp',
            '''        if(handedOn(sendRawSegment(local, dst, localPort, remotePort, seq, ack, flags, 0, {}, now)))
        {
            countResetSent();
        }''',
            '''        (void)sendRawSegment(local, dst, localPort, remotePort, seq, ack, flags, 0, {}, now);
        countResetSent();'''),
    _mutant('a refused Port Unreachable counts as sent, IPv4', 'L3.hpp',
            '''            if(handedOn(v4().send(offending.src.v4(),
                                  IpProto::icmp,
                                  std::span<std::byte const>{message},
                                  now)))
            {
                ++v4().host().stats.icmpErrorsSent;
            }''',
            '''            (void)v4().send(offending.src.v4(),
                            IpProto::icmp,
                            std::span<std::byte const>{message},
                            now);
            ++v4().host().stats.icmpErrorsSent;'''),
    _mutant('a refused Port Unreachable counts as sent, IPv6', 'L3.hpp',
            '''        if(handedOn(v6().sendFrom(offending.dst.v6(),
                                  offending.src.v6(),
                                  icmpv6Protocol,
                                  std::span<std::byte const>{msg.data(), total},
                                  now)))
        {
            ++v6().host().stats.icmpv6ErrorsSent;
        }''',
            '''        (void)v6().sendFrom(offending.dst.v6(),
                            offending.src.v6(),
                            icmpv6Protocol,
                            std::span<std::byte const>{msg.data(), total},
                            now);
        ++v6().host().stats.icmpv6ErrorsSent;'''),
    _mutant('a refused Parameter Problem counts as sent', 'Ipv6.hpp',
            '''        if(handedOn(dispatchFrame(us, peer, std::move(frame), frameLength, now))) {
            ++host().stats.icmpv6ErrorsSent;
        }''',
            '''        (void)dispatchFrame(us, peer, std::move(frame), frameLength, now);
        ++host().stats.icmpv6ErrorsSent;'''),
    # What waits for a place is not offered to a full ring or to an empty pool, and leaves with the first one.
    _mutant('what waits is offered to a full ring', 'Host.hpp',
            '''asked(!stagingFull() && packetToAsk(size));''',
            '''asked(packetToAsk(size));'''),
    _mutant('what waits asks an empty pool', 'Host.hpp',
            '''        askedDryPool_ = !found || (askedDryPool_ && pool->availableFor(Traits::ethMtu) == 0);
        return found;''',
            '''        askedDryPool_ = !found || (askedDryPool_ && pool->availableFor(Traits::ethMtu) == 0);
        return true;'''),
    _mutant('a small question waits for a frame slot', 'Host.hpp',
            '''found = pool->availableFor(size) != 0;''',
            '''found = pool->availableFor(std::max<std::size_t>(size, Traits::ethMtu)) != 0;'''),
    _mutant('a question that waits keeps no place', 'Host.hpp',
            '''        return asked(!stagingFull() && packetToAsk(size));''',
            '''        return !stagingFull() && packetToAsk(size);'''),
    _mutant('an empty pool is counted on every pass', 'Host.hpp',
            '''        if(!found && !askedDryPool_) {''',
            '''        if(!found) {'''),
    _mutant('an empty pool is not counted', 'Host.hpp',
            '''        if(!found && !askedDryPool_) { ++stats.packetPoolExhausted; }
''', ''''''),
    _mutant('a pool run dry again is not counted again', 'Host.hpp',
            '''        askedDryPool_ = !found || (askedDryPool_ && pool->availableFor(Traits::ethMtu) == 0);''',
            '''        askedDryPool_ = !found || askedDryPool_;'''),
    _mutant('a small question that leaves has the empty frame slots counted again', 'Host.hpp',
            '''        askedDryPool_ = !found || (askedDryPool_ && pool->availableFor(Traits::ethMtu) == 0);''',
            '''        askedDryPool_ = !found;'''),
    _mutant('an owed ARP announcement is offered every pass', 'Arp.hpp',
            '''        if(!host().placeToAsk(frameSize)) { return; }
        FrameBuilder<Traits> frame{host(), frameSize};
        if(!frame) { return; }''',
            '''        FrameBuilder<Traits> frame{host(), frameSize};
        if(!frame) { return; }'''),
    _mutant('an owed ARP request is offered every pass', 'Arp.hpp',
            '''        if(!host().hasIp() || !host().placeToAsk(frameSize)) { return false; }''',
            '''        if(!host().hasIp()) { return false; }'''),
    _mutant('a due ARP probe is offered every pass', 'Arp.hpp',
            '''        if(!host().placeToAsk(frameSize)) { return false; }
''',
            ''''''),
    _mutant('an owed Neighbor Solicitation is offered every pass', 'Ipv6.hpp',
            ''' || !host().placeToAsk(ndpFrameBytes(32))''',
            ''''''),
    _mutant('an owed Router Solicitation is offered every pass', 'Ipv6.hpp',
            ''' || !host().placeToAsk(ndpFrameBytes(16))''',
            ''''''),
    _mutant('a due solicitation of an address under test is offered every pass', 'Ipv6.hpp',
            '''        if(!host().placeToAsk(ndpFrameBytes(32))) { return false; }
''',
            ''''''),
    _mutant('a due DHCP broadcast is offered every pass', 'Dhcp.hpp',
            '''        if(!drv.host.placeToAsk(Traits::ethMtu)) { return false; }
''',
            ''''''),
    _mutant('a due renewal is offered every pass', 'Dhcp.hpp',
            '''        if(!drv.host.placeToAsk(sizeof(msg))) { return false; }
''',
            ''''''),
    _mutant('a due DHCPv6 message is offered every pass', 'Dhcpv6.hpp',
            '''if(type != Dhcpv6MessageType::release && !drv.host.placeToAsk(written.size()))''',
            '''if(false)'''),
    _mutant('a DHCPv6 Release without a place is not counted', 'Dhcpv6.hpp',
            '''if(type != Dhcpv6MessageType::release && !drv.host''',
            '''if(!drv.host'''),
    _mutant('a due mDNS probe is offered every millisecond', 'Mdns.hpp',
            '''if((probe || kind == Kind::announcement) && ''',
            '''if(kind == Kind::announcement && '''),
    _mutant('a due mDNS announcement is offered every millisecond', 'Mdns.hpp',
            '''if((probe || kind == Kind::announcement) && ''',
            '''if(probe && '''),
]

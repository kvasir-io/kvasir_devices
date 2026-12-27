"""Mutants the test `test_lease_full_ring` has to notice (tools/net_mutate.py)."""


def _mutant(name, file, old, new):
    return {
        'name': name,
        'file': f'src/kvasir/Net/{file}',
        'old': old,
        'new': new,
        'target': 'test_lease_full_ring',
        'command': ['{build}/net/test_lease_full_ring'],
    }


MUTANTS = [
    _mutant('a refused broadcast of the DHCP client asks for no place', 'Dhcp.hpp',
            '''        return drv.host.asked(
          udpSendBroadcast<Clock>(''',
            '''        return (
          udpSendBroadcast<Clock>('''),
    _mutant('a refused unicast renewal asks for no place', 'Dhcp.hpp',
            '''        return drv.host.asked(ok(sock.sendTo(''',
            '''        return (ok(sock.sendTo('''),
    _mutant('a refused renewal is a copy of its exchange', 'Dhcp.hpp',
            '''        if(!left) {
            retry /= 2;   // onNoAnswer() doubles it again
            responseTimeoutAt = now;
            return;
        }''', '''        (void)left;'''),
    _mutant('a refused renewal doubles the interval', 'Dhcp.hpp',
            '''            retry /= 2;   // onNoAnswer() doubles it again
''', ''''''),
    _mutant('a refused DISCOVER waits out its interval', 'Dhcp.hpp',
            '''                asked(now);
                if(!left) { break; }
                NET_LOG_D("dhcp: discover''',
            '''                asked(now);
                (void)left;
                NET_LOG_D("dhcp: discover'''),
    _mutant('a refused INIT-REBOOT waits out its interval', 'Dhcp.hpp',
            '''                asked(now);
                if(!left) { break; }
                NET_LOG_D("dhcp: init-reboot''',
            '''                asked(now);
                (void)left;
                NET_LOG_D("dhcp: init-reboot'''),
    _mutant('a refused DISCOVER is not counted by the silence watch', 'Dhcp.hpp',
            '''                asked(now);
                if(!left) { break; }
                NET_LOG_D("dhcp: discover''',
            '''                if(!left) { break; }
                asked(now);
                NET_LOG_D("dhcp: discover'''),
    _mutant('a refused question for a held lease waits out its interval', 'Dhcp.hpp',
            '''        if(!left) { return; }
        NET_LOG_D("dhcp: attached anew''',
            '''        (void)left;
        NET_LOG_D("dhcp: attached anew'''),
    _mutant('a refused question for a held lease is not counted by the silence watch', 'Dhcp.hpp',
            '''        asked(now);
        if(!left) { return; }
        NET_LOG_D("dhcp: attached anew''',
            '''        if(!left) { return; }
        asked(now);
        NET_LOG_D("dhcp: attached anew'''),
    _mutant('the first REQUEST, refused, is one of the copies', 'Dhcp.hpp',
            '''            ++requestCopiesLeft;
''', ''''''),
    _mutant('the first REQUEST, refused, waits out its interval', 'Dhcp.hpp',
            '''            ++requestCopiesLeft;
            responseTimeoutAt = now;''',
            '''            ++requestCopiesLeft;'''),
    _mutant('a refused copy of the REQUEST is one', 'Dhcp.hpp',
            '''                if(!left) { break; }
                // The first after all''',
            '''                if(!left) { --requestCopiesLeft; break; }
                // The first after all'''),
    _mutant('the lease counts from the refused REQUEST', 'Dhcp.hpp',
            '''                if(--requestCopiesLeft == requestRetransmissions) { requestedAt = now; }''',
            '''                --requestCopiesLeft;'''),
    _mutant('a refused DHCPv6 message asks for no place', 'Dhcpv6.hpp',
            '''        if(!drv.host.asked(ok(result))) { return false; }''',
            '''        if(!ok(result)) { return false; }'''),
    _mutant('a refused DHCPv6 message is a transmission', 'Dhcpv6.hpp',
            '''        if(!drv.host.asked(ok(result))) { return false; }''',
            '''        if(!drv.host.asked(ok(result))) { ++attempts; return false; }'''),
    _mutant('a refused DHCPv6 message waits out its interval', 'Dhcpv6.hpp',
            '''        if(!drv.host.asked(ok(result))) { return false; }''',
            '''        if(!drv.host.asked(ok(result))) { scheduleRetransmit(now); return false; }'''),
    _mutant('Elapsed Time counts from a refused message', 'Dhcpv6.hpp',
            '''        if(attempts == 0) { exchangeBegan = now; }''',
            '''        if(attempts == 0) { exchangeBegan = resendAt; }'''),
    _mutant('a server no route leads to is asked in every pass', 'Dhcp.hpp',
            '''        if(!drv.ipv4.canSendTo(grantingServer)) { return true; }
''', ''''''),
    _mutant('an ACK is not read while the next copy is refused', 'Dhcp.hpp',
            '''                pollAck(now);
                if(state == before && now >= responseTimeoutAt) { onNoAnswer(now); }''',
            '''                if(now < responseTimeoutAt) { pollAck(now); }
                if(state == before && now >= responseTimeoutAt) { onNoAnswer(now); }'''),
    _mutant('the 256th DHCPv6 transmission is the first', 'Dhcpv6.hpp',
            '''        if(attempts != std::numeric_limits<std::uint8_t>::max()) { ++attempts; }''',
            '''        ++attempts;'''),
    _mutant('a refused DHCPv6 message is logged as sent', 'Dhcpv6.hpp',
            '''                            /*rapid*/ false))
                {
                    break;''',
            '''                            /*rapid*/ false)
                   && now == time_point{})
                {
                    break;'''),
    _mutant('a refused DECLINE is not sent again', 'Dhcp.hpp',
            '''                if(!left && now < probeUntil + declineWait) { break; }''', ''),
    _mutant('a refused DECLINE counts as sent', 'Dhcp.hpp',
            '''                if(left) {
                    ++drv.host.stats.dhcpDeclinesSent;''',
            '''                ++drv.host.stats.dhcpDeclinesSent;
                if(left) {'''),
    _mutant('a DECLINE is tried for good', 'Dhcp.hpp',
            '''                if(!left && now < probeUntil + declineWait) { break; }''',
            '''                if(!left) { break; }'''),
    _mutant('the address somebody else has is asked back', 'Dhcp.hpp',
            '''                drv.arp.endProbe();
                previousIp = std::nullopt;''',
            '''                drv.arp.endProbe();'''),
    _mutant('a DECLINE given up leaves no line', 'Dhcp.hpp',
            '''                    NET_LOG_W("dhcp: {} is in use on the link, which took no DECLINE",
                              pending_.ip.octets);
''', ''),
    # Frames staged when their source address goes.
    _mutant('an expired DHCP lease leaves its frames in the ring', 'Dhcp.hpp',
            '''        restart();
        drv.host.dropStagedFromGoneSource();''',
            '''        restart();'''),
    _mutant('an expired DHCPv6 lease leaves its frames in the ring', 'Dhcpv6.hpp',
            '''            drv.host.dropStagedFromGoneSource();
            restart();''',
            '''            restart();'''),
    _mutant('a lease given up takes its frames along', 'Dhcp.hpp',
            '''        if(leaseExpiresAt.set()) { drv.host.ip = unspecified; }''',
            '''        if(leaseExpiresAt.set()) { drv.host.ip = unspecified; }
        drv.host.dropStagedFromGoneSource();'''),
    _mutant('a DHCPv6 address given up takes its frames along', 'Host.hpp',
            '''        if(v6HasDhcp) { ++v6AddressesLost; }
        v6HasDhcp       = false;''',
            '''        if(v6HasDhcp) { ++v6AddressesLost; }
        v6HasDhcp       = false;
        dropStagedFromGoneSource();'''),
    _mutant('an address removed takes its frames along', 'Host.hpp',
            '''        entry = Ipv6AddressEntry{};
        ++v6AddressesLost;''',
            '''        entry = Ipv6AddressEntry{};
        ++v6AddressesLost;
        dropStagedFromGoneSource();'''),
    _mutant('an ARP packet from an address that went leaves', 'Host.hpp',
            '''if((type != EtherType::ipv4 && type != EtherType::arp) ||''',
            '''if(type != EtherType::ipv4 ||'''),
    _mutant('frames dropped with their address are not counted', 'Host.hpp',
            '''stats.stagedSourceGone += static_cast<std::uint32_t>(''',
            '''(void)static_cast<std::uint32_t>('''),
    _mutant('a front that has begun is dropped', 'TxStagingRing.hpp',
            '''std::size_t i = begun_ ? 1 : 0;''',
            '''std::size_t i = 0;'''),
    _mutant('a front that has not begun stays', 'TxStagingRing.hpp',
            '''std::size_t i = begun_ ? 1 : 0;''',
            '''std::size_t i = 1;'''),
    _mutant('the frame behind a begun one counts as begun', 'TxStagingRing.hpp',
            '''        slots_[head_].reset();
        begun_ = false;''',
            '''        slots_[head_].reset();'''),
    _mutant('the front may be a place without a frame', 'TxStagingRing.hpp',
            '''        if(emptied_ != 0) { passEmptied(); }''',
            ''''''),
    _mutant('a dropped front stays the front', 'TxStagingRing.hpp',
            '''        emptied_ += dropped;
        passEmptied();''',
            '''        emptied_ += dropped;'''),
    _mutant('a place without a frame counts as one lost with the link', 'TxStagingRing.hpp',
            '''            held += slot ? 1U : 0U;''',
            '''            held += 1U;'''),
]

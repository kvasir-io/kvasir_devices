"""Mutants the test `test_udp_port` has to notice (tools/net_mutate.py)."""

MUTANTS = [
    {
        'name': 'a reply leaves from wherever source selection says (the old code)',
        'file': 'src/kvasir/Net/Udp.hpp',
        'old': '''        IpAddr const      local = request.to;''',
        'new': '''        IpAddr const      local = IpAddr{};''',
        'target': 'test_udp_port',
        'command': ['{build}/net/test_udp_port'],
    },
    {
        'name': 'a reply goes to the address the request was sent to',
        'file': 'src/kvasir/Net/Udp.hpp',
        'old': '''        UdpEndpoint const to    = request.from;''',
        'new': '''        UdpEndpoint const to{request.to, request.from.port};''',
        'target': 'test_udp_port',
        'command': ['{build}/net/test_udp_port'],
    },
    {
        'name': "a request to a group is answered from the group's address",
        'file': 'src/kvasir/Net/Host.hpp',
        'old': '''if(remote.isV4() || !local.isV6() || local.v6().isUnspecified() || local.v6().isMulticast())''',
        'new': '''if(remote.isV4() || !local.isV6() || local.v6().isUnspecified())''',
        'target': 'test_udp_port',
        'command': ['{build}/net/test_udp_port'],
    },
    {
        'name': 'the checksum is summed with the selected source, the header carries the other',
        'file': 'src/kvasir/Net/Udp.hpp',
        'old': '''= l4ChecksumIp(source, to.ip, std::to_underlying(IpProto::udp), pkt.data());''',
        'new': '''= l4ChecksumIp(host->sourceFor(to.ip), to.ip, std::to_underlying(IpProto::udp), pkt.data());''',
        'target': 'test_udp_port',
        'command': ['{build}/net/test_udp_port'],
    },
    {
        'name': 'a datagram nobody asked for leaves from our assigned address whoever it is for',
        'file': 'src/kvasir/Net/Udp.hpp',
        'old': '''        return sendFrom(IpAddr{}, to, std::move(pkt), now);''',
        'new': '''        return sendFrom(IpAddr{host != nullptr ? host->v6Dhcp : Ipv6Address{}}, to, std::move(pkt), now);''',
        'target': 'test_udp_port',
        'command': ['{build}/net/test_udp_port'],
    },
    {
        'name': 'packetPoolExhausted is not counted (FrameBuilder.hpp:57)',
        'file': 'src/kvasir/Net/FrameBuilder.hpp',
        'old': '''        if(host.pool != nullptr && !packet_) { ++host.stats.packetPoolExhausted; }''',
        'new': '''        if(host.pool != nullptr && !packet_) {  }''',
        'target': 'test_udp_port',
        'command': ['{build}/net/test_udp_port'],
    },
    {
        'name': 'packetPoolExhausted is not counted (Udp.hpp:296)',
        'file': 'src/kvasir/Net/Udp.hpp',
        'old': '''                     std::span<std::byte const> data,
                     time_point                 now) {
        if(l3 == nullptr || host == nullptr) { return SendResult::notOpen; }
        auto pkt = allocate(data.size());
        if(!pkt) {
            ++host->stats.packetPoolExhausted;''',
        'new': '''                     std::span<std::byte const> data,
                     time_point                 now) {
        if(l3 == nullptr || host == nullptr) { return SendResult::notOpen; }
        auto pkt = allocate(data.size());
        if(!pkt) {
            ''',
        'target': 'test_udp_port',
        'command': ['{build}/net/test_udp_port'],
    },
    {
        'name': 'udpSendRefused is not counted (Udp.hpp:313)',
        'file': 'src/kvasir/Net/Udp.hpp',
        'old': '''        if(!pkt.prepend(UdpHeader::size)) {
            ++host->stats.udpSendRefused;''',
        'new': '''        if(!pkt.prepend(UdpHeader::size)) {
            ''',
        'target': 'test_udp_port',
        'command': ['{build}/net/test_udp_port'],
    },
    {
        'name': 'udpSendRefused is not counted (Udp.hpp:328)',
        'file': 'src/kvasir/Net/Udp.hpp',
        'old': '''            // what a send returns: this is where a datagram that did not leave is seen at all.
            ++host->stats.udpSendRefused;''',
        'new': '''            // what a send returns: this is where a datagram that did not leave is seen at all.
            ''',
        'target': 'test_udp_port',
        'command': ['{build}/net/test_udp_port'],
    },
    {
        'name': 'packetPoolExhausted is not counted (Udp.hpp:342)',
        'file': 'src/kvasir/Net/Udp.hpp',
        'old': '''                      time_point                 now) {
        if(l3 == nullptr || host == nullptr) { return SendResult::notOpen; }
        auto pkt = allocate(data.size());
        if(!pkt) {
            ++host->stats.packetPoolExhausted;''',
        'new': '''                      time_point                 now) {
        if(l3 == nullptr || host == nullptr) { return SendResult::notOpen; }
        auto pkt = allocate(data.size());
        if(!pkt) {
            ''',
        'target': 'test_udp_port',
        'command': ['{build}/net/test_udp_port'],
    },
    {
        'name': 'udpRxTruncated is not counted (Udp.hpp:355)',
        'file': 'src/kvasir/Net/Udp.hpp',
        'old': '''        if(n < queued.pkt.size() && host != nullptr) { ++host->stats.udpRxTruncated; }''',
        'new': '''        if(n < queued.pkt.size() && host != nullptr) {  }''',
        'target': 'test_udp_port',
        'command': ['{build}/net/test_udp_port'],
    },
    {
        'name': 'packetPoolExhausted is not counted (Udp.hpp:401)',
        'file': 'src/kvasir/Net/Udp.hpp',
        'old': '''                ++host->stats.packetPoolExhausted;''',
        'new': '''                ''',
        'target': 'test_udp_port',
        'command': ['{build}/net/test_udp_port'],
    },
    # RFC 1122 section 3.2.1.3: a datagram leaves from one of our addresses or not at all.
    {
        'name': 'a datagram leaves from 0.0.0.0 while the host has no address',
        'file': 'src/kvasir/Net/Ipv4.hpp',
        'old': '''        if(!host().hasIp()) [[unlikely]] { return unaddressed(); }''',
        'new': '''        if(!host().hasIp() && false) [[unlikely]] { return unaddressed(); }''',
        'target': 'test_udp_port',
        'command': ['{build}/net/test_udp_port'],
    },
    {
        'name': 'a datagram to a group or to everyone leaves from 0.0.0.0',
        'file': 'src/kvasir/Net/Ipv4.hpp',
        'old': '''        if(!host().hasIp()) [[unlikely]] { return unaddressed(); }
        if(isMulticast(dst)) { return Route::derivedMulticast; }
        if(isBroadcast(dst)) { return Route::broadcast; }''',
        'new': '''        if(isMulticast(dst)) { return Route::derivedMulticast; }
        if(isBroadcast(dst)) { return Route::broadcast; }
        if(!host().hasIp()) [[unlikely]] { return unaddressed(); }''',
        'target': 'test_udp_port',
        'command': ['{build}/net/test_udp_port'],
    },
    {
        'name': 'a datagram with no IPv4 address to leave from is not counted',
        'file': 'src/kvasir/Net/Ipv4.hpp',
        'old': '''        ++host().stats.ipNoSource;
        return Route::none;''',
        'new': '''        return Route::none;''',
        'target': 'test_udp_port',
        'command': ['{build}/net/test_udp_port'],
    },
    {
        'name': 'a datagram leaves from ::',
        'file': 'src/kvasir/Net/Ipv6.hpp',
        'old': '''        if(src.isUnspecified()) [[unlikely]] { return unaddressed(); }''',
        'new': '''        if(src.isUnspecified() && false) [[unlikely]] { return unaddressed(); }''',
        'target': 'test_udp_port',
        'command': ['{build}/net/test_udp_port'],
    },
    {
        'name': 'a datagram with no IPv6 address to leave from is not counted',
        'file': 'src/kvasir/Net/Ipv6.hpp',
        'old': '''        ++host().stats.ipNoSource;
        return Dispatch::refused;''',
        'new': '''        return Dispatch::refused;''',
        'target': 'test_udp_port',
        'command': ['{build}/net/test_udp_port'],
    },
    # Each way out of the IPv6 layer hands dispatchFrame the source it wrote: a mutant that hands it something else
    # lets a frame from :: past the source check.
    {
        'name': 'the zero-copy IPv6 send asks the source check about the destination',
        'file': 'src/kvasir/Net/Ipv6.hpp',
        'old': '''        return dispatchFrame(src, dst, std::move(pkt), now);''',
        'new': '''        return dispatchFrame(dst, dst, std::move(pkt), now);''',
        'target': 'test_udp_port',
        'command': ['{build}/net/test_udp_port'],
    },
    {
        'name': 'the copying IPv6 send asks the source check about the destination',
        'file': 'src/kvasir/Net/Ipv6.hpp',
        'old': '''            return dispatchFrame(src, dst, std::move(frame), len, now);''',
        'new': '''            return dispatchFrame(dst, dst, std::move(frame), len, now);''',
        'target': 'test_udp_port',
        'command': ['{build}/net/test_udp_port'],
    },
    {
        'name': 'an IPv6 fragment asks the source check about the destination',
        'file': 'src/kvasir/Net/Ipv6.hpp',
        'old': '''            outcome        = worse(dispatchFrame(src, dst, std::move(frame), len, now), outcome);''',
        'new': '''            outcome        = worse(dispatchFrame(dst, dst, std::move(frame), len, now), outcome);''',
        'target': 'test_udp_port',
        'command': ['{build}/net/test_udp_port'],
    },
    # Not 'a Parameter Problem asks the source check about the peer': `us`, the address the invoking packet was sent
    # to, is never :: since nothing is for :: (Ipv6Layer::isForUs), and a peer of :: gets no Parameter Problem - the
    # mutant is equivalent.
    {
        'name': 'a built IPv6 frame goes on with its destination as the source',
        'file': 'src/kvasir/Net/Ipv6.hpp',
        'old': '''        return dispatchFrame(src, dst, builder.take(len), now);''',
        'new': '''        (void)src;
        return dispatchFrame(dst, dst, builder.take(len), now);''',
        'target': 'test_udp_port',
        'command': ['{build}/net/test_udp_port'],
    },
]

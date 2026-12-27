"""Mutants the test `test_icmpv6` has to notice (tools/net_mutate.py)."""

# The Ethernet source of the frame `msg` came in, 40 octets of IPv6 header and 8 of the Ethernet header before it: the
# layer is not handed it any more.
_ETHERNET_SOURCE = 'MacAddress{std::span<std::byte const, 6>{msg.data() - 48, 6}}'

MUTANTS = [
    {
        'name': 'icmpPathMtuIgnored is not counted (Icmpv6.hpp:233)',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''            ++ipv6.host().stats.icmpPathMtuIgnored;''',
        'new': '''            ''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'icmpv6EchoRateLimited is not counted (Icmpv6.hpp:301)',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''                ++ipv6.host().stats.icmpv6EchoRateLimited;''',
        'new': '''                ''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'an IPv6 echo reply handed to the link is not counted',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''                ++ipv6.host().stats.icmpv6EchoReplies;''',
        'new': '''                ''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'an IPv6 echo reply the link did not take is not counted',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        # The guard ahead of the budget counts the same counter (test_ip_refusals): the link's refusal is the `else`.
        'old': '''            } else {
                ++ipv6.host().stats.icmpv6EchoRepliesUnsent;''',
        'new': '''            } else {
                ''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    # RFC 8200 section 4.5 / RFC 7739 section 3: the fragment Identification is keyed permutations of a counter, one
    # per half (Ipv6.hpp fragmentIdentification, Isn.hpp keyedPermutation16); what each half must be is
    # test_fragment_reassembly's (its spec). Not here: fewer Feistel rounds. Two or more already hide the count from
    # every check a test can make without statistics over many values; test_fragment_reassembly makes those.
    {
        'name': 'the fragment identification is the bare counter (Ipv6.hpp fragmentIdentification)',
        'file': 'src/kvasir/Net/Ipv6.hpp',
        'old': '''        return (std::uint32_t{high} << 16) | low;''',
        'new': '''        return ((std::uint32_t{high} << 16) | low) * 0U + count;''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'the fragment identification is permuted without the secret (Ipv6.hpp fragmentIdentification)',
        'file': 'src/kvasir/Net/Ipv6.hpp',
        'old': '''        std::uint16_t const low   = keyedPermutation16(host().secret, fragmentLowTweak, place);
        std::uint16_t const high  = keyedPermutation16(host().secret,''',
        'new': '''        std::uint16_t const low   = keyedPermutation16(SecretKey{}, fragmentLowTweak, place);
        std::uint16_t const high  = keyedPermutation16(SecretKey{},''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'the Feistel round ignores the half it mixes: a fixed mask (Isn.hpp keyedPermutation16)',
        'file': 'src/kvasir/Net/Isn.hpp',
        'old': '''        message[7]       = static_cast<std::byte>(right);''',
        'new': '''        message[7]       = std::byte{0};''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    # A group link-layer address is no neighbour's (testAGroupLinkLayerAddressIsNoNeighbours).
    {
        'name': 'a group hardware address is learned from a solicitation',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '        if(isGroupMac(hardwareAddress)) {\n            ++host_.get().stats.neighborGroupMacRefused;\n            return;\n        }\n',
        'new': '',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'a solicitation naming a group hardware address is answered',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '                if(!isGroupMac(*smac)) { ndp.sendNa(target, srcaddr, *smac, true); }',
        'new': '                ndp.sendNa(target, srcaddr, *smac, true);',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    # A TCP quote teaches the IP layer only if TCP takes it (RFC 5927 section 4.1; Linux v6.12 tcp_v4_err /
    # tcp_v6_err): testATcpQuoteTheConnectionRefusesTeachesTheIpLayerNothing and its v6 twin.
    {
        'name': 'the IP layer learns from a TCP quote whatever TCP made of it',
        'file': 'src/kvasir/Net/Icmp.hpp',
        'old': ('    if(tcp.onPathMtu(IpAddr{quoted.dst}, sport, dport, mtu, tcpHeaderOverhead, qseq)'
                ' && mtu != 0) {'),
        'new': '''    (void)tcp.onPathMtu(IpAddr{quoted.dst}, sport, dport, mtu, tcpHeaderOverhead, qseq);
    if(mtu != 0) {''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'the IP layer never learns from a TCP quote',
        'file': 'src/kvasir/Net/Icmp.hpp',
        'old': '''qseq) && mtu != 0) {''',
        'new': '''qseq) && mtu != 0 && false) {''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'a quote of no connection counts as taken',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(connection == nullptr) {
            ++host().stats.tcpPathMtuIgnored;
            return false;
        }''',
        'new': '''        if(connection == nullptr) {
            ++host().stats.tcpPathMtuIgnored;
            return true;
        }''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'a quote of no connection is not counted',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(connection == nullptr) {
            ++host().stats.tcpPathMtuIgnored;''',
        'new': '''        if(connection == nullptr) {
            ''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'a quote outside what is in flight counts as taken',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(!seqGeq(quotedSeq, connection->sndUna) || !seqLt(quotedSeq, connection->sndNxt)) {
            ++host().stats.tcpPathMtuIgnored;
            return false;''',
        'new': '''        if(!seqGeq(quotedSeq, connection->sndUna) || !seqLt(quotedSeq, connection->sndNxt)) {
            ++host().stats.tcpPathMtuIgnored;
            return true;''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'a quote past SND.NXT is taken',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(!seqGeq(quotedSeq, connection->sndUna) || !seqLt(quotedSeq, connection->sndNxt)) {''',
        'new': '''        if(!seqGeq(quotedSeq, connection->sndUna)) {''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'a quote of a segment acknowledged already is taken',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(!seqGeq(quotedSeq, connection->sndUna) || !seqLt(quotedSeq, connection->sndNxt)) {''',
        'new': '''        if(!seqLt(quotedSeq, connection->sndNxt)) {''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    # RFC 4861 sections 7.1.2 and 7.2.5 for a Neighbor Advertisement (testASolicitedAdvertisementToAGroupIsDiscarded,
    # testAnAdvertisementWithoutTheOptionDoesNotResolve, testAnAnswerWithoutTheOptionKeepsTheCachedAddress,
    # testAProbeAnsweredWithoutTheOptionConfirmsTheEntry).
    {
        'name': 'a solicited advertisement to a group is taken',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''            if(solicitedFlag && pkt.dst.v6().isMulticast()) {''',
        'new': '''            if(false && solicitedFlag && pkt.dst.v6().isMulticast()) {''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'every solicited advertisement is discarded, to a group or not',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''            if(solicitedFlag && pkt.dst.v6().isMulticast()) {''',
        'new': '''            if(solicitedFlag) {''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'every advertisement to a group is discarded, Solicited or not',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''            if(solicitedFlag && pkt.dst.v6().isMulticast()) {''',
        'new': '''            if(solicitedFlag || pkt.dst.v6().isMulticast()) {''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'the Solicited flag read from the Override bit',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''            bool const solicitedFlag = (msg[4] & std::byte{0x40}) != std::byte{0};''',
        'new': '''            bool const solicitedFlag = (msg[4] & std::byte{0x20}) != std::byte{0};''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'nd_na_solicited_to_group is not counted',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''                ++ipv6.host().stats.ndNaSolicitedToGroup;''',
        'new': '''                ''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'an advertisement without the option resolves to the Ethernet source',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''            std::optional<MacAddress> const mac = option ? option : ndp.lookup(target);''',
        'new': '''            std::optional<MacAddress> const mac
              = option ? option : std::optional<MacAddress>{''' + _ETHERNET_SOURCE + '''};''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'an advertisement without the option moves a cached entry to the Ethernet source',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''            std::optional<MacAddress> const mac = option ? option : ndp.lookup(target);''',
        'new': '''            std::optional<MacAddress> const mac
              = option ? option
                       : (ndp.lookup(target) ? std::optional<MacAddress>{''' + _ETHERNET_SOURCE + '''}
                                             : std::nullopt);''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'an advertisement without the option is discarded for a cached entry too',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''            std::optional<MacAddress> const mac = option ? option : ndp.lookup(target);''',
        'new': '''            std::optional<MacAddress> const mac = option;''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'an advertisement without the option is ignored for a cached entry, uncounted (no confirmation)',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''            std::optional<MacAddress> const mac = option ? option : ndp.lookup(target);''',
        'new': '''            if(!option && ndp.lookup(target)) { return; }
            std::optional<MacAddress> const mac = option ? option : ndp.lookup(target);''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'nd_na_no_target_address is not counted',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''                ++ipv6.host().stats.ndNaNoTargetAddress;''',
        'new': '''                ''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    # RFC 4861 sections 6.1.1, 6.1.2, 7.1.1, 7.1.2, 8.1 (Code 0, no multicast target) and 7.2.3 (learn from the
    # option only): testANeighbourDiscoveryMessageWithACodeIsDiscarded, testAMulticastTargetIsDiscarded,
    # testASolicitationWithoutTheOptionTeachesNothing.
    {
        'name': 'a neighbour discovery message with a code is taken',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '    if(isNdp && msg[1] != std::byte{0}) {',
        'new': '    if(false && isNdp && msg[1] != std::byte{0}) {',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'only a solicitation with a code is discarded',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '    if(isNdp && msg[1] != std::byte{0}) {',
        'new': '    if(type == icmp6::neighborSolicit && msg[1] != std::byte{0}) {',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'code 1 is taken as 0',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '    if(isNdp && msg[1] != std::byte{0}) {',
        'new': '    if(isNdp && msg[1] > std::byte{1}) {',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'nd_code_ignored is not counted',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '        ++ipv6.host().stats.ndCodeIgnored;',
        'new': '        ',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'a solicitation for a multicast target is taken',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': 'ndisc_recv_ns.\n            if(target.isMulticast()) {',
        'new': 'ndisc_recv_ns.\n            if(false && target.isMulticast()) {',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'an advertisement for a multicast target is taken',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': 'ndisc_recv_na.\n            if(target.isMulticast()) {',
        'new': 'ndisc_recv_na.\n            if(false && target.isMulticast()) {',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'nd_target_multicast is not counted for a solicitation',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': ('ndisc_recv_ns.\n            if(target.isMulticast()) {\n'
                '                ++ipv6.host().stats.ndTargetMulticast;'),
        'new': 'ndisc_recv_ns.\n            if(target.isMulticast()) {\n                ',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'nd_target_multicast is not counted for an advertisement',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': ('ndisc_recv_na.\n            if(target.isMulticast()) {\n'
                '                ++ipv6.host().stats.ndTargetMulticast;'),
        'new': 'ndisc_recv_na.\n            if(target.isMulticast()) {\n                ',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'a solicitation without the option is learned from the Ethernet source',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '                    ++ipv6.host().stats.ndNsNoSourceAddress;',
        'new': ('                    ++ipv6.host().stats.ndNsNoSourceAddress;\n'
                '                    ndp.onNeighbor(srcaddr, ' + _ETHERNET_SOURCE + ', now);'),
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'nd_ns_no_source_address is not counted',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '                    ++ipv6.host().stats.ndNsNoSourceAddress;',
        'new': '                    ',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'a solicitation without the option is never answered',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '            } else if(!pkt.dst.v6().isMulticast() || ndp.lookup(srcaddr)) {',
        'new': '            } else if((!pkt.dst.v6().isMulticast() || ndp.lookup(srcaddr)) && false) {',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'a multicast solicitation without the option from an unknown neighbour is answered',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '            } else if(!pkt.dst.v6().isMulticast() || ndp.lookup(srcaddr)) {',
        'new': '            } else if(!srcaddr.isUnspecified()) {',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'a multicast solicitation without the option is not answered to a cached neighbour',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '            } else if(!pkt.dst.v6().isMulticast() || ndp.lookup(srcaddr)) {',
        'new': '            } else if(!pkt.dst.v6().isMulticast()) {',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'a unicast solicitation without the option is answered only to a cached neighbour',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '            } else if(!pkt.dst.v6().isMulticast() || ndp.lookup(srcaddr)) {',
        'new': '            } else if(ndp.lookup(srcaddr)) {',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'the answer through the cache is not Solicited',
        'file': 'src/kvasir/Net/Ipv6.hpp',
        'old': '            writeNa(f, advertised, MacAddress{}, true);',
        'new': '            writeNa(f, advertised, MacAddress{}, false);',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'the answer through the cache resolves our own address',
        'file': 'src/kvasir/Net/Ipv6.hpp',
        'old': 'if(handedOn(this->sendResolved(destination, f.take(ndpFrameBytes(32)), now))) {',
        'new': 'if(handedOn(this->sendResolved(advertised, f.take(ndpFrameBytes(32)), now))) {',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    # RFC 4861 sections 4.6, 6.2.6, 6.3.4, 7.1.1, 7.2.3: what a message must be, and what it may teach
    {
        'name': 'a solicitation for another host is learned from before it is discarded',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''            if(!ours) {
                ++ipv6.host().stats.ndNsOtherHost;
                return;
            }''',
        'new': '''            if(!ours) {
                if(smac && !srcaddr.isUnspecified()) { ndp.onNeighbor(srcaddr, *smac, now); }
                ++ipv6.host().stats.ndNsOtherHost;
                return;
            }''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'nd_ns_other_host is not counted',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''                ++ipv6.host().stats.ndNsOtherHost;''',
        'new': '''                ''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'nd_router_no_source_address is not counted for a router solicitation',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''                } else {
                    ++ipv6.host().stats.ndRouterNoSourceAddress;
                }''',
        'new': '''                } else {
                }''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'nd_router_no_source_address is not counted for a router advertisement',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''            if(!rmac) {
                ++ipv6.host().stats.ndRouterNoSourceAddress;''',
        'new': '''            if(!rmac) {
''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'a router advertisement without the option is learned from the station that sent it (the old fallback)',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''            if(!rmac) {
                ++ipv6.host().stats.ndRouterNoSourceAddress;
                return;
            }
            bool const ourRouter = host.v6Router == pkt.src.v6();
            ndp.onNeighbor(pkt.src.v6(), *rmac, now, /*mayCreate=*/ourRouter);''',
        'new': '''            if(!rmac) { ++ipv6.host().stats.ndRouterNoSourceAddress; }
            bool const ourRouter = host.v6Router == pkt.src.v6();
            ndp.onNeighbor(pkt.src.v6(), rmac.value_or(MacAddress{"02:00:00:00:00:66"}), now, ourRouter);''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'a router solicitation without the option is learned from the station that sent it (the old fallback)',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''                if(smac) {
                    // The solicitor's address is worth a cache slot only if we''',
        'new': '''                ndp.onNeighbor(
                  pkt.src.v6(), smac.value_or(MacAddress{"02:00:00:00:00:66"}), now, advertiser.running);
                if(smac) {
                    // The solicitor's address is worth a cache slot only if we''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'a duplicate address probe to any destination is taken',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''            if(srcaddr.isUnspecified() && !pkt.dst.v6().isSolicitedNodeMulticast()) {''',
        'new': '''            if(false && srcaddr.isUnspecified() && !pkt.dst.v6().isSolicitedNodeMulticast()) {''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'a duplicate address probe to any group is taken',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''            if(srcaddr.isUnspecified() && !pkt.dst.v6().isSolicitedNodeMulticast()) {''',
        'new': '''            if(srcaddr.isUnspecified() && !pkt.dst.v6().isMulticast()) {''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'nd_dad_not_solicited_node is not counted',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''                ++ipv6.host().stats.ndDadNotSolicitedNode;''',
        'new': '''                ''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'a solicited-node group is any group',
        'file': 'src/kvasir/Net/IpAddr.hpp',
        'old': '''std::span{bytes}.first<13>(), std::span{group.bytes}.first<13>()''',
        'new': '''std::span{bytes}.first<1>(), std::span{group.bytes}.first<1>()''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'a solicited-node group is told by its first twelve octets',
        'file': 'src/kvasir/Net/IpAddr.hpp',
        'old': '''std::span{bytes}.first<13>(), std::span{group.bytes}.first<13>()''',
        'new': '''std::span{bytes}.first<12>(), std::span{group.bytes}.first<12>()''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'a solicited-node group is told without its scope',
        'file': 'src/kvasir/Net/IpAddr.hpp',
        'old': '''std::span{bytes}.first<13>(), std::span{group.bytes}.first<13>()''',
        'new': '''std::span{bytes}.subspan<2, 11>(), std::span{group.bytes}.subspan<2, 11>()''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'a duplicate address probe with a link-layer address is taken',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''            if(srcaddr.isUnspecified() && smac) {''',
        'new': '''            if(false && srcaddr.isUnspecified() && smac) {''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'nd_dad_with_source_address is not counted',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''                ++ipv6.host().stats.ndDadWithSourceAddress;''',
        'new': '''                ''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'a zero-length option is taken',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''        if(length == 0) { return NdpOptionsFault::zeroLength; }''',
        'new': '''        if(length == 0) { return NdpOptionsFault::none; }''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'the option checks are skipped',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''    if(isNdp) {
        auto const fault = ndpOptionsFault(''',
        'new': '''    if(false && isNdp) {
        auto const fault = ndpOptionsFault(''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'nd_option_zero_length is not counted',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''        ++ipv6.host().stats.ndOptionZeroLength;''',
        'new': '''        ''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'an option running past the end is taken (the walk stops there, as before)',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''        if(length > rest.size()) { return NdpOptionsFault::pastTheEnd; }''',
        'new': '''        if(length > rest.size()) { return NdpOptionsFault::none; }''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'an option running past the end is taken for a zero-length one',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''        if(length > rest.size()) { return NdpOptionsFault::pastTheEnd; }''',
        'new': '''        if(length > rest.size()) { return NdpOptionsFault::zeroLength; }''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'a lone octet behind the last option is taken',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''headerSize) {
            return NdpOptionsFault::pastTheEnd;''',
        'new': '''headerSize) {
            return NdpOptionsFault::none;''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'a router advertisement with an option past the end is taken',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''        if(fault == NdpOptionsFault::pastTheEnd) {''',
        'new': '''        if(fault == NdpOptionsFault::pastTheEnd && type != icmp6::routerAdvert) {''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'a router solicitation with an option past the end is taken',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''        if(fault == NdpOptionsFault::pastTheEnd) {''',
        'new': '''        if(fault == NdpOptionsFault::pastTheEnd && type != icmp6::routerSolicit) {''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'a neighbour advertisement with an option past the end is taken',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''        if(fault == NdpOptionsFault::pastTheEnd) {''',
        'new': '''        if(fault == NdpOptionsFault::pastTheEnd && type != icmp6::neighborAdvert) {''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'a redirect with an option past the end is taken',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''        if(fault == NdpOptionsFault::pastTheEnd) {''',
        'new': '''        if(fault == NdpOptionsFault::pastTheEnd && type != icmp6::redirect) {''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'an option past the end is not counted as malformed',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''        if(fault == NdpOptionsFault::pastTheEnd) {
            ++ipv6.host().stats.ndMalformed;''',
        'new': '''        if(fault == NdpOptionsFault::pastTheEnd) {''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'an option past the end is counted but the message taken',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''            ++ipv6.host().stats.ndMalformed;
            return;
        }
    }''',
        'new': '''            ++ipv6.host().stats.ndMalformed;
        }
    }''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'the walk stops after the first option',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''        rest = rest.subspan(length);
    }
    return NdpOptionsFault::none;''',
        'new': '''        rest = {};
    }
    return NdpOptionsFault::none;''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': "a solicitation's options are looked for behind the first one",
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''    case icmp6::neighborAdvert:  return 24;''',
        'new': '''    case icmp6::neighborAdvert:  return 32;''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': "an advertisement's options are looked for behind the first one",
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''    case icmp6::routerAdvert:    return 16;''',
        'new': '''    case icmp6::routerAdvert:    return 24;''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': "a redirect's options are not looked at",
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''    case icmp6::redirect:        return 40;''',
        'new': '''    case icmp6::redirect:        return 4000;''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': "a router solicitation's options are not looked at",
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''    case icmp6::routerSolicit:   return 8;''',
        'new': '''    case icmp6::routerSolicit:   return 8000;''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
    {
        'name': 'the walk stops when fewer than eight octets are left',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''    while(!rest.empty()) {
        if(rest.size() < NdpOptionRange''',
        'new': '''    while(rest.size() >= NdpOptionRange::Iterator::unit) {
        if(rest.size() < NdpOptionRange''',
        'target': 'test_icmpv6',
        'command': ['{build}/net/test_icmpv6'],
    },
]

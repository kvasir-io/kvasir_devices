"""Mutants the test `test_slaac_ra` has to notice (tools/net_mutate.py)."""


def _mutant(name, file, old, new):
    return {
        'name': name,
        'file': file,
        'old': old,
        'new': new,
        'target': 'test_slaac_ra',
        'command': ['{build}/net/test_slaac_ra'],
    }


_SLAAC = 'src/kvasir/Net/Slaac.hpp'
_ICMPV6 = 'src/kvasir/Net/Icmpv6.hpp'

MUTANTS = [
    _mutant('our own probe come back is a conflict', _ICMPV6,
            '''                if(isDadProbeWith(std::span''',
            '''                if(false && isDadProbeWith(std::span'''),
    _mutant('our own probe come back is not counted', _ICMPV6,
            '''                    ++ipv6.host().stats.ndDadOwnProbe;''',
            ''''''),
    _mutant('any nonce is ours', _ICMPV6,
            '''option.type == icmp6::optNonce && std::ranges::equal(option.value, nonce)''',
            '''option.type == icmp6::optNonce && option.value.size() == nonce.size()'''),
    _mutant('every node has the same nonce for an address', 'src/kvasir/Net/Ipv6.hpp',
            '''sipHash24(host().secret, target.bytes)''',
            '''sipHash24(SecretKey{}, target.bytes)'''),
    _mutant('a global address that failed is remembered for good', _SLAAC,
            '''        } else if(now >= forgetFailedAt_) {''',
            '''        } else if(false && now >= forgetFailedAt_) {'''),
    _mutant('a global address that failed is forgotten at once', _SLAAC,
            '''            forgetFailedAt_ = now + Traits::dadRetry;''',
            '''            forgetFailedAt_ = now;'''),
    _mutant('a global address that failed is remembered on the next link', _SLAAC,
            '''        host().forgetDadFailed();
        forgetFailedAt_ = time_point{};''',
            '''        forgetFailedAt_ = time_point{};'''),
    _mutant('a duplicate link-local address is used', _SLAAC,
            '''                    stayOff(now);
                    break;''',
            '''                    host().v6DadConflict = true;'''),
    _mutant('a duplicate link-local address entered before its test is kept', _SLAAC,
            '''        host().v6LinkLocal          = Ipv6Address{};
        host().v6LinkLocalTentative = Ipv6Address{};
        tentative                   = Ipv6Address{};''',
            '''        host().v6LinkLocalTentative = Ipv6Address{};
        tentative                   = Ipv6Address{};'''),
    _mutant('a duplicate link-local address is tested again at a fixed time', _SLAAC,
            '''draw % (static_cast<std::uint64_t>(retry.count()) + 1U)''',
            '''draw % 1U'''),
    _mutant('a duplicate link-local address is tested again at once', _SLAAC,
            '''        nextAt = now + retry
''',
            '''        nextAt = now
'''),
    _mutant('the test of the link-local address begins with the link', _SLAAC,
            '''                if(now < nextAt) { break; }''',
            ''''''),
    _mutant('the test of the link-local address begins a fixed time after the link', _SLAAC,
            '''firstQuestion(keyedDraw(host().secret, now, 0x4862'0542ULL))''',
            '''firstQuestion(300)'''),
    _mutant('a link that came back tests its link-local address at once', _SLAAC,
            '''        nextAt                      = time_point{};''',
            '''        nextAt                      = time_point{} + std::chrono::milliseconds{1};'''),
    _mutant('RDNSS: the lifetime is read two octets early', _ICMPV6,
            '''                      Seconds32{loadBigEndian<std::uint32_t>(option.value, 2)},''',
            '''                      Seconds32{loadBigEndian<std::uint32_t>(option.value, 0)},'''),
    _mutant('RDNSS: an option with two addresses names nobody', _ICMPV6,
            '''                    if(option.value.size() < 6 + 16) { continue; }''',
            '''                    if(option.value.size() != 6 + 16) { continue; }'''),
    _mutant('RDNSS: an advertisement replaces the resolver a DHCPv6 server named', _SLAAC,
            '''        if(host().v6DnsFromDhcp && !host().v6DnsServer.isUnspecified()) { return; }''',
            '''        '''),
    _mutant('RDNSS: a lifetime of zero for any address withdraws the resolver', _SLAAC,
            '''            if(host().v6DnsServer == server) { host().clearV6DnsServer(); }''',
            '''            host().clearV6DnsServer();'''),
    _mutant('RDNSS: a multicast address is taken for a resolver', _SLAAC,
            '''        if(server.isUnspecified() || server.isMulticast()) { return; }''',
            '''        if(server.isUnspecified()) { return; }'''),
    _mutant('RDNSS: the lifetime never ends', _SLAAC,
            '''        expireRecursiveDnsServer(now);''',
            '''        '''),
    _mutant('RDNSS: the resolver outlives its link', _SLAAC,
            '''        host().clearV6DnsServer();
        host().v6LinkMtu = 0;''',
            '''        host().v6LinkMtu = 0;'''),
    # what an advertisement loses is counted: one mutant a site
    {
        'name': 'ndMalformed is not counted (Icmpv6.hpp:324)',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''    case icmp6::neighborSolicit:
        {
            if(msg.size() < 24) {
                ++ipv6.host().stats.ndMalformed;''',
        'new': '''    case icmp6::neighborSolicit:
        {
            if(msg.size() < 24) {''',
        'target': 'test_slaac_ra',
        'command': ['{build}/net/test_slaac_ra'],
    },
    {
        'name': 'ndMalformed is not counted (Icmpv6.hpp:370)',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''    case icmp6::neighborAdvert:
        {
            if(msg.size() < 24) {
                ++ipv6.host().stats.ndMalformed;''',
        'new': '''    case icmp6::neighborAdvert:
        {
            if(msg.size() < 24) {''',
        'target': 'test_slaac_ra',
        'command': ['{build}/net/test_slaac_ra'],
    },
    {
        'name': 'ndMalformed is not counted (Icmpv6.hpp:412)',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''            if(msg.size() < 16) {
                ++ipv6.host().stats.ndMalformed;''',
        'new': '''            if(msg.size() < 16) {''',
        'target': 'test_slaac_ra',
        'command': ['{build}/net/test_slaac_ra'],
    },
    {
        'name': 'ndRaRejected is not counted (Icmpv6.hpp:422)',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''                ++ipv6.host().stats.ndRaRejected;''',
        'new': '''                ''',
        'target': 'test_slaac_ra',
        'command': ['{build}/net/test_slaac_ra'],
    },
    {
        'name': 'ndMalformed is not counted (Icmpv6.hpp:453)',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''                if(option.value.size() < 30) {
                    ++ipv6.host().stats.ndMalformed;''',
        'new': '''                if(option.value.size() < 30) {''',
        'target': 'test_slaac_ra',
        'command': ['{build}/net/test_slaac_ra'],
    },
    {
        'name': 'slaacPrefixesIgnored is not counted (Icmpv6.hpp:465)',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''                if(preflen != 64) {
                    ++ipv6.host().stats.slaacPrefixesIgnored;''',
        'new': '''                if(preflen != 64) {''',
        'target': 'test_slaac_ra',
        'command': ['{build}/net/test_slaac_ra'],
    },
    {
        'name': 'slaacPrefixesIgnored is not counted (Icmpv6.hpp:489)',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''                if(!usable) {
                    ++ipv6.host().stats.slaacPrefixesIgnored;''',
        'new': '''                if(!usable) {''',
        'target': 'test_slaac_ra',
        'command': ['{build}/net/test_slaac_ra'],
    },
    {
        'name': 'slaacNoRoom is not counted (Slaac.hpp:158)',
        'file': 'src/kvasir/Net/Slaac.hpp',
        'old': '''                ++host().stats.slaacNoRoom;''',
        'new': '''                ''',
        'target': 'test_slaac_ra',
        'command': ['{build}/net/test_slaac_ra'],
    },
    {
        'name': 'slaacNoRoom is not counted (Slaac.hpp:181)',
        'file': 'src/kvasir/Net/Slaac.hpp',
        'old': '''            ++host().stats.slaacNoRoom;
            NET_LOG_W("SLAAC: no room for {} - Traits::slaacAddresses is {}",''',
        'new': '''            NET_LOG_W("SLAAC: no room for {} - Traits::slaacAddresses is {}",''',
        'target': 'test_slaac_ra',
        'command': ['{build}/net/test_slaac_ra'],
    },
    # the MTU option of an advertisement
    {
        'name': 'MTU option: a value below 1280 is taken',
        'file': 'src/kvasir/Net/Slaac.hpp',
        'old': '''        if(mtu < 1280 || mtu > Traits::ipMtu) { return; }''',
        'new': '''        if(mtu > Traits::ipMtu) { return; }''',
        'target': 'test_slaac_ra',
        'command': ['{build}/net/test_slaac_ra'],
    },
    {
        'name': "MTU option: a value above the link's own is taken",
        'file': 'src/kvasir/Net/Slaac.hpp',
        'old': '''        if(mtu < 1280 || mtu > Traits::ipMtu) { return; }''',
        'new': '''        if(mtu < 1280) { return; }''',
        'target': 'test_slaac_ra',
        'command': ['{build}/net/test_slaac_ra'],
    },
    {
        'name': 'MTU option: the value outlives its link',
        'file': 'src/kvasir/Net/Slaac.hpp',
        'old': '''        host().v6LinkMtu = 0;   // and what its routers said the link carries''',
        'new': '''        ''',
        'target': 'test_slaac_ra',
        'command': ['{build}/net/test_slaac_ra'],
    },
    {
        'name': 'MTU option: the IPv6 layer does not fragment by it',
        'file': 'src/kvasir/Net/Ipv6.hpp',
        'old': '''        std::size_t const link = host().v6LinkMtu != 0 ? host().v6LinkMtu : Traits::ipMtu;''',
        'new': '''        std::size_t const link = host().v6LinkMtu != 0 ? Traits::ipMtu : Traits::ipMtu;''',
        'target': 'test_slaac_ra',
        'command': ['{build}/net/test_slaac_ra'],
    },
    {
        'name': 'MTU option: the value is read two octets early',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''                    slaac.onLinkMtu(loadBigEndian<std::uint32_t>(option.value, 2));''',
        'new': '''                    slaac.onLinkMtu(loadBigEndian<std::uint32_t>(option.value, 0));''',
        'target': 'test_slaac_ra',
        'command': ['{build}/net/test_slaac_ra'],
    },
]

# Neighbour cache: unreachability detection by default, frames from an address that went dropped, a poisoned
# ARP reply let go (NeighborCache.hpp).
MUTANTS += [
    {
        'name': 'service drops nothing whose source went (SLAAC)',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '''            if(!parked.used || self.dropFromGoneSource(parked)) { continue; }''',
        'new': '''            if(!parked.used) { continue; }''',
        'target': 'test_slaac_ra',
        'command': ['{build}/net/test_slaac_ra'],
    },
    {
        'name': 'an answer releases a frame whose source went (SLAAC)',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '''            if(dropFromGoneSource(*oldest)) { continue; }''',
        'new': '''''',
        'target': 'test_slaac_ra',
        'command': ['{build}/net/test_slaac_ra'],
    },
    {
        'name': 'an IPv6 source is never gone (SLAAC)',
        'file': 'src/kvasir/Net/Host.hpp',
        'old': '''            return !source.isUnspecified() && !isOurUnicast(IpAddr{source});
        }''',
        'new': '''            return false;
        }''',
        'target': 'test_slaac_ra',
        'command': ['{build}/net/test_slaac_ra'],
    },
    {
        'name': 'a deprecated IPv6 source is gone',
        'file': 'src/kvasir/Net/Host.hpp',
        'old': '''            return !source.isUnspecified() && !isOurUnicast(IpAddr{source});
        }''',
        'new': '''            return !source.isUnspecified() && !ownsDhcpV6(source) && !(source == v6LinkLocal);
        }''',
        'target': 'test_slaac_ra',
        'command': ['{build}/net/test_slaac_ra'],
    },
    {
        'name': 'a solicited advertisement to all nodes defends a tentative address (RFC 4861 section 7.1.2)',
        'file': 'src/kvasir/Net/Icmpv6.hpp',
        'old': '''            if(solicitedFlag && pkt.dst.v6().isMulticast()) {''',
        'new': '''            if(false && solicitedFlag && pkt.dst.v6().isMulticast()) {''',
        'target': 'test_slaac_ra',
        'command': ['{build}/net/test_slaac_ra'],
    },
]

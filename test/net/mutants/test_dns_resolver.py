"""Mutants the test `test_dns_resolver` has to notice (tools/net_mutate.py)."""

_DNS = 'src/kvasir/Net/Dns.hpp'


def _mutant(name, old, new):
    return {
        'name': name,
        'file': _DNS,
        'old': old,
        'new': new,
        'target': 'test_dns_resolver',
        'command': ['{build}/net/test_dns_resolver'],
    }


MUTANTS = [
    _mutant('EDNS: the reply size announced is 512',
            '''            storeBigEndian<std::uint16_t>(opt, 3, replySize);''',
            '''            storeBigEndian<std::uint16_t>(opt, 3, 512);'''),
    _mutant('EDNS: the record is there and the header does not count it',
            '''/*additionalCount*/ edns ? std::uint16_t{1} : std::uint16_t{0}));''',
            '''/*additionalCount*/ edns ? std::uint16_t{0} : std::uint16_t{0}));'''),
    _mutant('EDNS: the record has the type of an address',
            '''            storeBigEndian<std::uint16_t>(opt, 1, dns::typeOpt);''',
            '''            storeBigEndian<std::uint16_t>(opt, 1, dns::typeA);'''),
    _mutant('EDNS: a FORMERR ends the lookup',
            '''        if(rcode == dns::rcodeFormErr && announcesReplySize && !query->plain && !overTcp) {''',
            '''        if(rcode == dns::rcodeFormErr && announcesReplySize && query->plain && !overTcp) {'''),
    _mutant('EDNS: a lookup inherits "asked plainly" from the one before it in its slot',
            '''        query->plain   = false;''',
            '''        '''),
    _mutant('a reply is cut at 512 octets',
            '''                       std::span<std::byte const>{rx->data.data(), rx->data.size()},''',
            '''                       std::span<std::byte const>{rx->data.data(),
                                                  std::min<std::size_t>(rx->data.size(), 512)},'''),
    _mutant('TCP: the length field counts itself',
            '''        storeBigEndian<std::uint16_t>(buf, 0, static_cast<std::uint16_t>(message.size()));''',
            '''        storeBigEndian<std::uint16_t>(buf, 0, static_cast<std::uint16_t>(message.size() + 2));'''),
    _mutant('TCP: an exchange has a hundred times as long',
            '''        tcp_.deadline = now + 2 * Traits::dnsTimeout;''',
            '''        tcp_.deadline = now + 200 * Traits::dnsTimeout;'''),
    _mutant('TCP: an exchange has half a second',
            '''        tcp_.deadline = now + 2 * Traits::dnsTimeout;''',
            '''        tcp_.deadline = now + Traits::dnsTimeout / 4;'''),
    _mutant('TCP: a truncated reply on the connection is counted as a datagram is',
            '''            if(query->overTcp) { return; }''',
            '''            '''),
    _mutant('TCP: a truncated reply is not asked again',
            '''                query->overTcp     = true;''',
            '''                query->overTcp     = false;'''),
    _mutant('TCP: the question is repeated over UDP while it is on a connection',
            '''            if(q.overTcp) { continue; }''',
            '''            '''),
    _mutant('TCP: two octets are a reply',
            '''              += std::min<std::size_t>(loadBigEndian<std::uint16_t>(whole, 0), whole.size() - 2);''',
            '''              += std::min<std::size_t>(loadBigEndian<std::uint16_t>(whole, 0), 0);'''),
    _mutant('TCP: a reply that is no answer leaves the lookup on its connection',
            '''            failTcp(q);   // not an answer to the question: the checks are a datagram\'s''',
            '''            endTcp();'''),
    _mutant('TCP: dnsTcpQueries is not counted',
            '''        ++stack_.host.stats.dnsTcpQueries;''',
            '''        '''),
    _mutant('TCP: dnsTcpFailures is not counted',
            '''        ++stack_.host.stats.dnsTcpFailures;''',
            '''        '''),
    _mutant('TCP: a refused connection is waited out',
            '''        if(tcp_.stream.closed() || now >= tcp_.deadline) {''',
            '''        if(now >= tcp_.deadline) {'''),
    _mutant('TCP: a server that closes without a reply is waited out',
            '''            if(tcp_.stream.peerClosed() && tcp_.stream.available() == 0) { failTcp(q); }''',
            '''            '''),
    _mutant('TCP: the connection and the packet are kept after the exchange',
            '''    void endTcp() { tcp_ = TcpExchange{}; }''',
            '''    void endTcp() { tcp_.slot = noQuery; }'''),
    _mutant('TCP: the connection goes to the first server whoever said truncated',
            '''                query->viaFallback = fromFallback && !fromPrimary;''',
            '''                query->viaFallback = false;'''),
    # what is not taken is counted: one mutant a site
    {
        'name': 'dnsRepliesRejected is not counted (Dns.hpp:591)',
        'file': 'src/kvasir/Net/Dns.hpp',
        'old': '''        if(!fromPrimary && !fromFallback) {
            ++stack_.host.stats.dnsRepliesRejected;''',
        'new': '''        if(!fromPrimary && !fromFallback) {''',
        'target': 'test_dns_resolver',
        'command': ['{build}/net/test_dns_resolver'],
    },
    {
        'name': 'dnsRepliesMalformed is not counted (Dns.hpp:595)',
        'file': 'src/kvasir/Net/Dns.hpp',
        'old': '''        if(msg.size() < dns::headerSize) {
            ++stack_.host.stats.dnsRepliesMalformed;''',
        'new': '''        if(msg.size() < dns::headerSize) {''',
        'target': 'test_dns_resolver',
        'command': ['{build}/net/test_dns_resolver'],
    },
    {
        'name': 'dnsRepliesRejected is not counted (Dns.hpp:602)',
        'file': 'src/kvasir/Net/Dns.hpp',
        'old': '''        if((flags & dns::flagResponse) == 0) {
            ++stack_.host.stats.dnsRepliesRejected;''',
        'new': '''        if((flags & dns::flagResponse) == 0) {''',
        'target': 'test_dns_resolver',
        'command': ['{build}/net/test_dns_resolver'],
    },
    {
        'name': 'dnsRepliesRejected is not counted (Dns.hpp:612)',
        'file': 'src/kvasir/Net/Dns.hpp',
        'old': '''        if(qd != 1) {
            ++stack_.host.stats.dnsRepliesRejected;''',
        'new': '''        if(qd != 1) {''',
        'target': 'test_dns_resolver',
        'command': ['{build}/net/test_dns_resolver'],
    },
    {
        'name': 'dnsRepliesMalformed is not counted (Dns.hpp:618)',
        'file': 'src/kvasir/Net/Dns.hpp',
        'old': '''        if(!echoed) {
            ++stack_.host.stats.dnsRepliesMalformed;''',
        'new': '''        if(!echoed) {''',
        'target': 'test_dns_resolver',
        'command': ['{build}/net/test_dns_resolver'],
    },
    {
        'name': 'dnsRepliesRejected is not counted (Dns.hpp:622)',
        'file': 'src/kvasir/Net/Dns.hpp',
        'old': '''        if(echoed->klass != dns::classIn) {
            ++stack_.host.stats.dnsRepliesRejected;''',
        'new': '''        if(echoed->klass != dns::classIn) {''',
        'target': 'test_dns_resolver',
        'command': ['{build}/net/test_dns_resolver'],
    },
    {
        'name': 'dnsRepliesRejected is not counted (Dns.hpp:639)',
        'file': 'src/kvasir/Net/Dns.hpp',
        'old': '''        if(query == nullptr) {
            ++stack_.host.stats.dnsRepliesRejected;''',
        'new': '''        if(query == nullptr) {''',
        'target': 'test_dns_resolver',
        'command': ['{build}/net/test_dns_resolver'],
    },
    {
        'name': 'dnsRepliesMalformed is not counted (Dns.hpp:711)',
        'file': 'src/kvasir/Net/Dns.hpp',
        'old': '''                ++stack_.host.stats.dnsRepliesMalformed;''',
        'new': '''                ''',
        'target': 'test_dns_resolver',
        'command': ['{build}/net/test_dns_resolver'],
    },
    {
        # RFC 2181 section 8: a TTL with the top bit set counts as zero.
        'name': 'a TTL with the top bit set is taken as it stands (DnsMessage.hpp, DnsReader::record)',
        'file': 'src/kvasir/Net/DnsMessage.hpp',
        'old': """        record.ttl      = Seconds32{(*ttl & 0x8000'0000U) != 0 ? 0U : *ttl};""",
        'new': """        record.ttl      = Seconds32{*ttl};""",
        'target': 'test_dns_resolver',
        'command': ['{build}/net/test_dns_resolver'],
    },
    {
        # A CNAME chain is cached under the name asked for, no longer than its shortest record.
        'name': "the CNAME's TTL does not bound the chain's cache entry (Dns.hpp onReply)",
        'file': 'src/kvasir/Net/Dns.hpp',
        'old': """                chainTtl = std::min(chainTtl, answer->ttl);""",
        'new': '',
        'target': 'test_dns_resolver',
        'command': ['{build}/net/test_dns_resolver'],
    },
    # The test link's responder (NeighborResponder, test/net/HostEnvironment.hpp): what this test needs of the
    # peer that answers the stack's ARP requests and Neighbor Solicitations, each call site on its own.
    {
        'name': "the link's responder sees no frame",
        'file': 'test/net/HostEnvironment.hpp',
        'old': '''        neighbors.look(d);''',
        'new': '''''',
        'target': 'test_dns_resolver',
        'command': ['{build}/net/test_dns_resolver'],
    },
    {
        'name': 'ask() hands no answer to the stack',
        'file': 'test/net/test_dns_resolver.cpp',
        'old': '''        link.neighbors.answer(link.stack);
        pending = questionOnWire();''',
        'new': '''        pending = questionOnWire();''',
        'target': 'test_dns_resolver',
        'command': ['{build}/net/test_dns_resolver'],
    },
    {
        'name': 'the server answers for no address',
        'file': 'test/net/test_dns_resolver.cpp',
        'old': '''        link.neighbors.answerFor(IpAddr{serverIp}, serverMac);
''',
        'new': '''''',
        'target': 'test_dns_resolver',
        'command': ['{build}/net/test_dns_resolver'],
    },
    {
        'name': "the board's tick hands no answer to the stack",
        'file': 'test/net/test_dns_resolver.cpp',
        'old': '''        link.neighbors.answer(link.stack);
        FuzzClock::advance(by);''',
        'new': '''        FuzzClock::advance(by);''',
        'target': 'test_dns_resolver',
        'command': ['{build}/net/test_dns_resolver'],
    },
]

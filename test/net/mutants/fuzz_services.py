"""Mutants the replay of fuzz_services has to notice (tools/net_mutate.py).

The replay is what the test suite runs (ctest net_fuzz_services): the committed seeds once, -runs=0. Each mutant here
makes the mDNS responder send what RFC 6762 forbids, a rule the target's judge (MdnsJudge) checks, and a hand-made
seed (fuzz_services_seeds.py) reaches it. A mutant that only silences the responder is test_mdns' to find: the judge
judges what is sent, not what is missing.
"""

REPLAY = ['{repo}/test/net_fuzz/seeds/fuzz_services', '-runs=0', '-timeout=10', '-rss_limit_mb=2048',
          '-artifact_prefix={build}/']
_MDNS = 'src/kvasir/Net/Mdns.hpp'


def _mutant(name, old, new):
    return {
        'name': name,
        'file': _MDNS,
        'old': old,
        'new': new,
        'target': 'fuzz_services',
        'command': ['{build}/net_fuzz/fuzz_services', *REPLAY],
    }


MUTANTS = [
    # Section 6.1 and RFC 4034 section 4.1.2: the restricted NSEC form, exactly the types the name has.
    _mutant('the NSEC says A where A is not (type 0)',
            '''                if(stack_.host.hasIp()) { bitmap[2] = std::byte{0x40}; }''',
            '''                if(stack_.host.hasIp()) { bitmap[2] = std::byte{0x80}; }'''),
    _mutant('the NSEC bitmap keeps its trailing zero octets',
            '''        std::size_t const bitmapLength = v6 != 0 ? 4 : 1;''',
            '''        std::size_t const bitmapLength = 4;'''),
    _mutant('the goodbye carries an NSEC',
            '''            records.additional = 0;''',
            ''''''),
    # RFC 1035 section 4.1.4: a pointer to the first owner.
    _mutant('the later owners point one octet off',
            '''                                          static_cast<std::uint16_t>(0xc000U | nameAt));''',
            '''                                          static_cast<std::uint16_t>(0xc000U | (nameAt + 1)));'''),
    _mutant('the Additional Section is not counted',
            '''          probe ? std::uint16_t{0} : answers,
          additional));''',
            '''          probe ? std::uint16_t{0} : answers,
          0));'''),
    # Sections 6.2 and 10.2: the AAAA RRSet whole, the other family beside an address answer.
    _mutant('the link-local address is no AAAA record',
            '''            if(auto const* address = next(host.v6LinkLocal)) { return address; }''',
            ''''''),
    _mutant('the DHCPv6 address is a record without a lease',
            '''        if(host.v6HasDhcp && !host.v6DhcpTentative && !host.ownsV6(host.v6Dhcp)) {''',
            '''        if(!host.v6LinkLocal.isUnspecified()) {'''),
    _mutant('no AAAA records beside an A answer',
            '''            records.additional = static_cast<std::uint8_t>(have & ~records.answer & ~known);''',
            '''            records.additional = static_cast<std::uint8_t>(have & ~records.answer & ~known & ~recordAaaa);'''),
    _mutant('no NSEC beside an answer of one family',
            '''                    records.additional |= recordNsec & ~records.answer;''',
            ''''''),
    # Section 6.7: a legacy querier's answer.
    _mutant('a legacy answer has the cache-flush bit',
            '''                                          legacy || probe ? mdns::classIn
                                                          : (mdns::classIn | mdns::cacheFlush));''',
            '''                                          probe ? mdns::classIn
                                                : (mdns::classIn | mdns::cacheFlush));'''),
    _mutant('a legacy answer has the TTL of mDNS proper',
            '''            Seconds32 const ttl = kind == Kind::goodbye ? Seconds32{0}
                                : legacy                ? mdns::legacyTtl
                                                        : mdns::hostTtl;''',
            '''            Seconds32 const ttl = kind == Kind::goodbye ? Seconds32{0} : mdns::hostTtl;'''),
    _mutant('a legacy answer does not repeat the ID',
            '''          queryField(dns::idOffset),   // 0 for mDNS proper (section 18.1)''',
            '''          std::uint16_t{0},'''),
    # Section 20: the IPv6 zone - where an answer goes, where a message comes from, what a probe proposes.
    _mutant('an answer goes to 224.0.0.251 whatever zone asked',
            '''        sendAnswer(unicast ? from : groupOf(zone),''',
            '''        sendAnswer(unicast ? from : groupOf(zoneV4),'''),
    _mutant('an answer goes to ff02::fb whatever zone asked',
            '''        sendAnswer(unicast ? from : groupOf(zone),''',
            '''        sendAnswer(unicast ? from : groupOf(zoneV6),'''),
    _mutant('a probe proposes the A record alone',
            '''multicast(due, addressRecords(), Kind::probe)''',
            '''multicast(due, Records{static_cast<std::uint8_t>(addressRecords().answer & recordA)}, Kind::probe)'''),
    _mutant('a probe proposes its first AAAA record twice',
            '''                for(std::size_t i = 0; auto const* address = v6At(i); ++i) {
                    putRecordHead(mdns::typeAaaa, 16);
                    writer.write(address->bytes);''',
            '''                for(std::size_t i = 0; auto const* address = v6At(i); ++i) {
                    putRecordHead(mdns::typeAaaa, 16);
                    writer.write(v6At(0)->bytes);'''),
    # The querier (fuzzMdnsQuerier's judge, the hand_mdns_querier_* seeds): what it takes as an answer.
    _mutant('the querier takes an answer with any ID',
            '''            if(q.status == DnsStatus::pending && q.id == id) { take(q, msg); }''',
            '''            if(q.status == DnsStatus::pending && (q.id == id || q.id != id)) { take(q, msg); }'''),
    _mutant('the querier takes an answer from any port',
            '''        if(from.port != mdns::port) { return; }
        // Section 11: a querier''',
            '''        if(false) { return; }
        // Section 11: a querier'''),
    _mutant('the querier takes an answer from off the link',
            '''        if(!mdns::fromTheLink(stack_, from, to)) {''',
            '''        if(false && !mdns::fromTheLink(stack_, from, to)) {'''),
    _mutant('the querier takes a goodbye',
            '''               || record->ttl == Seconds32{0})''',
            '''               || record->rdlength == 0xffff)'''),
    _mutant('the querier reads the bitmap from its least significant bit',
            '''                    && (std::to_integer<unsigned>(msg[at + 2 + octet]) & (0x80U >> (type % 8U)))''',
            '''                    && (std::to_integer<unsigned>(msg[at + 2 + octet]) & (0x01U << (type % 8U)))'''),
    _mutant('the querier asks a third time',
            '''        q.nextAsk = now + mdns::requeryInterval * (1U << std::min<unsigned>(q.asked, 3U));''',
            '''        q.nextAsk = now + mdns::requeryInterval;'''),
    _mutant('the querier asks for recursion',
            '''        writer.advanceTo(dns::writeHeader(writer.remaining(), q.id, 0, 1, 0));''',
            '''        writer.advanceTo(dns::writeHeader(writer.remaining(), q.id, 0x0100, 1, 0));'''),
]

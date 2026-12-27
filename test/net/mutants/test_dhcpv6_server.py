"""Mutants the test `test_dhcpv6_server` has to notice (tools/net_mutate.py).

Not here: the key hashed without the secret (`SipHash24(SecretKey{}, ...)`) or cut to 32 bits. Both survive, and
must: the test holds two DUIDs that collide under the old unkeyed FNV-1a, and no pair is known for SipHash under any
key - a 32-bit one would take a birthday search of about 2^16 DUIDs per key, which the test cannot do without the key.
"""

MUTANTS = [
    {
        'name': 'leases are kept under the unkeyed 32-bit FNV-1a of the DUID again (Dhcpv6Server.hpp clientKey)',
        'file': 'src/kvasir/Net/Dhcpv6Server.hpp',
        'old': '''        return sipHash24(drv.host.secret, duid);''',
        'new': '''        std::uint32_t hash = 0x811c9dc5U;
        for(std::byte const octet : duid) {
            hash ^= std::to_integer<std::uint8_t>(octet);
            hash *= 0x01000193U;
        }
        return hash;''',
        'target': 'test_dhcpv6_server',
        'command': ['{build}/net/test_dhcpv6_server'],
    },
]

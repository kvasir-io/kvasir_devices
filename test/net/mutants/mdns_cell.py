"""Mutants the mDNS cell has to notice (tools/net_mutate.py): test/net_live/mdns_cell.py runs avahi-daemon beside the
node in a private namespace (tools/net_host_link.sh `up avahi`, through sudo -n) and judges what avahi resolves the
node's name to and who keeps the name when avahi asks for it. A live run of about 30 s each."""

_COMMAND = ['python3', '-B', '{repo}/test/net_live/mdns_cell.py',
            '--node', '{build}/net_live/host_node_static']


def _mutant(name, old, new):
    return {'name': name, 'file': 'src/kvasir/Net/Mdns.hpp', 'old': old, 'new': new,
            'target': 'host_node_static', 'command': _COMMAND}


MUTANTS = [
    # RFC 6762 section 8.2: a probe is a query; an established host answers it, and the prober takes another name.
    _mutant('a probe for our name goes unanswered',
            '''        if(askingIn(to)) {
            if(probedAt_.set()) { breakTie(msg, r, qd, an, now); }
            return;
        }
''',
            '''        if(askingIn(to)) {
            if(probedAt_.set()) { breakTie(msg, r, qd, an, now); }
            return;
        }
        if(loadBigEndian<std::uint16_t>(msg, dns::nsCountOffset) != 0) { return; }
'''),
    # Section 6: the AAAA RRSet holds every IPv6 address of the interface; without them avahi finds none.
    _mutant('no address of ours in an AAAA answer',
            '        while(v6At(count) != nullptr) { ++count; }\n',
            '        while(count != 0 && v6At(count) != nullptr) { ++count; }\n'),
]

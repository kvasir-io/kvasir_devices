"""Mutants the test `test_tcp_client` has to notice (tools/net_mutate.py)."""

MUTANTS = [
    {
        'name': 'TCP: a lookup that cannot start is always notResolved',
        'file': 'src/kvasir/Net/TcpClient.hpp',
        'old': '''fail(DnsName::fromText(name) ? Failure::resolverBusy : Failure::notResolved);''',
        'new': '''fail(Failure::notResolved);''',
        'target': 'test_tcp_client',
        'command': ['{build}/net/test_tcp_client'],
    },
    {
        'name': 'TCP: a lookup that cannot start is always resolverBusy',
        'file': 'src/kvasir/Net/TcpClient.hpp',
        'old': '''fail(DnsName::fromText(name) ? Failure::resolverBusy : Failure::notResolved);''',
        'new': '''fail(Failure::resolverBusy);''',
        'target': 'test_tcp_client',
        'command': ['{build}/net/test_tcp_client'],
    },
    # An open the host has no address for is named so (Tcp::connect refuses it), not as a full pool.
    {
        'name': 'TCP: an open with no address is noSlot (the old code)',
        'file': 'src/kvasir/Net/TcpClient.hpp',
        'old': '''fail(eth_.stack.host.hasSourceFor(ip) ? Failure::noSlot : Failure::noAddress);''',
        'new': '''fail(Failure::noSlot);''',
        'target': 'test_tcp_client',
        'command': ['{build}/net/test_tcp_client'],
    },
    {
        'name': 'TCP: an open with every connection in use is noAddress',
        'file': 'src/kvasir/Net/TcpClient.hpp',
        'old': '''fail(eth_.stack.host.hasSourceFor(ip) ? Failure::noSlot : Failure::noAddress);''',
        'new': '''fail(Failure::noAddress);''',
        'target': 'test_tcp_client',
        'command': ['{build}/net/test_tcp_client'],
    },
    {
        'name': 'TCP: noAddress is described as a full pool',
        'file': 'src/kvasir/Net/NetTraits.hpp',
        'old': '''    case ClientFailure::noAddress:    return "no address to connect from";''',
        'new': '''    case ClientFailure::noAddress:    return "out of TCP connections";''',
        'target': 'test_tcp_client',
        'command': ['{build}/net/test_tcp_client'],
    },
    {
        'name': 'TCP: an open with no IPv6 address is taken as one with an address',
        'file': 'src/kvasir/Net/Host.hpp',
        'old': '''        return local.isV4() ? !local.v4().isUnspecified() : !local.v6().isUnspecified();''',
        'new': '''        return local.isV4() ? !local.v4().isUnspecified() : true;''',
        'target': 'test_tcp_client',
        'command': ['{build}/net/test_tcp_client'],
    },
]

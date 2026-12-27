"""Mutants the test `test_link_cycle` has to notice (tools/net_mutate.py)."""

# Neighbour cache: unreachability detection by default, frames from an address that went dropped, a poisoned
# ARP reply let go (NeighborCache.hpp).
MUTANTS = [
    {
        'name': 'clear() counts nothing',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '''            if(parked.used) { (void)dropFromGoneSource(parked); }''',
        'new': '''''',
        'target': 'test_link_cycle',
        'command': ['{build}/net/test_link_cycle'],
    },
    {
        'name': 'clear() counts every frame',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '''            if(parked.used) { (void)dropFromGoneSource(parked); }''',
        'new': '''            if(parked.used) { ++host().stats.neighborParkedSourceGone; }''',
        'target': 'test_link_cycle',
        'command': ['{build}/net/test_link_cycle'],
    },
    {
        'name': 'onLinkLost clears the caches before the addresses',
        'file': 'src/kvasir/Net/NetStack.hpp',
        'old': '''        tcp.abortAll(now);
        if constexpr(hasDhcp) {''',
        'new': '''        tcp.abortAll(now);
        arp.clear();
        ndp.clear();
        if constexpr(hasDhcp) {''',
        'target': 'test_link_cycle',
        'command': ['{build}/net/test_link_cycle'],
    },
    {
        'name': 'onLinkLost clears the NDP cache before the addresses',
        'file': 'src/kvasir/Net/NetStack.hpp',
        'old': '''        tcp.abortAll(now);
        if constexpr(hasDhcp) {''',
        'new': '''        tcp.abortAll(now);
        ndp.clear();
        if constexpr(hasDhcp) {''',
        'target': 'test_link_cycle',
        'command': ['{build}/net/test_link_cycle'],
    },
]

# A slot taken on one path and not given back: the census after the first and the third cycle of the lifecycle grid
# differs (HostEnvironment.hpp Census).
MUTANTS += [
    {
        'name': 'a released connection is never reclaimed',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        connection->used = false;   // engine reclaims once fully closed''',
        'new': '''        (void)connection->used;''',
        'target': 'test_link_cycle',
        'command': ['{build}/net/test_link_cycle'],
    },
    {
        'name': 'a leave does not undo its join',
        'file': 'src/kvasir/Net/Host.hpp',
        'old': '''                if(--joins[i] != 0) { return GroupLeave::stillJoined; }''',
        'new': '''                if(joins[i] != 0) { return GroupLeave::stillJoined; }''',
        'target': 'test_link_cycle',
        'command': ['{build}/net/test_link_cycle'],
    },
]

# A link lost with something in flight: the lifecycle grid's connection leaves a handshake in the backlog and a
# datagram parked for a neighbour that has not answered, and a link loss has to give both back.
MUTANTS += [
    {
        'name': 'a link loss keeps the frames parked for a neighbour',
        'file': 'src/kvasir/Net/NeighborCache.hpp',
        'old': '''            if(parked.used) { (void)dropFromGoneSource(parked); }
            parked.frame.reset();
            parked = Pending{};''',
        'new': '''            if(parked.used) { (void)dropFromGoneSource(parked); }
            parked.used = false;''',
        'target': 'test_link_cycle',
        'command': ['{build}/net/test_link_cycle'],
    },
    {
        'name': 'a link loss keeps the half-open handshakes',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''            abort(connection, now, /*tellPeer=*/false, TcpCloseReason::linkLost);
        }
        backlog.clear();''',
        'new': '''            abort(connection, now, /*tellPeer=*/false, TcpCloseReason::linkLost);
        }''',
        'target': 'test_link_cycle',
        'command': ['{build}/net/test_link_cycle'],
    },
]

# The log gate per case (test/net/shims/uc_log/uc_log.hpp): the full pool is said once however many are refused.
MUTANTS += [
    {
        'name': 'the full pool is said for every refused client',
        'file': 'src/kvasir/Net/Tcp.hpp',
        'old': '''        if(poolFullReported_) { return; }
        poolFullReported_ = true;''',
        'new': '''        poolFullReported_ = true;''',
        'target': 'test_link_cycle',
        'command': ['{build}/net/test_link_cycle'],
    },
]

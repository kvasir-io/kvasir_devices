"""Mutants the link driver contract has to notice (tools/net_mutate.py), run on FdLink: the shared application API
(LinkDriverBase, LinkDriver.hpp) and FdLink's link loss. The drivers' own halves are in test_link_contract_<driver>.py.
"""

_BASE = 'src/kvasir/Net/LinkDriver.hpp'
_FD = 'src/kvasir/Net/drivers/Linux/FdLink.hpp'
_UDP = 'src/kvasir/Net/Udp.hpp'


def _mutant(name, file, old, new):
    return {'name': name, 'file': file, 'old': old, 'new': new, 'target': 'test_link_contract_fd',
            'command': ['{build}/net/test_link_contract_fd']}


MUTANTS = [
    _mutant('a link that comes up is not told to the stack', _FD,
            '''        stack.onLinkUp(now);
''', ''''''),
    _mutant("a bulk port's datagram takes the reserve and is refused by the driver", _UDP,
            '''        if(portClass == PortClass::bulk && !host->roomForNewData()) {''',
            '''        if(portClass == PortClass::bulk && !host->roomForNewData() && host->pool == nullptr) {'''),
    _mutant('a socket refused before ready does not say why', _BASE,
            '''        if(!self().ready()) { return UdpSocket{BindFailure::notReady}; }''',
            '''        if(!self().ready()) { return UdpSocket{}; }'''),
    # B024: the timeout dropped on its way through the wrapper.
    _mutant('connectTcp drops its timeout', _BASE,
            '''        return driver.stack.connectTcp(address, port, which, connectTimeout);''',
            '''        return driver.stack.connectTcp(address, port, which, connectTimeout * 0);'''),
    _mutant('connectTcp before ready', _BASE,
            '''        Driver& driver = self();
        if(!driver.ready()) { return {}; }''',
            '''        Driver& driver = self();'''),
    _mutant('tcpListen before ready', _BASE,
            '''        if(!self().ready()) { return false; }
        return self().stack.tcpListen(port, which);''',
            '''        return self().stack.tcpListen(port, which);'''),
    _mutant('openUdp before ready', _BASE,
            '''        if(!self().ready()) { return UdpSocket{BindFailure::notReady}; }''',
            ''''''),
    _mutant('a failed descriptor is not told to the stack', _FD,
            '''        health_.stageLost += static_cast<std::uint32_t>(txStage.clear());
        stack.onLinkLost(Clock::now());
    }''',
            '''        health_.stageLost += static_cast<std::uint32_t>(txStage.clear());
    }'''),
    _mutant('a failed descriptor keeps the driver ready', _FD,
            '''        NET_LOG_W("fdlink: the descriptor failed - link down");
        ready_ = false;''',
            '''        NET_LOG_W("fdlink: the descriptor failed - link down");'''),
    _mutant('a failed descriptor drops the staged frames uncounted', _FD,
            '''        ready_ = false;
        health_.stageLost += static_cast<std::uint32_t>(txStage.clear());
        stack.onLinkLost(Clock::now());
    }''',
            '''        ready_ = false;
        (void)txStage.clear();
        stack.onLinkLost(Clock::now());
    }'''),
    _mutant('the staging ring says it dropped nothing', 'src/kvasir/Net/TxStagingRing.hpp',
            '''        return held;''',
            '''        return 0 * held;'''),
    # Round three found no test that a port's class is passed on.
    _mutant('openUdp drops its port class', _BASE,
            '''        return self().stack.openUdp(port, which);''',
            '''        (void)which;
        return self().stack.openUdp(port, PortClass::bulk);'''),
    _mutant('tcpListen drops its port class', _BASE,
            '''        return self().stack.tcpListen(port, which);''',
            '''        (void)which;
        return self().stack.tcpListen(port, PortClass::bulk);'''),
    _mutant('connectTcp drops its port class', _BASE,
            '''        return driver.stack.connectTcp(address, port, which, connectTimeout);''',
            '''        (void)which;
        return driver.stack.connectTcp(address, port, PortClass::bulk, connectTimeout);'''),
]

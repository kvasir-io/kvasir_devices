"""Mutants the test `test_udp_answer` has to notice (tools/net_mutate.py)."""

MUTANTS = [
    {
        'name': 'a datagram is taken out whether there is room for its answer or not (what service() does)',
        'file': 'src/kvasir/Net/UdpPort.hpp',
        'old': '''        if(socket_.roomToSend()) { return true; }''',
        'new': '''        if(socket_.roomToSend() || true) { return true; }''',
        'target': 'test_udp_answer',
        'command': ['{build}/net/test_udp_answer'],
    },
    {
        'name': 'the copying form does not ask for the first one',
        'file': 'src/kvasir/Net/UdpPort.hpp',
        'old': '''        if(!open() || !mayAnswer()) { return; }''',
        'new': '''        if(!open()) { return; }''',
        'target': 'test_udp_answer',
        'command': ['{build}/net/test_udp_answer'],
    },
    {
        'name': 'what waits for room waits for ever',
        'file': 'src/kvasir/Net/Udp.hpp',
        'old': '''        } else if(now - waitsSince_ >= limit) {''',
        'new': '''        } else if(now - waitsSince_ >= limit * 1000) {''',
        'target': 'test_udp_answer',
        'command': ['{build}/net/test_udp_answer'],
    },
    {
        'name': 'it is given up in the next pass',
        'file': 'src/kvasir/Net/Udp.hpp',
        'old': '''        } else if(now - waitsSince_ >= limit) {''',
        'new': '''        } else if(now - waitsSince_ >= limit / 1000) {''',
        'target': 'test_udp_answer',
        'command': ['{build}/net/test_udp_answer'],
    },
    {
        'name': 'the second goes on when a datagram has left the queue',
        'file': 'src/kvasir/Net/Udp.hpp',
        'old': '''        waits_ = false;   // whoever took it, and why: the next one\'s wait is its own
''',
        'new': '''''',
        'target': 'test_udp_answer',
        'command': ['{build}/net/test_udp_answer'],
    },
    {
        'name': 'what is given up is not counted',
        'file': 'src/kvasir/Net/Udp.hpp',
        'old': '''            host->stats.udpSendRefused += static_cast<std::uint32_t>(count_);
            reset();''',
        'new': '''            reset();''',
        'target': 'test_udp_answer',
        'command': ['{build}/net/test_udp_answer'],
    },
    {
        'name': 'what is given up keeps its packets',
        'file': 'src/kvasir/Net/Udp.hpp',
        'old': '''            host->stats.udpSendRefused += static_cast<std::uint32_t>(count_);
            reset();''',
        'new': '''            host->stats.udpSendRefused += static_cast<std::uint32_t>(count_);''',
        'target': 'test_udp_answer',
        'command': ['{build}/net/test_udp_answer'],
    },
    {
        'name': 'a bulk port is told there is room in the reserve',
        'file': 'src/kvasir/Net/Udp.hpp',
        'old': '''            && (portClass != PortClass::bulk || host->roomForNewData());''',
        'new': '''            ;''',
        'target': 'test_udp_answer',
        'command': ['{build}/net/test_udp_answer'],
    },
    {
        'name': 'a service port is held back like a bulk one',
        'file': 'src/kvasir/Net/Udp.hpp',
        'old': '''            && (portClass != PortClass::bulk || host->roomForNewData());''',
        'new': '''            && host->roomForNewData();''',
        'target': 'test_udp_answer',
        'command': ['{build}/net/test_udp_answer'],
    },
    {
        'name': 'a full ring is taken for room',
        'file': 'src/kvasir/Net/Udp.hpp',
        'old': '''        return host != nullptr && !host->stagingFull()
''',
        'new': '''        return host != nullptr
''',
        'target': 'test_udp_answer',
        'command': ['{build}/net/test_udp_answer'],
    },
    {
        'name': 'a link that goes leaves the datagrams of bulk ports',
        'file': 'src/kvasir/Net/NetStack.hpp',
        'old': '''        giveUp(udpPool);
''',
        'new': '''''',
        'target': 'test_udp_answer',
        'command': ['{build}/net/test_udp_answer'],
    },
    {
        'name': 'a link that goes leaves those of service ports',
        'file': 'src/kvasir/Net/NetStack.hpp',
        'old': '''        giveUp(udpServicePool);
''',
        'new': '''''',
        'target': 'test_udp_answer',
        'command': ['{build}/net/test_udp_answer'],
    },
    {
        'name': 'what the link took is not counted',
        'file': 'src/kvasir/Net/NetStack.hpp',
        'old': '''                host.stats.udpEvicted += static_cast<std::uint32_t>(socket.queued());
''',
        'new': '''''',
        'target': 'test_udp_answer',
        'command': ['{build}/net/test_udp_answer'],
    },
]

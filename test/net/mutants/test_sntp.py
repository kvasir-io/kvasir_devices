"""Mutants the test `test_sntp` has to notice (tools/net_mutate.py)."""

MUTANTS = [
    {
        'name': 'sntpRepliesRejected is not counted (Sntp.hpp:327)',
        'file': 'src/kvasir/Net/Sntp.hpp',
        'old': '''        if(!takeReply(from, msg, now)) { ++stack_.host.stats.sntpRepliesRejected; }''',
        'new': '''        if(!takeReply(from, msg, now)) { (void)0; }''',
        'target': 'test_sntp',
        'command': ['{build}/net/test_sntp'],
    },
    # RFC 4330 section 3's era rule (NtpTimestamp::dated): every stamp in era 0, the server's taken bare, as before.
    {
        'name': 'every server stamp is read in era 0 (Sntp.hpp, NtpTimestamp::dated)',
        'file': 'src/kvasir/Net/Sntp.hpp',
        'old': """    bool const firstEra = (seconds & 0x8000'0000U) != 0;""",
        'new': """    bool const firstEra = seconds != 0;""",
        'target': 'test_sntp',
        'command': ['{build}/net/test_sntp'],
    },
    {
        'name': "the server's receive stamp is not dated (Sntp.hpp takeReply)",
        'file': 'src/kvasir/Net/Sntp.hpp',
        'old': """        NtpDate const receive     = receiveStamp.dated();""",
        'new': """        NtpDate const receive     = NtpDate::ours(receiveStamp);""",
        'target': 'test_sntp',
        'command': ['{build}/net/test_sntp'],
    },
    {
        'name': "the server's transmit stamp is not dated (Sntp.hpp takeReply)",
        'file': 'src/kvasir/Net/Sntp.hpp',
        'old': """        NtpDate const transmit    = transmitStamp.dated();""",
        'new': """        NtpDate const transmit    = NtpDate::ours(transmitStamp);""",
        'target': 'test_sntp',
        'command': ['{build}/net/test_sntp'],
    },
    {
        'name': "a reply sent before it was received is taken (Sntp.hpp takeReply)",
        'file': 'src/kvasir/Net/Sntp.hpp',
        'old': """        if(t3T2.count() < 0) { return false; }""",
        'new': '',
        'target': 'test_sntp',
        'command': ['{build}/net/test_sntp'],
    },
    # The test link's responder (NeighborResponder, test/net/HostEnvironment.hpp): what this test needs of the
    # peer that answers the stack's ARP requests and Neighbor Solicitations, each call site on its own.
    {
        'name': "the link's responder sees no frame",
        'file': 'test/net/HostEnvironment.hpp',
        'old': '''        neighbors.look(d);''',
        'new': '''''',
        'target': 'test_sntp',
        'command': ['{build}/net/test_sntp'],
    },
    {
        'name': "the board's tick hands no answer to the stack",
        'file': 'test/net/test_sntp.cpp',
        'old': '''        link.neighbors.answer(link.stack);
        FuzzClock::advance(by);''',
        'new': '''        FuzzClock::advance(by);''',
        'target': 'test_sntp',
        'command': ['{build}/net/test_sntp'],
    },
    {
        'name': 'the server answers for no address',
        'file': 'test/net/test_sntp.cpp',
        'old': '''        link.neighbors.answerFor(IpAddr{serverIp}, serverMac);
''',
        'new': '''''',
        'target': 'test_sntp',
        'command': ['{build}/net/test_sntp'],
    },
    # setServer: another server is asked at once, the same one named again changes nothing.
    {
        'name': "another server waits for the old one's reply (Sntp.hpp setServer)",
        'file': 'src/kvasir/Net/Sntp.hpp',
        'old': """        outstanding_ = false;
        retry_       = Traits::sntpRetry;""",
        'new': """        retry_       = Traits::sntpRetry;""",
        'target': 'test_sntp',
        'command': ['{build}/net/test_sntp'],
    },
    {
        'name': "another server waits for the old one's next poll (Sntp.hpp setServer)",
        'file': 'src/kvasir/Net/Sntp.hpp',
        'old': """        nextQuery_     = std::max(now, nextChangeAsks_);""",
        'new': """        nextQuery_     = std::max(nextQuery_, nextChangeAsks_);""",
        'target': 'test_sntp',
        'command': ['{build}/net/test_sntp'],
    },
    {
        'name': 'another server inherits the backoff (Sntp.hpp setServer)',
        'file': 'src/kvasir/Net/Sntp.hpp',
        'old': """        outstanding_ = false;
        retry_       = Traits::sntpRetry;""",
        'new': """        outstanding_ = false;""",
        'target': 'test_sntp',
        'command': ['{build}/net/test_sntp'],
    },
    {
        'name': 'the same server named again is asked again (Sntp.hpp setServer)',
        'file': 'src/kvasir/Net/Sntp.hpp',
        'old': """        if(server_ == server && serverPort_ == port) { return; }""",
        'new': """""",
        'target': 'test_sntp',
        'command': ['{build}/net/test_sntp'],
    },
    {
        'name': 'another port is the same server (Sntp.hpp setServer)',
        'file': 'src/kvasir/Net/Sntp.hpp',
        'old': """        if(server_ == server && serverPort_ == port) { return; }""",
        'new': """        if(server_ == server) { return; }""",
        'target': 'test_sntp',
        'command': ['{build}/net/test_sntp'],
    },
    {
        'name': 'every change of the server asks at once (Sntp.hpp setServer)',
        'file': 'src/kvasir/Net/Sntp.hpp',
        'old': """        nextQuery_     = std::max(now, nextChangeAsks_);""",
        'new': """        nextQuery_     = now;""",
        'target': 'test_sntp',
        'command': ['{build}/net/test_sntp'],
    },
    {
        'name': 'the wait between changes is never set (Sntp.hpp setServer)',
        'file': 'src/kvasir/Net/Sntp.hpp',
        'old': """        if(configured() && nextQuery_ == now) { nextChangeAsks_ = now + Traits::sntpRetry; }""",
        'new': """""",
        'target': 'test_sntp',
        'command': ['{build}/net/test_sntp'],
    },
    {
        'name': 'each change moves the wait on (Sntp.hpp setServer)',
        'file': 'src/kvasir/Net/Sntp.hpp',
        'old': """        if(configured() && nextQuery_ == now) { nextChangeAsks_ = now + Traits::sntpRetry; }""",
        'new': """        nextChangeAsks_ = nextQuery_ + Traits::sntpRetry;""",
        'target': 'test_sntp',
        'command': ['{build}/net/test_sntp'],
    },
    {
        'name': 'the first server named counts as a change (Sntp.hpp setServer)',
        'file': 'src/kvasir/Net/Sntp.hpp',
        'old': """        if(configured() && nextQuery_ == now) {""",
        'new': """        if(nextQuery_ == now) {""",
        'target': 'test_sntp',
        'command': ['{build}/net/test_sntp'],
    },
]

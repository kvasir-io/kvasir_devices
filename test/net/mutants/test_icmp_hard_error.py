"""Mutants the test `test_icmp_hard_error` has to notice (tools/net_mutate.py)."""


def _mutant(name, file, old, new):
    return {'name': name, 'file': f'src/kvasir/Net/{file}', 'old': old, 'new': new, 'target': 'test_icmp_hard_error',
            'command': ['{build}/net/test_icmp_hard_error']}


MUTANTS = [
    _mutant('an open is not ended', 'Tcp.hpp',
            'abort(*connection, now, /*tellPeer=*/false, TcpCloseReason::refused);\n    }\n\n    // The segment size',
            '(void)now;\n    }\n\n    // The segment size'),
    _mutant('an established connection is ended', 'Tcp.hpp',
            'connection == nullptr || connection->state != TcpState::synSent\n',
            'connection == nullptr\n'),
    _mutant('the sequence number is not looked at', 'Tcp.hpp', '           || quotedSeq != connection->iss)',
            '           || (quotedSeq != connection->iss && false))'),
    _mutant('the quote\'s protocol is not looked at', 'Icmp.hpp',
            'if(quoted.protocol != std::to_underlying(IpProto::tcp) || quoted.transport.size() < 8\n',
            'if(quoted.transport.size() < 8\n'),
    _mutant('no budget', 'Icmp.hpp', '\n       || !ip.replyBudget.allow(now))\n    {\n        ++ip.host().stats.icmpErrorsIgnored;',
            '\n       || (!ip.replyBudget.allow(now) && false))\n    {\n        ++ip.host().stats.icmpErrorsIgnored;'),
    _mutant('IPv4: a datagram of another host', 'Icmp.hpp',
            'if(!quoted || !ip.destinationWasUnicast() || quoted->src != ip.host().ip) {', 'if(!quoted) {'),
    _mutant('IPv6: a datagram of another host', 'Icmpv6.hpp',
            'if(!quoted || !host.isOurUnicast(pkt.dst) || !host.isOurUnicast(IpAddr{quoted->src})) {', 'if(!quoted) {'),
    _mutant('IPv4: any code is hard', 'Icmp.hpp',
            'std::to_integer<std::uint8_t>(msg[1]) == IcmpHeader::codeProtocolUnreachable', 'msg[1] != std::byte{4}'),
    _mutant('IPv6: any code is hard', 'Icmpv6.hpp',
            'std::to_integer<std::uint8_t>(msg[1]) == icmp6::administrativelyProhibited', 'true'),
]

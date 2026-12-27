// TcpClient - the outbound half an application used to assemble by hand.
//
// The stack's active open has its own test (test_tcp_active_open);
// what had none was everything an application wraps around it: resolve the
// name first, hold the lookup slot, start the connect once the address is
// known, give a reason when it fails, notice a link loss, and close when the
// peer has finished. ControlService carried all of that in four members and a
// deadline; a second client would have copied it. Each of those is a check
// here, and each failure is named rather than reported as "not established".

#include "TcpTestHelpers.hpp"
#include "kvasir/Net/TcpClient.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <string>
#include <string_view>
#include <vector>

using namespace Kvasir::Net;
using namespace KvasirTcpTest;
using NetFuzz::FuzzTraits;

namespace {

int failures = 0;
int checks   = 0;

void check(bool               ok,
           std::string const& what) {
    ++checks;
    std::printf("  %-70s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

using Stack = NetFuzz::NullLink::Stack;

Ipv4Address const serverIp{"192.0.2.1"};   // the DNS server
MacAddress const  ourMac{"02:00:00:00:00:01"};
MacAddress const  serverMac{"02:00:00:00:00:aa"};

constexpr std::uint16_t peerPort = 7000;
constexpr std::uint16_t window   = 65535;
constexpr char const*   name     = "peer.example";

// Everything TcpClient asks an Eth for.
struct HostEth {
    using Clock     = FuzzClock;
    using Stack     = ::Stack;
    using Traits    = FuzzTraits;
    using TcpStream = Kvasir::Net::TcpStream<Stack>;

    Stack& stack;

    TcpStream connectTcp(IpAddr                    ip,
                         std::uint16_t             port,
                         PortClass                 which,
                         std::chrono::milliseconds timeout) {
        return stack.connectTcp(ip, port, which, timeout);
    }
};

using Resolver = DnsClient<Stack, FuzzClock, FuzzTraits>;
using Client   = TcpClient<HostEth>;

template<NetworkInteger Value>
void appendBigEndian(std::vector<std::byte>& out,
                     Value                   value) {
    std::array<std::byte, sizeof(Value)> bytes{};
    storeBigEndian<Value>(bytes, 0, value);
    out.insert(out.end(), bytes.begin(), bytes.end());
}

void putName(std::vector<std::byte>& out,
             std::string_view        text) {
    std::vector<std::byte> wire;
    std::size_t            start = 0;
    while(start < text.size()) {
        std::size_t const dot = std::min(text.find('.', start), text.size());
        wire.push_back(static_cast<std::byte>(dot - start));
        for(std::size_t i = start; i < dot; ++i) {
            wire.push_back(static_cast<std::byte>(text[i]));
        }
        start = dot + 1;
    }
    wire.push_back(std::byte{0});
    out.insert(out.end(), wire.begin(), wire.end());
}

struct Board {
    NetFuzz::NullLink link;
    HostEth           eth{link.stack};
    Resolver          dns{link.stack};
    Client            client{eth, dns, {.connectTimeout = std::chrono::seconds{5}}};

    Board(Board const&)            = delete;
    Board& operator=(Board const&) = delete;

    Board() {
        FuzzClock::reset();
        link.keepFrames        = true;
        link.stack.host.secret = NetFuzz::testKey(0x51 + KvasirTcpTest::keySalt);
        link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());
        link.stack.arp.insert(serverIp, serverMac, FuzzClock::now());
        dns.setServer(IpAddr{serverIp});
        dns.start();
    }

    // In the order a main loop has them: the resolver reads its reply before
    // the client asks whether it is done.
    void pump() {
        dns.service(NetFuzz::tick());
        client.service(NetFuzz::tick());
        link.stack.tcp.service(FuzzClock::now());
    }

    void tick(std::chrono::milliseconds by) {
        FuzzClock::advance(by);
        pump();
    }

    // The last SYN we sent to `port`, if any.
    std::optional<WireSegment> ourSyn(std::uint16_t port = peerPort) {
        std::optional<WireSegment> found;
        for(auto const& frame : link.frames) {
            auto const seg = lastTcpSegment(frame);
            if(seg && seg->dport == port && (seg->flags & tcp_flag::syn) != 0) { found = seg; }
        }
        return found;
    }

    std::size_t framesTo(std::uint16_t port,
                         std::uint8_t  flag) {
        std::size_t n = 0;
        for(auto const& frame : link.frames) {
            auto const seg = lastTcpSegment(frame);
            if(seg && seg->dport == port && (seg->flags & flag) != 0) { ++n; }
        }
        return n;
    }

    // The peer answers our SYN.
    void synack(std::uint32_t peerIss = 9000) {
        auto const syn = ourSyn();
        if(!syn) {
            check(false, "a SYN went out to answer");
            return;
        }
        auto const opt = mssOption(1460);
        auto seg = segmentWithOptions(peerPort,
                                      syn->sport,
                                      peerIss,
                                      syn->seq + 1,
                                      static_cast<std::uint8_t>(tcp_flag::syn | tcp_flag::ack),
                                      window,
                                      std::span<std::byte const>{opt});
        deliver(link.stack, seg);
        pump();
    }

    void peerRstToSyn() {
        auto const syn = ourSyn();
        if(!syn) {
            check(false, "a SYN went out to refuse");
            return;
        }
        auto rst = segment(peerPort, syn->sport, 0, syn->seq + 1, tcp_flag::rst | tcp_flag::ack, 0);
        deliver(link.stack, rst);
        pump();
    }

    void peerFin(std::uint32_t peerSeq) {
        auto const* c = findConn(link.stack, peerPort, client.stream().localPort());
        if(c == nullptr) {
            check(false, "a connection to FIN");
            return;
        }
        localPort_ = c->localPort;
        auto fin   = segment(peerPort,
                             c->localPort,
                             peerSeq,
                             c->sndNxt.value(),
                             tcp_flag::fin | tcp_flag::ack,
                             window);
        deliver(link.stack, fin);
        pump();
    }

    // The peer acknowledges our FIN: LAST_ACK -> Closed.
    void peerAckOurFin(std::uint32_t peerSeq) {
        auto const* c = findConn(link.stack, peerPort, localPort_);
        if(c == nullptr) {
            check(false, "a connection in LAST_ACK to acknowledge");
            return;
        }
        auto ack
          = segment(peerPort, c->localPort, peerSeq, c->sndNxt.value(), tcp_flag::ack, window);
        deliver(link.stack, ack);
        pump();
    }

    std::uint16_t localPort_{0};

    [[nodiscard]] std::size_t stackSlotsClaimed() const {
        std::size_t n = 0;
        for(auto const& c : link.stack.tcp.conns) {
            if(c.used) { ++n; }
        }
        return n;
    }

    // The DNS question as it went out (client port and ID), or nothing.
    struct Question {
        bool          present{false};
        std::uint16_t clientPort{0};
        std::uint16_t id{0};
        std::uint16_t qtype{0};   // RFC 1035 §3.2.2: 1 = A, 28 = AAAA
    };

    [[nodiscard]] Question questionOnWire() const {
        Question q{};
        for(auto const& f : link.frames) {
            if(f.size() < 14 + 20 + 8 + 12) { continue; }
            if(f[14 + 9] != static_cast<std::byte>(std::to_underlying(IpProto::udp))) { continue; }
            auto const view = std::span<std::byte const>{f};
            if(loadBigEndian<std::uint16_t>(view, 14 + 20 + 2) != 53) { continue; }
            q.present    = true;
            q.clientPort = loadBigEndian<std::uint16_t>(view, 14 + 20 + 0);
            q.id         = loadBigEndian<std::uint16_t>(view, 14 + 20 + 8);
            // Walk the QNAME labels to the QTYPE that follows them.
            std::size_t at = 14 + 20 + 8 + 12;
            while(at < view.size() && view[at] != std::byte{0}) {
                at += 1 + std::to_integer<std::size_t>(view[at]);
            }
            if(at + 3 <= view.size()) { q.qtype = loadBigEndian<std::uint16_t>(view, at + 1); }
        }
        return q;
    }

    // The server answers the question with `address`, or NXDOMAIN.
    void dnsAnswer(std::optional<Ipv4Address> address) {
        auto const q = questionOnWire();
        if(!q.present) {
            check(false, "a DNS question went out to answer");
            return;
        }
        std::vector<std::byte> msg;
        appendBigEndian<std::uint16_t>(msg, q.id);
        appendBigEndian<std::uint16_t>(msg,
                                       static_cast<std::uint16_t>(0x8000U | (address ? 0U : 3U)));
        appendBigEndian<std::uint16_t>(msg, 1);
        appendBigEndian<std::uint16_t>(msg, static_cast<std::uint16_t>(address ? 1 : 0));
        appendBigEndian<std::uint16_t>(msg, 0);
        appendBigEndian<std::uint16_t>(msg, 0);
        putName(msg, name);
        appendBigEndian<std::uint16_t>(msg, 1);
        appendBigEndian<std::uint16_t>(msg, 1);
        if(address) {
            putName(msg, name);
            appendBigEndian<std::uint16_t>(msg, 1);
            appendBigEndian<std::uint16_t>(msg, 1);
            appendBigEndian<std::uint32_t>(msg, 300);
            appendBigEndian<std::uint16_t>(msg, 4);
            msg.insert(msg.end(), address->octets.begin(), address->octets.end());
        }

        std::vector<std::byte> udp(8 + msg.size(), std::byte{0});
        storeBigEndian<std::uint16_t>(udp, 0, 53);
        storeBigEndian<std::uint16_t>(udp, 2, q.clientPort);
        storeBigEndian<std::uint16_t>(udp, 4, static_cast<std::uint16_t>(udp.size()));
        std::ranges::copy(msg, udp.begin() + 8);
        storeBigEndian<std::uint16_t>(udp, 6, l4Checksum(serverIp, ourIp, 17, udp));

        std::vector<std::byte> frame(14 + 20 + udp.size(), std::byte{0});
        std::ranges::copy(ourMac.octets, frame.begin());
        std::ranges::copy(serverMac.octets, frame.begin() + 6);
        storeBigEndian<std::uint16_t>(frame, 12, 0x0800);
        frame[14] = std::byte{0x45};
        storeBigEndian<std::uint16_t>(frame, 14 + 2, static_cast<std::uint16_t>(20 + udp.size()));
        frame[14 + 8] = std::byte{64};
        frame[14 + 9] = static_cast<std::byte>(std::to_underlying(IpProto::udp));
        std::ranges::copy(serverIp.octets, frame.begin() + 14 + 12);
        std::ranges::copy(ourIp.octets, frame.begin() + 14 + 16);
        storeBigEndian<std::uint16_t>(
          frame,
          14 + 10,
          ipChecksum(std::span<std::byte const>{frame}.subspan(14, 20)));
        std::ranges::copy(udp, frame.begin() + 14 + 20);
        link.stack.onFrame(std::span<std::byte>{frame}, FuzzClock::now());
        pump();
    }
};

void testConnectByAddressEstablishesAndCarriesData() {
    std::printf("connect by address\n");
    Board board;
    auto& client = board.client;
    check(client.state() == Client::State::idle, "a fresh client is idle");

    check(client.connect(IpAddr{peerIp}, peerPort), "connect() starts");
    board.pump();
    check(client.state() == Client::State::connecting, "and the client is connecting");
    check(board.ourSyn().has_value(), "a SYN went out");
    check(!client, "not established yet");

    board.synack();
    check(client.state() == Client::State::established, "the SYN-ACK establishes it");
    check(static_cast<bool>(client), "and the client is truthy");
    check(client.stream().send("hi\n") == 3, "data goes through the stream");
    board.pump();
    check(board.framesTo(peerPort, tcp_flag::psh) >= 1, "and onto the wire");
}

void testARefusedConnectIsNamed() {
    std::printf("refused\n");
    Board board;
    auto& client = board.client;
    (void)client.connect(IpAddr{peerIp}, peerPort);
    board.pump();
    board.peerRstToSyn();
    check(client.state() == Client::State::failed, "a RST to our SYN fails the connect");
    check(client.failure() == Client::Failure::connection,
          "the stack held a connection, so `connection`");
    check(client.reason() == TcpCloseReason::refused, "and reason() says `refused`");
    check(board.stackSlotsClaimed() == 0, "and the stack slot is given back");
}

void testAnUnansweredConnectTimesOut() {
    std::printf("connect timeout\n");
    Board board;
    auto& client = board.client;
    (void)client.connect(IpAddr{peerIp}, peerPort);
    board.pump();
    for(int i = 0; i < 6; ++i) { board.tick(std::chrono::seconds{1}); }
    check(client.state() == Client::State::failed, "nothing answered within connect_timeout");
    check(client.failure() == Client::Failure::connection, "as a `connection` failure");
    check(client.reason() == TcpCloseReason::connectTimeout, "with reason `connect_timeout`");
    check(board.stackSlotsClaimed() == 0, "and the stack slot is given back");
}

void testALinkLossFailsTheClientInAnyPhase() {
    std::printf("link loss\n");
    Board board;
    auto& client = board.client;
    (void)client.connect(IpAddr{peerIp}, peerPort);
    board.pump();
    board.synack();
    check(client.state() == Client::State::established, "precondition: established");

    board.link.stack.onLinkLost(FuzzClock::now());
    board.pump();
    check(client.state() == Client::State::failed, "a link loss fails the client");
    check(client.failure() == Client::Failure::connection,
          "a connection existed, so failure() is `connection`");
    check(client.reason() == TcpCloseReason::linkLost, "and reason() is `link_lost`");
    check(board.stackSlotsClaimed() == 0, "and nothing is held");

    // A fresh connect on the new link works: the failure is a state, not a
    // latch.
    board.link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());
    check(client.connect(IpAddr{peerIp}, peerPort), "connect() again after the loss");
    board.pump();
    check(client.state() == Client::State::connecting, "and it is connecting");
}

void testALinkLossWhileResolvingGivesTheLookupSlotBack() {
    std::printf("link loss while resolving\n");
    // The stack aborts an open connection on a link loss itself; a lookup in
    // flight is nobody's but this client's to drop. Left alone it would wait
    // for an answer from a resolver on a network that is gone, and the slot
    // - there are only a few - would be held for the whole retry budget.
    Board board;
    auto& client = board.client;
    (void)client.connect(name, peerPort);
    board.pump();
    check(client.state() == Client::State::resolving, "precondition: resolving");

    board.link.stack.onLinkLost(FuzzClock::now());
    board.pump();
    check(client.state() == Client::State::failed && client.failure() == Client::Failure::linkLost,
          "the loss fails the client with `link_lost`");

    // Every query slot is free again: as many fresh lookups start as there
    // are slots.
    std::vector<DnsLookup<Resolver>> all;
    all.reserve(FuzzTraits::dnsQueries);
    for(std::size_t i = 0; i < FuzzTraits::dnsQueries; ++i) {
        all.push_back(board.dns.lookup(name));
    }
    bool every = true;
    for(auto const& l : all) { every = every && static_cast<bool>(l); }
    check(every, "and the lookup slot it held is free again");
}

void testTheClientFinishesACloseThePeerStarted() {
    std::printf("peer close\n");
    Board board;
    auto& client = board.client;
    (void)client.connect(IpAddr{peerIp}, peerPort);
    board.pump();
    board.synack(9000);

    board.peerFin(9001);
    check(board.framesTo(peerPort, tcp_flag::fin) >= 1,
          "the peer's FIN, with nothing unread, makes the client send its own");
    check(!client, "and the client is no longer truthy");
    board.peerAckOurFin(9002);
    check(client.state() == Client::State::closed,
          "once the peer acknowledges it, the client is closed");
    check(client.reason() == TcpCloseReason::peerFin, "and the close reason is the peer's FIN");
    check(board.stackSlotsClaimed() == 0, "and the stack slot is given back");
}

void testConnectByNameResolvesFirst() {
    std::printf("connect by name\n");
    Board board;
    auto& client = board.client;
    check(client.connect(name, peerPort), "connect(name) starts");
    board.pump();
    check(client.state() == Client::State::resolving, "the client is resolving");
    check(board.questionOnWire().present, "a DNS question went out");
    check(!board.ourSyn().has_value(), "and no SYN yet");

    board.dnsAnswer(peerIp);
    check(client.state() == Client::State::connecting, "the answer starts the connect");
    check(board.ourSyn().has_value(), "a SYN went out to the resolved address");
    board.synack();
    check(client.state() == Client::State::established, "and it establishes");
}

void testWantV6AsksForAnAaaaRecord() {
    std::printf("want_v6\n");
    Board board;
    check(board.client.connect(name, peerPort), "connect by name with the default asks");
    board.pump();
    check(board.questionOnWire().qtype == 1, "for an A record (RFC 1035: type 1)");
    Board board6;
    check(board6.client.connect(name, peerPort, {.wantV6 = true}), "with want_v6 it asks");
    board6.pump();
    check(board6.questionOnWire().qtype == 28, "for an AAAA record (RFC 3596: type 28)");
}

void testANameThatDoesNotResolveIsNamed() {
    std::printf("not resolved\n");
    Board board;
    auto& client = board.client;
    (void)client.connect(name, peerPort);
    board.pump();
    board.dnsAnswer(std::nullopt);
    check(client.state() == Client::State::failed, "NXDOMAIN fails the connect");
    check(client.failure() == Client::Failure::notResolved, "with the reason `not_resolved`");
    check(!board.ourSyn().has_value(), "and no SYN was ever sent");
}

// "The resolver cannot take another lookup now" is not "the name has no address": the first goes away by itself
// and is worth trying again in a moment, the second is an answer. They used to be one value.
void testALookupThatCannotStartIsNotANameWithoutAnAddress() {
    std::printf("resolver busy\n");
    Board board;
    // Occupy every lookup the resolver can run at once.
    std::vector<DnsLookup<Resolver>> held;
    held.reserve(FuzzTraits::dnsQueries);
    for(std::size_t i = 0; i < FuzzTraits::dnsQueries; ++i) {
        held.push_back(board.dns.lookup(name));
    }
    auto& client = board.client;
    check(!client.connect(name, peerPort),
          "with every lookup slot in use connect() reports it could not start");
    check(client.state() == Client::State::failed
            && client.failure() == Client::Failure::resolverBusy,
          "with the reason `resolverBusy`, not `notResolved`");
    check(describe(client.failure()) == "resolver busy", "which describes itself as such");

    // A slot comes free: the same connect starts.
    held.pop_back();
    check(client.connect(name, peerPort) && client.state() == Client::State::resolving,
          "once a lookup slot is free the same connect starts");

    // A name that cannot be a name is an answer, whatever the resolver is doing.
    Board other;
    check(!other.client.connect("two..dots.example", peerPort)
            && other.client.failure() == Client::Failure::notResolved,
          "a name that cannot be encoded is `notResolved`");
}

void testConnectWithoutASlotSaysSo() {
    std::printf("no slot\n");
    Board board;
    // Occupy every connection the stack has.
    std::vector<typename HostEth::TcpStream> held;
    held.reserve(FuzzTraits::tcpConnections);
    for(std::size_t i = 0; i < FuzzTraits::tcpConnections; ++i) {
        held.push_back(
          board.link.stack.connectTcp(IpAddr{peerIp}, static_cast<std::uint16_t>(8000 + i)));
    }
    auto& client = board.client;
    check(!client.connect(IpAddr{peerIp}, peerPort), "connect() reports it could not start");
    check(client.state() == Client::State::failed && client.failure() == Client::Failure::noSlot,
          "with the reason `no_slot`");
}

// An open with no address of ours to leave from is refused before it costs a connection (Tcp::connect: RFC 1122
// section 3.2.1.3, a datagram leaves from one of the host's own addresses) - no IPv4 lease, the link-local address
// under its test. It was reported as `noSlot`, "out of TCP connections", with every connection free: the client
// names it, and an application can tell "wait for the address" from "close something first".
void testConnectWithoutAnAddressSaysSo() {
    std::printf("no address\n");
    for(bool const overIpv6 : {false, true}) {
        Board             board;
        IpAddr const      to = overIpv6 ? IpAddr{Ipv6Address{"fe80::2"}} : IpAddr{peerIp};
        std::string const family{overIpv6 ? "IPv6" : "IPv4"};
        auto&             host   = board.link.stack.host;
        Ipv4Address const ourIp4 = host.ip;
        Ipv6Address const ourIp6 = host.v6LinkLocal;
        if(overIpv6) {
            host.v6LinkLocal = Ipv6Address{};
        } else {
            host.ip = Ipv4Address{};
        }
        auto& client = board.client;
        check(!client.connect(to, peerPort), family + ": connect() reports it could not start");
        check(client.state() == Client::State::failed
                && client.failure() == Client::Failure::noAddress,
              family + ": with the reason `no_address`");
        check(describe(client.failure()) == "no address to connect from",
              family + ": described as that");
        check(board.stackSlotsClaimed() == 0 && !board.ourSyn().has_value(),
              family + ": no connection taken, no SYN");

        host.ip          = ourIp4;
        host.v6LinkLocal = ourIp6;
        check(client.connect(to, peerPort) && client.state() == Client::State::connecting,
              family + ": with the address back, the same connect starts");
    }
}

void testResetReturnsToIdle() {
    std::printf("reset\n");
    Board board;
    auto& client = board.client;
    (void)client.connect(IpAddr{peerIp}, peerPort);
    board.pump();
    board.synack();
    client.reset();
    check(client.state() == Client::State::idle, "reset() returns the client to idle");
    check(board.stackSlotsClaimed() == 0, "and hands the connection back");
}

}   // namespace

int main() {
    // The whole suite, once for each place in the sequence space the peer may be (TcpTestHelpers.hpp).
    KvasirTcpTest::forEachPeerShift([] {
        testConnectByAddressEstablishesAndCarriesData();
        testARefusedConnectIsNamed();
        testAnUnansweredConnectTimesOut();
        testALinkLossFailsTheClientInAnyPhase();
        testALinkLossWhileResolvingGivesTheLookupSlotBack();
        testTheClientFinishesACloseThePeerStarted();
        testConnectByNameResolvesFirst();
        testWantV6AsksForAnAaaaRecord();
        testANameThatDoesNotResolveIsNamed();
        testALookupThatCannotStartIsNotANameWithoutAnAddress();
        testConnectWithoutASlotSaysSo();
        testConnectWithoutAnAddressSaysSo();
        testResetReturnsToIdle();
    });

    std::printf("\n%d checks, %d failures\n", checks, failures);
    return failures == 0 ? 0 : 1;
}

// UdpClient - the outbound datagram half an application (and two library
// components, SNTP and slook's transport) used to assemble by hand: resolve
// the name, hold the lookup slot, open an ephemeral socket, notice a link
// loss in any phase. TcpClient's shape, so the tests mirror test_tcp_client's
// where the phases coincide - and stop where UDP genuinely differs: there is
// no handshake, so `ready` promises a socket and an address, never a peer.

#include "TcpTestHelpers.hpp"
#include "kvasir/Net/UdpClient.hpp"

#include <algorithm>
#include <array>
#include <cstdio>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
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
MacAddress const  serverMac{"02:00:00:00:00:aa"};
MacAddress const  ourMac{"02:00:00:00:00:01"};

constexpr std::uint16_t peerPort = 9999;
constexpr char const*   name     = "collector.example";

// Everything UdpClient asks an Eth for: a clock, traits, and the stack.
struct HostEth {
    using Clock  = FuzzClock;
    using Stack  = ::Stack;
    using Traits = FuzzTraits;

    Stack& stack;
};

using Resolver = DnsClient<Stack, FuzzClock, FuzzTraits>;
using Client   = UdpClient<HostEth>;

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
    Client            client{eth, dns};

    Board(Board const&)            = delete;
    Board& operator=(Board const&) = delete;

    Board() {
        FuzzClock::reset();
        link.keepFrames        = true;
        link.stack.host.secret = NetFuzz::testKey(0x52);
        link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());
        link.stack.arp.insert(serverIp, serverMac, FuzzClock::now());
        dns.setServer(IpAddr{serverIp});
        dns.start();
    }

    void pump() {
        dns.service(NetFuzz::tick());
        client.service(NetFuzz::tick());
    }

    // The last UDP datagram we sent to `port`, payload only.
    std::optional<std::vector<std::byte>> datagramTo(std::uint16_t port) {
        std::optional<std::vector<std::byte>> found;
        for(auto const& frame : link.frames) {
            if(frame.size() < 14 + 20 + 8) { continue; }
            std::span<std::byte const> const view{frame};
            if(loadBigEndian<std::uint16_t>(view, 12) != 0x0800) { continue; }
            if(std::to_integer<unsigned>(frame[14 + 9]) != 17) { continue; }
            auto const dport = loadBigEndian<std::uint16_t>(view, 14 + 20 + 2);
            if(dport != port) { continue; }
            found.emplace(frame.begin() + 14 + 20 + 8, frame.end());
        }
        return found;
    }

    // The DNS question on the wire, so the fake server can answer it.
    struct Question {
        bool          present{false};
        std::uint16_t clientPort{0};
        std::uint16_t id{0};
        std::uint16_t qtype{0};   // RFC 1035 §3.2.2: 1 = A, 28 = AAAA
    };

    Question questionOnWire() {
        Question q{};
        for(auto const& frame : link.frames) {
            if(frame.size() < 14 + 20 + 8 + 12) { continue; }
            std::span<std::byte const> const view{frame};
            if(std::to_integer<unsigned>(frame[14 + 9]) != 17) { continue; }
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
        frame[14 + 9] = static_cast<std::byte>(17);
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

std::vector<std::byte> payloadBytes(std::string_view text) {
    std::vector<std::byte> out(text.size());
    std::ranges::transform(text, out.begin(), [](char c) { return static_cast<std::byte>(c); });
    return out;
}

// ---------------------------------------------------------------------------

void testOpenByAddressIsReadyAndSends() {
    Board board;
    auto& client = board.client;
    check(client.state() == Client::State::idle, "idle to begin with");
    check(client.send(std::string_view{"x"}) == SendResult::notOpen, "send before open: not_open");

    check(client.open(IpAddr{peerIp}, peerPort), "open by address");
    check(client.state() == Client::State::ready, "ready immediately - no handshake to wait for");

    auto const data = payloadBytes("hello");
    check(client.send(std::span<std::byte const>{data}) == SendResult::queued,
          "a datagram is queued");
    auto const seen = board.datagramTo(peerPort);
    check(seen.has_value(), "and reaches the wire");
    check(seen && seen->size() == data.size() && std::ranges::equal(*seen, data), "intact");
}

void testOpenByNameResolvesFirst() {
    Board board;
    auto& client = board.client;

    check(client.open(name, peerPort), "open by name starts");
    check(client.state() == Client::State::resolving, "resolving until the server answers");
    check(client.send(std::string_view{"x"}) == SendResult::notOpen,
          "send while resolving: not_open");

    board.dnsAnswer(peerIp);
    check(client.state() == Client::State::ready, "the answer makes it ready");
    check(client.destination() == IpAddr{peerIp}, "at the resolved address");

    auto const data = payloadBytes("after-resolve");
    check(ok(client.send(std::span<std::byte const>{data})), "and a datagram goes out");
    check(board.datagramTo(peerPort).has_value(), "onto the wire");
}

void testANameThatDoesNotResolveIsNamed() {
    Board board;
    auto& client = board.client;
    check(client.open(name, peerPort), "open by name starts");
    board.dnsAnswer(std::nullopt);
    check(client.state() == Client::State::failed, "NXDOMAIN fails the client");
    check(client.failure() == Client::Failure::notResolved, "with the reason `not_resolved`");
}

// As for TcpClient: a lookup that could not start for want of a free query is `resolverBusy`, not an answer.
void testALookupThatCannotStartIsNotANameWithoutAnAddress() {
    Board                            board;
    std::vector<DnsLookup<Resolver>> held;
    held.reserve(FuzzTraits::dnsQueries);
    for(std::size_t i = 0; i < FuzzTraits::dnsQueries; ++i) {
        held.push_back(board.dns.lookup(name));
    }
    auto& client = board.client;
    check(!client.open(name, peerPort) && client.failure() == Client::Failure::resolverBusy,
          "with every lookup slot in use, open by name fails as `resolverBusy`");
    held.pop_back();
    check(client.open(name, peerPort) && client.state() == Client::State::resolving,
          "and starts once a slot is free");
    Board other;
    check(!other.client.open("two..dots.example", peerPort)
            && other.client.failure() == Client::Failure::notResolved,
          "a name that cannot be encoded is `notResolved`");
}

void testWantV6AsksForAnAaaaRecord() {
    Board board;
    auto& client = board.client;
    check(client.open(name, peerPort), "open by name with the default asks");
    check(board.questionOnWire().qtype == 1, "for an A record (RFC 1035: type 1)");
    Board board6;
    check(board6.client.open(name, peerPort, {.wantV6 = true}), "open with want_v6 asks");
    check(board6.questionOnWire().qtype == 28, "for an AAAA record (RFC 3596: type 28)");
}

void testALinkLossFailsTheClientAndFreesTheLookup() {
    Board board;
    auto& client = board.client;
    check(client.open(name, peerPort), "open by name starts");
    // One pass first: LinkEpoch's first ask primes and reports nothing, by
    // design - so a client that never ran before the loss would miss it.
    board.pump();

    board.link.stack.onLinkLost(FuzzClock::now());
    board.pump();
    check(client.state() == Client::State::failed, "a link loss fails the client");
    check(client.failure() == Client::Failure::linkLost, "with the reason `link_lost`");

    // The slot must be free again: there are only a few, and a client
    // waiting on a resolver from a network that is gone used to wedge one
    // for ever (the leak HostServices::reset() exists for).
    std::vector<DnsLookup<Resolver>> all;
    for(int i = 0; i < 16; ++i) {
        auto one = board.dns.lookup(name);
        if(!one) { break; }
        all.push_back(std::move(one));
    }
    check(!all.empty(), "the lookup slot came back");
}

void testResetGivesEverythingBackAndReopens() {
    Board board;
    auto& client = board.client;
    check(client.open(IpAddr{peerIp}, peerPort), "open by address");
    client.reset();
    check(client.state() == Client::State::idle, "reset returns to idle");
    check(!ok(client.send(std::string_view{"x"})), "and send does nothing again");
    check(client.open(IpAddr{peerIp}, peerPort), "and open works again");
}

}   // namespace

int main() {
    std::printf("UdpClient tests\n");
    testOpenByAddressIsReadyAndSends();
    testOpenByNameResolvesFirst();
    testANameThatDoesNotResolveIsNamed();
    testALookupThatCannotStartIsNotANameWithoutAnAddress();
    testWantV6AsksForAnAaaaRecord();
    testALinkLossFailsTheClientAndFreesTheLookup();
    testResetGivesEverythingBackAndReopens();
    std::printf("%d checks\n", checks);
    if(failures != 0) {
        std::printf("FAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("all checks passed\n");
    return 0;
}

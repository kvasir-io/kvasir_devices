// TCP when the IPv4 address it was opened on goes away under it.
//
//   * RFC 2131 section 4.4.5: on a DHCPNAK, or when the lease expires, the client "MUST ... stop using the network
//     address" - Dhcp.hpp sets the host's address to 0.0.0.0 there;
//   * RFC 1122 section 4.2.3.7: every segment of a connection leaves from the connection's own address.
//
// So a connection opened on that address cannot go on: it ends at once, tells the application why (addressLost),
// is counted, and sends nothing - not from 0.0.0.0, and not from another address the host holds by then. A
// connection over IPv6 is not touched: its address is another one. Nor is a handshake still in the listen backlog
// left to send its SYN-ACK again from the address that went.
//
// And the same for an IPv6 address that becomes invalid (RFC 4862 section 5.5.4: "An invalid address MUST NOT be
// used as a source address in outgoing communications"), here a SLAAC address whose valid lifetime ends - while a
// deprecated one keeps its connections ("A deprecated address SHOULD continue to be used as a source address in
// existing communications", same section). The DHCPv6 address's cases are in test_dhcpv6_client.
//
// And no connection is opened while there is no address of its family to open it from (RFC 1122 section 3.2.1.3:
// a datagram leaves from one of the host's own addresses).

#include "TcpLossBoard.hpp"

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <span>
#include <string>
#include <vector>

using namespace Kvasir::Net;
using namespace KvasirTcpTest;
using namespace std::chrono_literals;

namespace {

int failures = 0;
int checks   = 0;

void check(bool               ok,
           std::string const& what) {
    ++checks;
    std::printf("  %-104s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

struct Small : NetFuzz::FuzzSizing {
    static constexpr TcpSizing    tcp{.connections = 4,
                                      .listeners   = 2,
                                      .rxBytes     = 4096,
                                      .txBytes     = 4096,
                                      .oooBlocks   = 4};
    static constexpr PacketSizing packets{.count = 32, .largeSlots = 2};
};

using Board = LossBoard<Small>;

// `to` is the address the host has afterwards: 0.0.0.0 (a NAK, an expired lease) or another lease.
void testTheConnectionEnds(Ipv4Address to,
                           char const* what) {
    std::printf("the address goes: %s\n", what);
    Board board;
    auto* c = board.accepted();
    if(c == nullptr) {
        check(false, "precondition: the peer's connection is accepted");
        return;
    }
    // The application's handle: what keeps the slot - and the reason it ended - until the application has looked.
    auto stream = board.stack.accept(listening);
    check(static_cast<bool>(stream), "precondition: the application holds the connection");
    // Data of ours in flight and more queued: what would go out again, from the address that is gone.
    (void)board.measured(c);
    board.send(c, segments(3));
    board.sent.clear();

    auto const before   = board.stats().tcpAddressLost;
    board.stack.host.ip = to;   // what Dhcp.hpp does on the NAK, or what the next lease brings
    board.run(5s);

    if(!peerOverIpv6) {
        check(c->state == TcpState::closed && c->aborted(),
              "a connection opened on the address ends, and the application is told");
        check(c->reason() == TcpCloseReason::addressLost, "as the address having gone");
        check(board.stats().tcpAddressLost == before + 1, "and it is counted");
        check(board.sent.empty(),
              "nothing more of it goes out, for five seconds of retransmission timers");
    } else {
        check(c->state == TcpState::established && board.stats().tcpAddressLost == before,
              "a connection over IPv6 is not touched");
    }
}

// A peer's SYN, answered and not yet acknowledged: the handshake waits in the backlog, its SYN-ACK retransmitted
// on its timer - from the address that went, and a reset at the end of the retries.
// `due`: the address goes in the very pass the SYN-ACK's retransmission is due - the address is looked at first,
// or the retransmission leaves from the address that went.
void testAHandshakeOnTheAddressIsDropped(Ipv4Address to,
                                         char const* what,
                                         bool        due = false) {
    std::printf("a handshake in the backlog when the address goes: %s%s\n",
                what,
                due ? ", in the pass its SYN-ACK is due again" : "");
    Board board;
    auto  syn
      = segmentWithOptions(peerPort, listening, 1000, 0, tcp_flag::syn, 65535, mssOption(segment_));
    deliver(board.stack, syn);
    board.run(10ms);
    auto const* half = findHalfOpen(board.stack, peerPort, listening);
    check(half != nullptr && !board.sent.empty(),
          "precondition: the SYN is answered, the handshake waits for its third leg");
    if(half == nullptr) { return; }
    if(due) {
        while(FuzzClock::now() + 1ms < half->rtoDeadline) { board.run(1ms); }
    }
    board.sent.clear();
    auto const before   = board.stats().tcpAddressLost;
    board.stack.host.ip = to;
    board.run(5s);
    if(!peerOverIpv6) {
        check(findHalfOpen(board.stack, peerPort, listening) == nullptr,
              "a handshake on the address is dropped");
        check(board.stats().tcpAddressLost == before + 1, "counted with the connections");
        check(board.sent.empty(), "and no SYN-ACK of it goes out again");
    } else {
        check(findHalfOpen(board.stack, peerPort, listening) != nullptr && !board.sent.empty()
                && board.stats().tcpAddressLost == before,
              "a handshake over IPv6 is not touched, and still answered");
    }
}

// An open while the host has no address to open it from: over IPv4 before the first lease or after a NAK or an
// expired one (0.0.0.0), over IPv6 while the link-local address is under its test after a link change (::, what
// Slaac::restart leaves) - and the peer is a link-local one. The connection took 0.0.0.0 or :: as its own address
// and kept it: its SYN left from there, and whatever address came later was not the connection's. Refused at the
// open, before it costs a connection; the open after the address is back goes.
void testAnOpenWithNoAddressToLeaveFromIsRefused() {
    std::printf("an open with no address of ours to leave from\n");
    Board board;
    auto& host = board.stack.host;
    if(peerOverIpv6) {
        host.v6LinkLocal = Ipv6Address{};
    } else {
        host.ip = Ipv4Address{};
    }
    board.sent.clear();
    auto const open = [&board] {
        std::size_t count = 0;
        for(auto const& connection : board.stack.tcp.conns) {
            if(connection.state != TcpState::closed) { ++count; }
        }
        return count;
    };
    auto const* refused = board.stack.tcp.connect(inFamily(peerIp), peerPort, FuzzClock::now());
    check(refused == nullptr && open() == 0,
          "no address of the family: the open is refused, no connection taken");
    check(board.sent.empty(), "and no SYN goes out");

    meet(board.stack);
    host.ip           = ourIp;
    auto const* again = board.stack.tcp.connect(inFamily(peerIp), peerPort, FuzzClock::now());
    check(again != nullptr && again->localIp() == inFamily(ourIp) && board.sent.size() == 1
            && board.sent.front().flags == tcp_flag::syn,
          "the address back: the open goes, from it");
}

// ---- over IPv6: a SLAAC address that is deprecated, and then invalid ----------------------------------------

Ipv6Address const v6Prefix{"2001:db8:1:2::"};
Ipv6Address const v6Ours{"2001:db8:1:2::50"};
Ipv6Address const v6Peer{"2001:db8:1:2::60"};
MacAddress const  v6PeerMac{"02:00:00:00:00:62"};

// A segment from the peer to our SLAAC address, checksummed, through the TCP engine (as deliver(), with these
// addresses).
template<typename Stack>
void deliverV6(Stack&                  stack,
               std::vector<std::byte>& seg) {
    storeBigEndian<std::uint16_t>(seg, 16, 0);
    storeBigEndian<std::uint16_t>(seg,
                                  16,
                                  l4ChecksumIp(IpAddr{v6Peer},
                                               IpAddr{v6Ours},
                                               std::to_underlying(IpProto::tcp),
                                               std::span<std::byte const>{seg}));
    stack.tcp.onSegment(L4In{IpAddr{v6Peer},
                             IpAddr{v6Ours},
                             std::to_underlying(IpProto::tcp),
                             std::span<std::byte>{seg}},
                        FuzzClock::now());
}

// The peer: acknowledges all that reached it, a keepalive probe too, a millisecond at a time - and answers the
// stack's questions for its address (the board's responder, told where the test meets it).
struct V6Peer {
    Board&        board;
    std::size_t   seen{0};
    std::uint32_t acks{0};

    void run(std::chrono::milliseconds time) {
        for(auto left = time; left.count() > 0; left -= 1ms) {
            board.neighbors.answer(board.stack);
            FuzzClock::advance(1ms);
            board.stack.serviceFast(FuzzClock::now());
            board.stack.serviceSlow(FuzzClock::now());
            bool any = false;
            for(; seen < board.sent.size(); ++seen) {
                auto const& sent = board.sent[seen];
                if((sent.flags & tcp_flag::rst) != 0) { continue; }
                std::uint32_t const end
                  = sent.seq + static_cast<std::uint32_t>(sent.payload)
                  + ((sent.flags & (tcp_flag::syn | tcp_flag::fin)) != 0 ? 1U : 0U);
                if(static_cast<std::int32_t>(end - acks) > 0) { acks = end; }
                any = true;
            }
            if(any) {
                auto ack = segment(peerPort, listening, 1001, acks, tcp_flag::ack, 65535);
                deliverV6(board.stack, ack);
            }
        }
    }
};

void testAConnectionOnAnInvalidSlaacAddressEnds() {
    std::printf("over IPv6: a SLAAC address deprecated, then invalid\n");
    Board board;
    auto& host = board.stack.host;
    // What SLAAC holds after a router advertised the prefix with a preferred lifetime of 20 s and a valid one of
    // 30 s (RFC 4862 section 5.5.3 d); its own timers take it from here.
    auto const at = hostTime(FuzzClock::now());
    (void)host.setV6Address(v6Ours, v6Prefix, at + 30s, at + 20s);
    (void)host.addOnlinkPrefix(v6Prefix, decltype(board.stack.host)::infiniteLifetime);
    board.stack.ndp.insert(v6Peer, v6PeerMac, FuzzClock::now());
    board.neighbors.answerFor(IpAddr{v6Peer}, v6PeerMac);

    auto syn
      = segmentWithOptions(peerPort, listening, 1000, 0, tcp_flag::syn, 65535, mssOption(segment_));
    deliverV6(board.stack, syn);
    auto const* half
      = board.stack.tcp.backlog.find(IpAddr{v6Ours}, listening, IpAddr{v6Peer}, peerPort);
    if(half == nullptr) {
        check(false, "precondition: the SYN to the SLAAC address is answered");
        return;
    }
    auto third = segment(peerPort, listening, 1001, (half->iss + 1U).value(), tcp_flag::ack, 65535);
    deliverV6(board.stack, third);
    auto stream = board.stack.accept(listening);
    check(stream.established(), "precondition: a connection on the SLAAC address");
    V6Peer peer{board,
                board.sent.size(),
                (stream ? findConn(board.stack, peerPort, listening)->sndNxt.value() : 0U)};
    std::vector<std::byte> const data(segments(2), std::byte{0x61});

    // Deprecated: no source for anything new, still ours - and the connection on it goes on.
    peer.run(22s);
    check(host.ownsV6(v6Ours)
            && std::ranges::any_of(
              host.v6Addresses,
              [](auto const& entry) { return entry.address == v6Ours && entry.deprecated; }),
          "precondition: past its preferred lifetime the address is deprecated, and still ours");
    auto const sentBefore = board.sent.size();
    (void)stream.send(std::span<std::byte const>{data});
    peer.run(1s);
    check(stream.established() && board.sent.size() > sentBefore
            && board.stats().tcpAddressLost == 0,
          "a deprecated address keeps its connection, which still sends");

    // Invalid: its valid lifetime is over.
    peer.run(8s);
    check(!host.isOurUnicast(IpAddr{v6Ours}),
          "precondition: past its valid lifetime the address is ours no longer");
    board.sent.clear();
    peer.seen = 0;
    (void)stream.send(std::span<std::byte const>{data});
    peer.run(5s);
    check(stream.aborted() && stream.reason() == TcpCloseReason::addressLost,
          "a connection on an invalid address ends, and the application is told");
    check(board.stats().tcpAddressLost == 1, "it is counted");
    check(board.sent.empty(),
          "and nothing of it leaves from the address any more (" + std::to_string(board.sent.size())
            + " segments did)");
}

// A handshake on the SLAAC address when it becomes invalid: no SYN-ACK of it leaves from there again.
void testAHandshakeOnAnInvalidSlaacAddressIsDropped() {
    std::printf("over IPv6: a handshake on a SLAAC address that becomes invalid\n");
    Board      board;
    auto&      host = board.stack.host;
    auto const at   = hostTime(FuzzClock::now());
    (void)host.setV6Address(v6Ours, v6Prefix, at + 2s, at + 2s);
    (void)host.addOnlinkPrefix(v6Prefix, decltype(board.stack.host)::infiniteLifetime);
    board.stack.ndp.insert(v6Peer, v6PeerMac, FuzzClock::now());
    // The peer is there and answers the stack's questions for its address: what does not leave stays home
    // because of the address, not because the peer was given up.
    board.neighbors.answerFor(IpAddr{v6Peer}, v6PeerMac);
    auto syn
      = segmentWithOptions(peerPort, listening, 1000, 0, tcp_flag::syn, 65535, mssOption(segment_));
    deliverV6(board.stack, syn);
    check(board.stack.tcp.backlog.find(IpAddr{v6Ours}, listening, IpAddr{v6Peer}, peerPort)
            != nullptr,
          "precondition: the SYN is answered");
    // The peer sends no third leg.
    auto const silent = [&](std::chrono::milliseconds time) {
        for(auto left = time; left.count() > 0; left -= 1ms) {
            board.neighbors.answer(board.stack);
            FuzzClock::advance(1ms);
            board.stack.serviceFast(FuzzClock::now());
            board.stack.serviceSlow(FuzzClock::now());
        }
    };
    silent(2100ms);
    check(!host.isOurUnicast(IpAddr{v6Ours}), "precondition: the address is ours no longer");
    board.sent.clear();
    silent(8s);
    check(board.stack.tcp.backlog.find(IpAddr{v6Ours}, listening, IpAddr{v6Peer}, peerPort)
              == nullptr
            && board.stats().tcpAddressLost == 1,
          "the handshake is dropped and counted");
    check(board.sent.empty() && board.stats().neighborUnreachable == 0,
          "and no SYN-ACK of it leaves from the address again - with the peer still there");
}

}   // namespace

int main() {
    std::printf("TCP when its IPv4 address goes\n");
    forEachPeerShiftAndFamily([] {
        testTheConnectionEnds(Ipv4Address{}, "0.0.0.0, a NAK or an expired lease");
        testTheConnectionEnds(Ipv4Address{"192.0.2.77"}, "another lease");
        testAHandshakeOnTheAddressIsDropped(Ipv4Address{}, "0.0.0.0");
        testAHandshakeOnTheAddressIsDropped(Ipv4Address{"192.0.2.77"}, "another lease");
        testAHandshakeOnTheAddressIsDropped(Ipv4Address{"192.0.2.77"}, "another lease", true);
        testAnOpenWithNoAddressToLeaveFromIsRefused();
    });
    std::printf("\nTCP when its IPv6 address becomes invalid\n");
    forEachPeerShift([] {
        testAConnectionOnAnInvalidSlaacAddressEnds();
        testAHandshakeOnAnInvalidSlaacAddressIsDropped();
    });

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

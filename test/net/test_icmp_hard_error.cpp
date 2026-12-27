// An ICMP error that says nobody will ever answer ends an open at once (Icmp.hpp, onHardErrorReport; Tcp::onHardError).
//
// The codes: RFC 1122 section 4.2.3.9 / RFC 9293 section 3.9.2.2, "hard errors ... Destination Unreachable -- codes 2-4"
// (4 is the path MTU's); for IPv6 RFC 4443 section 3.1 codes 1 (prohibited) and 4 (port). The soft ones - 0, 1, 5 and 0,
// 3 - "MUST NOT abort the connection" (MUST-56). What such an error may NOT do is RFC 5927's: end an established
// connection (section 5.2), or be believed without the sequence number it quotes (section 4.1).
//
// Real frames through the receive path, both families.

#include "TcpLossBoard.hpp"

#include <algorithm>
#include <cstdint>
#include <cstdio>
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
    std::printf("  %-96s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

struct Plain : NetFuzz::FuzzSizing {};

using Board = LossBoard<Plain>;
using Bytes = std::vector<std::byte>;

void append(Bytes&        out,
            IpAddr const& address) {
    if(address.isV6()) {
        auto const v6 = address.v6();
        out.insert(out.end(), v6.bytes.begin(), v6.bytes.end());
    } else {
        auto const v4 = address.v4();
        out.insert(out.end(), v4.octets.begin(), v4.octets.end());
    }
}

// An IP header without options in front of `payload` octets.
Bytes ipHeader(IpAddr const& from,
               IpAddr const& to,
               std::uint8_t  protocol,
               std::size_t   payload) {
    Bytes out;
    if(from.isV6()) {
        out.resize(8, std::byte{0});
        out[0] = std::byte{0x60};
        storeBigEndian<std::uint16_t>(out, 4, static_cast<std::uint16_t>(payload));
        out[6] = std::byte{protocol};
        out[7] = std::byte{64};
        append(out, from);
        append(out, to);
        return out;
    }
    out.resize(12, std::byte{0});
    out[0] = std::byte{0x45};
    storeBigEndian<std::uint16_t>(out, 2, static_cast<std::uint16_t>(20 + payload));
    out[8] = std::byte{64};
    out[9] = std::byte{protocol};
    append(out, from);
    append(out, to);
    storeBigEndian<std::uint16_t>(out, 10, ipChecksum(std::span<std::byte const>{out}));
    return out;
}

struct Error {
    std::uint8_t  code{};
    std::uint32_t seq{};         // the sequence number it quotes
    std::uint8_t  protocol{6};   // the protocol it quotes
    std::size_t   quoted{8};     // octets of the transport header
    bool          ours{true};    // it quotes a datagram of ours
    std::uint8_t  type{};        // 0: Destination Unreachable of the family
};

// The peer reports `error` about our segment from `localPort` to its port 9000.
void report(Board&        board,
            std::uint16_t localPort,
            Error const&  error) {
    IpAddr const us   = inFamily(ourIp);
    IpAddr const peer = inFamily(peerIp);
    bool const   v6   = us.isV6();
    Bytes        transport(8, std::byte{0});
    storeBigEndian<std::uint16_t>(transport, 0, localPort);
    storeBigEndian<std::uint16_t>(transport, 2, 9000);
    storeBigEndian<std::uint32_t>(transport, 4, error.seq);
    transport.resize(error.quoted);
    Bytes message(8, std::byte{0});
    message[0] = std::byte{error.type != 0 ? error.type : static_cast<std::uint8_t>(v6 ? 1 : 3)};
    message[1] = std::byte{error.code};
    auto const quote
      = ipHeader(error.ours ? us : inFamily(Ipv4Address{"192.0.2.99"}), peer, error.protocol, 20);
    message.insert(message.end(), quote.begin(), quote.end());
    message.insert(message.end(), transport.begin(), transport.end());
    std::span<std::byte const> const view{message};
    storeBigEndian<std::uint16_t>(message,
                                  2,
                                  v6 ? l4ChecksumV6(peer.v6(), us.v6(), 58, view)
                                     : ipChecksum(view));

    Bytes frame(14, std::byte{0});
    std::ranges::copy(board.stack.host.mac.octets, frame.begin());
    std::ranges::copy(peerMac.octets, frame.begin() + 6);
    storeBigEndian<std::uint16_t>(frame, 12, v6 ? 0x86dd : 0x0800);
    auto const header = ipHeader(peer, us, v6 ? 58 : 1, message.size());
    frame.insert(frame.end(), header.begin(), header.end());
    frame.insert(frame.end(), message.begin(), message.end());
    board.stack.onFrame(std::span<std::byte>{frame}, FuzzClock::now());
}

[[nodiscard]] auto* opening(Board& board) {
    auto* c = board.stack.tcp.connect(inFamily(peerIp), 9000, FuzzClock::now());
    check(c != nullptr && c->state == TcpState::synSent, "precondition: an open in SYN-SENT");
    return c;
}

void testAHardErrorEndsAnOpen() {
    std::printf("an open\n");
    bool const v6 = peerOverIpv6;
    for(std::uint8_t const code :
        v6 ? std::vector<std::uint8_t>{1, 4} : std::vector<std::uint8_t>{2, 3})
    {
        Board board;
        auto* c = opening(board);
        report(board, c->localPort, {.code = code, .seq = c->iss.value()});
        check(c->state == TcpState::closed && c->aborted()
                && c->closeReason == TcpCloseReason::refused,
              "code " + std::to_string(code) + " ends it, as refused");
        check(board.stats().icmpErrorsIgnored == 0, "and is no ignored error");
    }
}

void testASoftErrorDoesNot() {
    std::printf("a soft error (MUST-56)\n");
    bool const v6 = peerOverIpv6;
    for(std::uint8_t const code :
        v6 ? std::vector<std::uint8_t>{0, 3} : std::vector<std::uint8_t>{0, 1, 5})
    {
        Board board;
        auto* c = opening(board);
        report(board, c->localPort, {.code = code, .seq = c->iss.value()});
        check(c->state == TcpState::synSent, "code " + std::to_string(code) + " leaves it");
    }
    Board board;
    auto* c = opening(board);
    report(board,
           c->localPort,
           {.code = static_cast<std::uint8_t>(v6 ? 4 : 3),
            .seq  = c->iss.value(),
            .type = v6 ? std::uint8_t{4} : std::uint8_t{12}});
    check(c->state == TcpState::synSent, "nor does another type with such a code");
}

void testWhatIsNotBelieved() {
    std::printf("what is not believed (RFC 5927)\n");
    std::uint8_t const hard = peerOverIpv6 ? 4 : 3;
    Board              board;
    auto*              c   = opening(board);
    auto const         seq = c->iss.value();
    report(board, c->localPort, {.code = hard, .seq = seq + 1});
    check(c->state == TcpState::synSent && board.stats().icmpErrorsIgnored == 1,
          "a sequence number that is not the SYN's: counted");
    report(board, static_cast<std::uint16_t>(c->localPort + 1), {.code = hard, .seq = seq});
    check(c->state == TcpState::synSent && board.stats().icmpErrorsIgnored == 2, "another port");
    report(board, c->localPort, {.code = hard, .seq = seq, .ours = false});
    check(c->state == TcpState::synSent && board.stats().icmpErrorsIgnored == 3,
          "a datagram of another host");
    report(board, c->localPort, {.code = hard, .seq = seq, .protocol = 17});
    check(c->state == TcpState::synSent && board.stats().icmpErrorsIgnored == 4,
          "another protocol");
    report(board, c->localPort, {.code = hard, .seq = seq, .quoted = 6});
    check(c->state == TcpState::synSent, "a quote without the sequence number");
    report(board, c->localPort, {.code = hard, .seq = seq});
    check(c->state == TcpState::closed, "and the right one after all of them");
}

void testAnEstablishedConnectionIsNotTouched() {
    std::printf("an established connection (RFC 5927 section 5.2)\n");
    Board      board;
    auto*      c      = opening(board);
    auto       synack = segmentWithOptions(9000,
                                           c->localPort,
                                           1000,
                                           c->iss.value() + 1,
                                           static_cast<std::uint8_t>(tcp_flag::syn | tcp_flag::ack),
                                           65535,
                                           mssOption(300));
    auto const seq    = c->iss.value();
    deliver(board.stack, synack);
    check(c->state == TcpState::established, "precondition: established");
    report(board,
           c->localPort,
           {.code = static_cast<std::uint8_t>(peerOverIpv6 ? 4 : 3), .seq = seq});
    report(board,
           c->localPort,
           {.code = static_cast<std::uint8_t>(peerOverIpv6 ? 4 : 3), .seq = c->sndNxt.value()});
    check(c->state == TcpState::established && board.stats().icmpErrorsIgnored == 2,
          "is as it was");
}

void testTheyAreBudgeted() {
    std::printf("the budget\n");
    Board board;
    auto* c = opening(board);
    for(int i = 0; i < 400; ++i) {
        report(
          board,
          c->localPort,
          {.code = static_cast<std::uint8_t>(peerOverIpv6 ? 4 : 3), .seq = c->iss.value() + 7});
    }
    report(board,
           c->localPort,
           {.code = static_cast<std::uint8_t>(peerOverIpv6 ? 4 : 3), .seq = c->iss.value()});
    check(c->state == TcpState::synSent && board.stats().icmpErrorsIgnored == 401,
          "behind four hundred guesses the right one is not looked at");
    board.run(1100ms);
    report(board,
           c->localPort,
           {.code = static_cast<std::uint8_t>(peerOverIpv6 ? 4 : 3), .seq = c->iss.value()});
    check(c->state == TcpState::closed, "and a second later it is");
}

}   // namespace

int main() {
    std::printf("hard ICMP errors\n");
    forEachPeerShiftAndFamily([] {
        testAHardErrorEndsAnOpen();
        testASoftErrorDoesNot();
        testWhatIsNotBelieved();
        testAnEstablishedConnectionIsNotTouched();
        testTheyAreBudgeted();
    });

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

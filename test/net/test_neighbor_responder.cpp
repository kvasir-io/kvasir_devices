// The test link's peer that answers (NeighborResponder, HostEnvironment.hpp) - test machinery, tested.
//
// With unreachability detection on, a neighbour a test made known is asked again once nothing has confirmed it for
// a while (RFC 4861 section 7.3.3; RFC 1122 section 2.3.2.1 for ARP), and given up when nobody answers. A long test
// whose peer is there names the peer's address to the link's responder instead of making the neighbour known
// again and again. What it must do: nothing unless asked to (a test of the give-up needs a peer that never
// answers); answer the stack's probe and its question to everybody, in either family, with an answer the stack
// takes; and answer nothing else - another address, the other family, a frame that does not reach the peer, or a
// frame that is no question.

#include "HostEnvironment.hpp"
#include "kvasir/Net/Address.hpp"
#include "kvasir/Net/Endian.hpp"
#include "kvasir/Net/Handles.hpp"
#include "kvasir/Net/IpAddr.hpp"
#include "kvasir/Net/NetStack.hpp"
#include "kvasir/Net/NetTraits.hpp"
#include "kvasir/Net/Udp.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <ranges>
#include <span>
#include <string>
#include <string_view>
#include <vector>

using namespace Kvasir::Net;
using namespace std::chrono_literals;
using NetFuzz::FuzzClock;

namespace {

int failures = 0;
int checks   = 0;

void check(bool               ok,
           std::string const& what) {
    ++checks;
    std::printf("  %-104s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

Ipv4Address const peerIp{"192.0.2.60"};
Ipv6Address const peerIp6{"fe80::2"};
MacAddress const  peerMac{"02:00:00:00:00:02"};
MacAddress const  elsewhere{"02:00:00:00:00:09"};

// The clock of a board starts one second in.
struct ClockStart {
    ClockStart() {
        FuzzClock::reset();
        FuzzClock::advance(1s);
    }
};

// A NullLink with a datagram socket: what sends a frame to a neighbour without TCP's acknowledgements confirming it.
struct Board {
    ClockStart                          start;
    NetFuzz::NullLink                   link;
    UdpSocket<NetFuzz::NullLink::Stack> socket{link.stack.openUdp(5000, PortClass::service)};

    Board() { link.keepFrames = true; }

    Board(Board const&)            = delete;
    Board& operator=(Board const&) = delete;

    void sendTo(IpAddr const& to) {
        std::array<std::byte, 8> const datagram{};
        (void)socket.sendTo(UdpEndpoint{to, 9}, std::span<std::byte const>{datagram});
    }

    void run(std::chrono::milliseconds time) {
        for(auto left = time; left.count() > 0; left -= 10ms) { link.tick(10ms); }
    }

    // What the cache holds for `address`, of either family.
    [[nodiscard]] std::optional<MacAddress> known(IpAddr const& address) const {
        if(address.isV4()) { return link.stack.arp.lookup(address.v4()); }
        return link.stack.ndp.lookup(address.v6());
    }

    [[nodiscard]] bool reachable(IpAddr const& address) const {
        if(address.isV4()) { return link.stack.arp.isReachable(address.v4(), FuzzClock::now()); }
        return link.stack.ndp.isReachable(address.v6(), FuzzClock::now());
    }

    // Known at `mac` and confirmed by nothing, as a test makes a neighbour known.
    void meet(IpAddr const&     address,
              MacAddress const& mac = peerMac) {
        if(address.isV4()) {
            link.stack.arp.insert(address.v4(), mac, FuzzClock::now());
        } else {
            link.stack.ndp.insert(address.v6(), mac, FuzzClock::now());
        }
    }

    [[nodiscard]] std::uint32_t unreachable() const {
        return link.stack.host.stats.neighborUnreachable;
    }

    // The last frame sent that is a question for `target`: an ARP request (RFC 826, operation 1 at octet 6, the
    // target protocol address at octet 24) or a Neighbor Solicitation (RFC 4861 section 4.3: type 135, the target
    // at octet 8 of the message).
    [[nodiscard]] std::vector<std::byte> questionFor(IpAddr const& target) const {
        for(auto const& kept : std::views::reverse(link.frames)) {
            auto const frame = std::span<std::byte const>{kept};
            if(frame.size() < 14 + 28) { continue; }
            auto const type = loadBigEndian<std::uint16_t>(frame, 12);
            if(target.isV4() && type == 0x0806 && loadBigEndian<std::uint16_t>(frame, 14 + 6) == 1
               && std::ranges::equal(frame.subspan(14 + 24, 4), target.v4().octets))
            {
                return kept;
            }
            if(target.isV6() && type == 0x86dd && frame.size() >= 14 + 40 + 24
               && frame[14 + 6] == std::byte{58} && frame[14 + 40] == std::byte{135}
               && std::ranges::equal(frame.subspan(14 + 40 + 8, 16), target.v6().bytes))
            {
                return kept;
            }
        }
        return {};
    }

    // Frames the stack sent the peer that answer a question of its: an ARP reply (operation 2) or a Neighbor
    // Advertisement (RFC 4861 section 4.4, type 136). An answer of the peer's that is itself a question - an ARP
    // request for the stack's address - draws one.
    [[nodiscard]] std::size_t answersToThePeer() const {
        std::size_t n = 0;
        for(auto const& kept : link.frames) {
            auto const frame = std::span<std::byte const>{kept};
            if(frame.size() < 14 + 28 || !std::ranges::equal(frame.first(6), peerMac.octets)) {
                continue;
            }
            auto const type = loadBigEndian<std::uint16_t>(frame, 12);
            if(type == 0x0806 && loadBigEndian<std::uint16_t>(frame, 14 + 6) == 2) { ++n; }
            if(type == 0x86dd && frame.size() >= 14 + 40 + 24 && frame[14 + 6] == std::byte{58}
               && frame[14 + 40] == std::byte{136})
            {
                ++n;
            }
        }
        return n;
    }
};

std::array<IpAddr, 2> const bothFamilies{IpAddr{peerIp}, IpAddr{peerIp6}};

// A check's text, named by the family: "ARP: ..." or "NDP: ...".
[[nodiscard]] std::string about(IpAddr const&    address,
                                std::string_view what) {
    return std::string{address.isV4() ? "ARP" : "NDP"} + ": " + std::string{what};
}

// The default, and what a test of the give-up stands on: nobody answers, and the neighbour is given up.
void testNobodyAnswersUnlessAsked() {
    std::printf("nobody answers unless a test asks\n");
    for(auto const& peer : bothFamilies) {
        Board board;
        board.meet(peer);
        board.sendTo(peer);
        board.run(10s);
        check(board.link.stack.host.stats.neighborProbesSent == 3 && board.unreachable() == 1
                && !board.known(peer) && board.link.neighbors.answered == 0,
              about(peer, "three probes unanswered, the neighbour given up"));
    }
}

// RFC 4861 section 7.3.3 / RFC 1122 section 2.3.2.1: the probe goes to the neighbour's own hardware address. A
// peer that is there answers it, and its answer confirms the neighbour - for as long as the test runs.
void testItsProbesAreAnswered() {
    std::printf("the probe is answered\n");
    for(auto const& peer : bothFamilies) {
        Board board;
        board.meet(peer);
        board.link.neighbors.answerFor(peer, peerMac);
        board.sendTo(peer);
        board.run(10s);
        check(board.link.stack.host.stats.neighborProbesSent == 1
                && board.link.neighbors.answered == 1 && board.reachable(peer)
                && board.known(peer) == peerMac,
              about(peer, "one probe, answered: the neighbour is reachable at its address"));
        check(board.answersToThePeer() == 0,
              about(peer, "an answer, not a question: the stack sends nothing back to it"));
        // Five minutes, a datagram every ten seconds: asked again and again, never given up.
        for(int i = 0; i < 30; ++i) {
            board.sendTo(peer);
            board.run(10s);
        }
        check(board.unreachable() == 0 && board.link.neighbors.answered >= 4
                && board.known(peer) == peerMac,
              about(peer, "five minutes on, never given up (")
                + std::to_string(board.link.neighbors.answered) + " answers)");
    }
}

// A neighbour nobody knows: the question goes to everybody (ARP's broadcast, NDP's solicited-node group), and the
// answer brings the hardware address the parked datagram waits for.
void testAQuestionToEverybodyIsAnswered() {
    std::printf("the question to everybody is answered\n");
    for(auto const& peer : bothFamilies) {
        Board board;
        board.link.neighbors.answerFor(peer, peerMac);
        board.sendTo(peer);
        auto const question = board.questionFor(peer);
        board.run(10ms);
        bool const toAGroup = !question.empty() && (question[0] & std::byte{1}) != std::byte{0};
        // The datagram, out of its parking place: the one IP frame (IPv4 0x0800, IPv6 0x86dd) to the peer.
        bool delivered = false;
        for(auto const& frame : board.link.frames) {
            auto const bytes = std::span<std::byte const>{frame};
            delivered
              = delivered
             || (bytes.size() >= 14 && std::ranges::equal(bytes.first(6), peerMac.octets)
                 && loadBigEndian<std::uint16_t>(bytes, 12) == (peer.isV4() ? 0x0800 : 0x86dd));
        }
        check(toAGroup && board.link.neighbors.answered == 1 && board.known(peer) == peerMac
                && delivered,
              about(peer, "asked of everybody, answered, and the datagram goes to the peer"));
    }
}

// The peer answers for the address it was given, in the family it was given: nobody else is there.
void testOnlyItsOwnAddressInItsOwnFamily() {
    std::printf("only its own address, in its own family\n");
    // The other address of the same family; the address of the other family the tests map the IPv4 one to
    // (TcpTestHelpers' inFamily: the link-local address ending in its four octets).
    // And an IPv6 address whose first four octets are those of the IPv4 one (c000:23c::).
    std::array<std::array<IpAddr, 2>, 5> const cases{
      {
       {IpAddr{peerIp}, IpAddr{Ipv4Address{"192.0.2.61"}}},
       {IpAddr{peerIp6}, IpAddr{Ipv6Address{"fe80::3"}}},
       {IpAddr{peerIp}, IpAddr{Ipv6Address{"fe80::c000:23c"}}},
       {IpAddr{Ipv6Address{"fe80::c000:23c"}}, IpAddr{peerIp}},
       {IpAddr{Ipv6Address{"c000:23c::"}}, IpAddr{peerIp}},
       }
    };
    for(auto const& [answersFor, asked] : cases) {
        Board board;
        board.link.neighbors.answerFor(answersFor, peerMac);
        board.sendTo(asked);
        board.run(5s);
        check(
          !board.questionFor(asked).empty() && board.link.neighbors.answered == 0
            && !board.known(asked),
          about(asked,
                "a question for another address than the one the peer answers for: unanswered"));
    }
    // The twelve octets an IPv4 address leaves behind in an IpAddr are no address: a solicitation for the IPv6
    // address its four octets begin (c000:23c::) is not one for 192.0.2.60.
    Board asks;
    asks.link.neighbors.answerFor(IpAddr{peerIp6}, peerMac);
    asks.sendTo(IpAddr{peerIp6});
    auto  solicitation = asks.questionFor(IpAddr{peerIp6});
    Board board;
    board.link.neighbors.answerFor(IpAddr{peerIp}, peerMac);
    if(solicitation.size() >= 14 + 40 + 24) {
        std::span<std::byte> target{solicitation.data() + 14 + 40 + 8, 16};
        std::ranges::fill(target, std::byte{0});
        std::ranges::copy(peerIp.octets, target.begin());
    }
    board.link.neighbors.look(solicitation);
    board.link.neighbors.answer(board.link.stack);
    check(solicitation.size() >= 14 + 40 + 24 && board.link.neighbors.answered == 0,
          "a solicitation for c000:23c:: to the peer of 192.0.2.60: unanswered");
}

// A frame to another station's hardware address never reaches the peer: a probe sent to a wrong hardware address
// (a poisoned entry) goes unanswered and the entry is given up, after which the question to everybody finds it.
void testAProbeToAnotherHardwareAddressIsNotAnswered() {
    std::printf("a probe to another hardware address does not reach it\n");
    for(auto const& peer : bothFamilies) {
        Board board;
        board.meet(peer, elsewhere);
        board.link.neighbors.answerFor(peer, peerMac);
        board.sendTo(peer);
        board.run(10s);
        check(board.unreachable() == 1 && board.link.neighbors.answered == 0 && !board.known(peer),
              about(peer, "three probes to another hardware address, unanswered: given up"));
        board.sendTo(peer);
        board.run(10ms);
        check(board.link.neighbors.answered == 1 && board.known(peer) == peerMac,
              about(peer, "the next question, to everybody, is answered from the right one"));
    }
}

// Naming an address again names its hardware address anew: one peer, answering from the address named last.
void testNamingAnAddressAgainReplacesIt() {
    std::printf("an address named again\n");
    Board board;
    board.link.neighbors.answerFor(IpAddr{peerIp}, elsewhere);
    board.link.neighbors.answerFor(IpAddr{peerIp}, peerMac);
    board.sendTo(IpAddr{peerIp});
    board.run(10ms);
    check(board.link.neighbors.answered == 1 && board.known(IpAddr{peerIp}) == peerMac,
          "one answer, from the hardware address named last");
}

// What the stack sends that is no question: its reply to the peer's own ARP request (RFC 826: operation 2, the
// peer's address as the target) - and, cut out of the stack's question, an advertisement, another protocol, a
// solicitation from the unspecified address (duplicate address detection, RFC 4862 section 5.4.2).
void testOnlyQuestionsAreAnswered() {
    std::printf("only questions are answered\n");
    {
        Board board;
        board.link.neighbors.answerFor(IpAddr{peerIp}, peerMac);
        // The peer asks for us (RFC 826): broadcast, its addresses as the sender, ours as the target.
        std::vector<std::byte> request(14 + 28);
        std::span<std::byte>   out{request};
        std::ranges::fill(out.first(6), std::byte{0xff});
        std::ranges::copy(peerMac.octets, out.begin() + 6);
        storeBigEndian<std::uint16_t>(out, 12, 0x0806);
        auto const arp = out.subspan(14);
        storeBigEndian<std::uint16_t>(arp, 0, 1);
        storeBigEndian<std::uint16_t>(arp, 2, 0x0800);
        arp[4] = std::byte{6};
        arp[5] = std::byte{4};
        storeBigEndian<std::uint16_t>(arp, 6, 1);
        std::ranges::copy(peerMac.octets, arp.begin() + 8);
        std::ranges::copy(peerIp.octets, arp.begin() + 14);
        std::ranges::copy(NetFuzz::FuzzConfig::ipConfig.ownIp.octets, arp.begin() + 24);
        board.link.receive(out);
        auto const& reply = board.link.lastFrame;
        bool const  sent  = reply.size() >= 14 + 28
                         && loadBigEndian<std::uint16_t>(reply, 12) == 0x0806
                         && loadBigEndian<std::uint16_t>(reply, 14 + 6) == 2
                         && std::ranges::equal(std::span{reply}.subspan(14 + 24, 4), peerIp.octets);
        board.run(10ms);
        check(sent && board.link.neighbors.answered == 0,
              "the stack's reply to the peer's request, for the peer's address: unanswered");
    }

    struct Cut {
        char const* what;
        std::size_t at;
        std::byte   value;
    };

    // An octet of the stack's solicitation changed: the next header (14 + 6), the message type (14 + 40), or the
    // source address (14 + 8, all sixteen octets cleared).
    std::array<Cut, 3> const cuts{
      {
       {"an advertisement (type 136) for the peer's address", 14 + 40, std::byte{136}},
       {"another protocol behind the IPv6 header (next header 17)", 14 + 6, std::byte{17}},
       {"a solicitation from the unspecified address", 14 + 8, std::byte{0}},
       }
    };
    Board asks;
    asks.link.neighbors.answerFor(IpAddr{peerIp6}, peerMac);
    asks.sendTo(IpAddr{peerIp6});
    auto const solicitation = asks.questionFor(IpAddr{peerIp6});
    {
        Board board;
        board.link.neighbors.answerFor(IpAddr{peerIp6}, peerMac);
        board.link.neighbors.look(solicitation);
        board.link.neighbors.answer(board.link.stack);
        check(!solicitation.empty() && board.link.neighbors.answered == 1,
              "the control - the stack's solicitation as it was sent: answered");
    }
    for(auto const& cut : cuts) {
        auto frame = solicitation;
        if(frame.size() < 14 + 40 + 24) { break; }
        frame[cut.at] = cut.value;
        if(cut.at == 14 + 8) {
            std::ranges::fill(std::span{frame}.subspan(14 + 8, 16), std::byte{0});
        }
        Board board;
        board.link.neighbors.answerFor(IpAddr{peerIp6}, peerMac);
        board.link.neighbors.look(frame);
        board.link.neighbors.answer(board.link.stack);
        check(board.link.neighbors.answered == 0, std::string{cut.what} + ": unanswered");
    }
}

// The answers as the RFCs have them. ARP (RFC 826, "Packet Reception"): the reply goes to the asker, the
// opcode set to reply, the peer's addresses as the sender, the asker's as the target. NDP (RFC 4861 section
// 7.2.4): to the solicitation's source, from the target, hop limit 255 (section 7.1.2), Router clear, Solicited
// set, and - the Target Link-Layer Address option included (section 4.4, type 2) - Override set.
void testTheAnswersAreWhatTheRfcsSay() {
    std::printf("the answers as the RFCs have them\n");
    for(auto const& peer : bothFamilies) {
        Board board;
        board.link.neighbors.answerFor(peer, peerMac);
        board.sendTo(peer);
        auto const asked   = board.questionFor(peer);
        auto const waiting = board.link.neighbors.waiting();
        if(asked.size() < 14 + 28 || waiting.size() != 1) {
            check(false, about(peer, "precondition: one question, one answer waiting"));
            continue;
        }
        auto const question = std::span<std::byte const>{asked};
        auto const answer   = std::span<std::byte const>{waiting.front()};
        bool const ethernet = answer.size() >= 14
                           && std::ranges::equal(answer.first(6), question.subspan(6, 6))
                           && std::ranges::equal(answer.subspan(6, 6), peerMac.octets);
        if(peer.isV4()) {
            auto const arp = answer.subspan(std::min<std::size_t>(14, answer.size()));
            check(ethernet && arp.size() == 28 && loadBigEndian<std::uint16_t>(arp, 6) == 2
                    && std::ranges::equal(arp.subspan(8, 6), peerMac.octets)
                    && std::ranges::equal(arp.subspan(14, 4), peerIp.octets)
                    && std::ranges::equal(arp.subspan(18, 10), question.subspan(14 + 8, 10)),
                  about(peer,
                        "a reply to the asker: the peer's addresses as the sender, the asker's as "
                        "the target"));
            continue;
        }
        auto const ip = answer.subspan(std::min<std::size_t>(14, answer.size()));
        if(ip.size() != 40 + 32) {
            check(false, about(peer, "an advertisement with one option, 32 octets"));
            continue;
        }
        auto const message = ip.subspan(40);
        check(
          ethernet && ip[7] == std::byte{255}
            && std::ranges::equal(ip.subspan(8, 16), peerIp6.bytes)
            && std::ranges::equal(ip.subspan(24, 16), question.subspan(14 + 8, 16))
            && message[0] == std::byte{136} && message[4] == std::byte{0x60}
            && std::ranges::equal(message.subspan(8, 16), peerIp6.bytes)
            && message[24] == std::byte{2} && message[25] == std::byte{1}
            && std::ranges::equal(message.subspan(26, 6), peerMac.octets),
          about(
            peer,
            "an advertisement to the asker from the target, hop limit 255, Solicited and Override, "
            "the peer's hardware address in a Target Link-Layer Address option"));
    }
}

}   // namespace

int main() {
    std::printf("neighbour responder tests\n");
    testNobodyAnswersUnlessAsked();
    testItsProbesAreAnswered();
    testAQuestionToEverybodyIsAnswered();
    testOnlyItsOwnAddressInItsOwnFamily();
    testAProbeToAnotherHardwareAddressIsNotAnswered();
    testOnlyQuestionsAreAnswered();
    testNamingAnAddressAgainReplacesIt();
    testTheAnswersAreWhatTheRfcsSay();
    if(failures != 0) {
        std::printf("\nFAILED: %d of %d check(s)\n", failures, checks);
        return 1;
    }
    std::printf("\nall %d checks passed\n", checks);
    return 0;
}

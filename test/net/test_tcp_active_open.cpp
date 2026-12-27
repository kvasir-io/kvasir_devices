// TCP as the ACTIVE opener, and the closing paths that only a two-sided
// harness can reach.
//
// Every other TCP test in this directory has the peer SYN a listening port.
// connect() - SYN_SENT, the SYN-ACK, the third leg, a RST to a pending
// connect, simultaneous open, SYN retransmission - once had no test at all,
// although the device opens connections to its DNS, SNTP and time servers'
// TCP fallbacks and to anything the application asks for.
// Likewise FIN_WAIT_1 -> CLOSING (simultaneous close) and the FIN re-ACK in
// TIME_WAIT were never driven.
//
// The checks that encode an RFC 9293 rule the engine once broke were written
// before the fix and failed until it landed: a test that passes against a
// known defect is worthless.

#include "TcpTestHelpers.hpp"
#include "kvasir/Net/EphemeralPort.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <optional>
#include <string>
#include <vector>

using namespace Kvasir::Net;
using namespace KvasirTcpTest;
using NetFuzz::FuzzClock;
using NetFuzz::FuzzTraits;

namespace {

int failures = 0;

void check(bool               ok,
           std::string const& what) {
    std::printf("  %-70s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

constexpr std::uint16_t peerPort = 8080;

// TCP segments among the frames kept since the last clear (the stack also
// emits ARP, ND and MLD housekeeping from service_slow, which a frame count
// would mistake for TCP traffic).
std::size_t tcpSegments(NetFuzz::NullLink const& link) {
    std::size_t n = 0;
    for(auto const& f : link.frames) {
        if(lastTcpSegment(f)) { ++n; }
    }
    return n;
}

struct Board {
    NetFuzz::NullLink link;

    Board() {
        FuzzClock::reset();
        link.stack.host.secret = NetFuzz::testKey(0x5eed + keySalt);
        meetAnswering(link);
    }

    Board(Board const&)            = delete;
    Board& operator=(Board const&) = delete;

    // Advance time; the peer answers the stack's questions for its address. A peer that did not would be given
    // up by unreachability detection, every segment after parked behind a question, and a keepalive test reads
    // that as "the peer went silent".
    void tick(std::chrono::milliseconds by) { link.tick(by); }
};

// ------------------------------------------------------------------ the SYN

void testConnectEmitsAWellFormedSyn() {
    Board board;
    auto& link = board.link;
    link.lastFrame.clear();
    auto const* c = link.stack.tcp.connect(inFamily(peerIp), peerPort, FuzzClock::now());
    check(c != nullptr, "connect() yields a connection");
    check(c != nullptr && c->state == TcpState::synSent, "in SYN_SENT");

    auto const syn = lastTcpSegment(link.lastFrame);
    check(syn.has_value(), "a segment went on the wire");
    if(!syn) { return; }
    check(syn->flags == tcp_flag::syn, "with exactly the SYN flag");
    check(syn->ack == 0, "an ACK field of zero");
    check(syn->dport == peerPort, "to the requested port");
    check(syn->sport >= ephemeralPortLow && syn->sport <= ephemeralPortHigh,
          "from a port in the ephemeral range");
    check(syn->sport == c->localPort, "the port the connection records");
    check(syn->seq == c->iss.value(), "seq is the connection's ISS");
    check(syn->mss == ourMss(), "an MSS option advertising our MSS");
    check(syn->payloadSize == 0, "and no data");
    check(c->sndNxt == c->iss + 1, "SND.NXT is ISS+1 once the SYN is out");
}

void testTwoConnectsPickDistinctPortsAndIsns() {
    Board       board;
    auto&       stack = board.link.stack;
    auto const* a     = stack.tcp.connect(inFamily(peerIp), peerPort, FuzzClock::now());
    auto const* b     = stack.tcp.connect(inFamily(peerIp), peerPort, FuzzClock::now());
    check(a != nullptr && b != nullptr, "two connections to the same peer");
    check(a != nullptr && b != nullptr && a->localPort != b->localPort,
          "use different local ports");
    check(a != nullptr && b != nullptr && a->iss != b->iss, "and different ISNs (RFC 6528)");
}

// A host whose hardware address is not known yet: its connections' SYNs go when the answer to the question is there,
// whatever else waits for that answer. The neighbour cache keeps a few frames and lets the oldest go for a new one, so
// beside a source of datagrams, or five connections more, a SYN was lost there and went again a second later. The
// question itself is asked once a try, and an answer that takes long counts as no round trip of the peer's.
void testTheFirstSynsLeaveWithTheNeighboursAnswer() {
    NetFuzz::NullLink link;
    FuzzClock::reset();
    link.stack.host.secret = NetFuzz::testKey(0x5eed + keySalt);
    meet(link.stack);   // our own address in this round's family
    link.stack.arp.clear();
    link.stack.ndp.clear();
    link.keepFrames                       = true;
    auto&                          stack  = link.stack;
    auto                           socket = stack.openUdp(5000, PortClass::service);
    std::array<std::byte, 8> const datagram{};
    std::array const connections{stack.tcp.connect(inFamily(peerIp), peerPort, FuzzClock::now()),
                                 stack.tcp.connect(inFamily(peerIp), peerPort, FuzzClock::now()),
                                 stack.tcp.connect(inFamily(peerIp), peerPort, FuzzClock::now())};
    if(std::ranges::contains(connections, nullptr)) {
        check(false, "precondition: three connections");
        return;
    }
    auto const syns = [&] {
        return std::ranges::count_if(link.frames, [](auto const& frame) {
            auto const seg = lastTcpSegment(frame);
            return seg && seg->flags == tcp_flag::syn;
        });
    };
    // 200 ms without an answer, a datagram to the same host every 10 ms.
    for(int i = 0; i < 20; ++i) {
        (void)socket.sendTo(UdpEndpoint{inFamily(peerIp), 9}, std::span<std::byte const>{datagram});
        link.tick(std::chrono::milliseconds{10});
    }
    check(syns() == 0, "nothing leaves before the neighbour is known");
    if(peerOverIpv6) {
        stack.ndp.learn(inFamily(peerIp).v6(), peerMac, FuzzClock::now());
    } else {
        stack.arp.learn(peerIp, peerMac, FuzzClock::now());
    }
    link.tick(std::chrono::milliseconds{1});
    check(syns() == 3, "its answer there, all three SYNs leave with the next pass");
    auto const first = std::ranges::find_if(link.frames, [](auto const& frame) {
        return lastTcpSegment(frame).has_value();
    });
    if(first == link.frames.end()) { return; }
    auto const syn = lastTcpSegment(*first);
    if(!syn) { return; }
    FuzzClock::advance(std::chrono::milliseconds{20});
    auto synAck
      = segment(peerPort, syn->sport, 5000, syn->seq + 1, tcp_flag::syn | tcp_flag::ack, 65535);
    deliver(stack, synAck);
    auto const* c = findConn(stack, peerPort, syn->sport);
    check(c != nullptr && c->state == TcpState::established
            && c->rtt.smoothed() == std::chrono::milliseconds{20},
          "and the round trip is the peer's, without the wait");
}

// Nobody has the address: the open ends by its retransmission limit, and each try asks as often as a parked frame
// does - a second apart, four times over IPv4 and three over IPv6 (arpRequestRetries, ndpRetries).
void testASynToNobodyAsksAsAParkedFrameDoes() {
    NetFuzz::NullLink link;
    FuzzClock::reset();
    link.stack.host.secret = NetFuzz::testKey(0x5eed + keySalt);
    meet(link.stack);
    link.stack.arp.clear();
    link.stack.ndp.clear();
    // What the stack sends of itself at a start is out.
    for(int i = 0; i < 1000; ++i) { link.tick(std::chrono::milliseconds{10}); }
    link.keepFrames = true;
    auto const* c   = link.stack.tcp.connect(inFamily(peerIp), peerPort, FuzzClock::now());
    if(c == nullptr) {
        check(false, "precondition: a connection");
        return;
    }
    auto const questions = [&] {
        return std::ranges::count_if(link.frames, [](auto const& frame) {
            std::span<std::byte const> const f{frame};
            auto const                       type = loadBigEndian<std::uint16_t>(f, 12);
            // An ARP request, or a Neighbor Solicitation (type 135 behind IPv6's 40 octets).
            return type == 0x0806
                || (type == 0x86dd && f[14 + 6] == std::byte{58} && f[14 + 40] == std::byte{135});
        });
    };
    std::uint8_t tries = 0;
    for(int i = 0; i < 40'000 && c->state == TcpState::synSent; ++i) {
        tries = c->retries;
        link.tick(std::chrono::milliseconds{10});
    }
    check(c->state == TcpState::closed && tries == FuzzTraits::tcpMaxRetries
            && tcpSegments(link) == 0,
          "an open to an address nobody has ends by the retransmission limit");
    // Tries of 1 s, 2 s and seven of 4 s or more.
    auto const expected
      = 1 + 2 + 7 * (peerOverIpv6 ? FuzzTraits::ndpRetries : FuzzTraits::arpRequestRetries);
    check(questions() == expected,
          "and asked for the address " + std::to_string(expected) + " times ("
            + std::to_string(questions()) + ")");
    check(link.stack.host.stats.neighborResolutionFailed == tries,
          "each try that ended so counted");
}

// The question itself found no room at the link: it goes with the next pass, not a second later.
void testAQuestionTheLinkRefusedGoesWithTheNextPass() {
    NetFuzz::NullLink link;
    FuzzClock::reset();
    link.stack.host.secret = NetFuzz::testKey(0x5eed + keySalt);
    meet(link.stack);
    link.stack.arp.clear();
    link.stack.ndp.clear();
    link.tick(std::chrono::seconds{10});
    link.keepFrames   = true;
    link.refuseFrames = true;
    auto const* c     = link.stack.tcp.connect(inFamily(peerIp), peerPort, FuzzClock::now());
    link.tick(std::chrono::milliseconds{1});
    link.refuseFrames = false;
    link.tick(std::chrono::milliseconds{1});
    check(c != nullptr && link.frames.size() == 1 && tcpSegments(link) == 0,
          "a question the link had no room for goes a pass later");
}

// ------------------------------------------------------- SYN_SENT -> ESTABLISHED

void testASynAckEstablishesAndIsAcked() {
    Board                      board;
    auto&                      link = board.link;
    std::optional<WireSegment> ourSyn;
    link.transmitted = 0;
    auto const* c = connectAndEstablish(link, peerPort, /*peerIss=*/0x10000, &ourSyn, /*mss=*/1200);
    check(c != nullptr, "the connection came up");
    if(c == nullptr) { return; }
    check(c->state == TcpState::established, "ESTABLISHED after the SYN-ACK");
    check(asPeerCounts(c->rcvNxt) == 0x10001, "RCV.NXT is the peer's ISS+1");
    check(c->sndUna == c->iss + 1, "SND.UNA advanced past our SYN");
    check(c->mss == 1200, "the peer's smaller MSS was adopted");

    auto const ack = lastTcpSegment(link.lastFrame);
    check(ack.has_value() && ack->flags == tcp_flag::ack, "the third leg is a pure ACK");
    check(ack.has_value() && ack->ack == 0x10001, "acknowledging the peer's SYN");
    check(ack.has_value() && ack->seq == (c->iss + 1).value(), "from SND.NXT");
    check(link.transmitted == 2, "exactly two frames: SYN and ACK");
}

// RCV.WUP, the first step's left edge, is IRS + 1 from the SYN-ACK on (Tcp::processSynSent; Linux's
// tcp_rcv_synsent_state_process sets rcv_wup with rcv_nxt), not only once an acknowledgement has left: the third step
// may not leave - the link refused it - and the peer's first segment, at IRS + 1, is acceptable all the same. Left
// where the slot began, at zero, RCV.WUP lay ahead of every peer whose initial number is in the half of the space
// before zero, and the peer's first data was refused as old: dropped, and the peer left to send it again.
void testTheFirstDataAfterAThirdStepTheLinkRefusedIsTaken() {
    std::printf("the peer's first data after a third step the link refused\n");
    for(std::uint32_t const peerIss : {1000U, 0x8000'0000U, 0xc000'0000U}) {
        Board board;
        auto& link = board.link;
        link.lastFrame.clear();
        auto*      c      = link.stack.tcp.connect(inFamily(peerIp), peerPort, FuzzClock::now());
        auto const ourSyn = lastTcpSegment(link.lastFrame);
        if(c == nullptr || !ourSyn) {
            check(false, "precondition: our SYN went on the wire");
            return;
        }
        link.refuseFrames = true;
        auto synAck       = segment(peerPort,
                                    ourSyn->sport,
                                    peerIss,
                                    (c->iss + 1).value(),
                                    tcp_flag::syn | tcp_flag::ack,
                                    4096);
        deliver(link.stack, synAck);
        link.refuseFrames = false;
        check(c->state == TcpState::established && asPeerCounts(c->rcvWup) == peerIss + 1U,
              "ESTABLISHED with the third step refused by the link: RCV.WUP is the peer's ISS + 1");

        std::vector<std::byte> const data(100, std::byte{0x5a});
        auto                         first = segment(peerPort,
                                                     ourSyn->sport,
                                                     peerIss + 1U,
                                                     (c->iss + 1).value(),
                                                     tcp_flag::ack | tcp_flag::psh,
                                                     4096,
                                                     data);
        deliver(link.stack, first);
        check(c->available() == data.size() && asPeerCounts(c->rcvNxt) == peerIss + 101U,
              "the peer's first data, at IRS + 1, is taken");
    }
}

// The same, with timestamps: RFC 7323 section 4.3 records a TSval from a segment that reaches Last.ACK.sent, and
// Last.ACK.sent is RCV.WUP (Tcp::recordTimestamp), which the SYN-ACK sets to IRS + 1 whether or not the link takes
// our acknowledgement of it - as Linux's tcp_rcv_synsent_state_process sets rcv_wup before tcp_send_ack. With a
// Last.ACK.sent of its own that only a frame the link took moved, the peer's first data recorded nothing, and every
// acknowledgement echoed the SYN-ACK's TSval (an RTT sample as long as the connection's age) until the peer's
// segments happened to reach that field's old value.
void testTheFirstTimestampAfterAThirdStepTheLinkRefusedIsRecorded() {
    std::printf("the peer's first timestamp after a third step the link refused\n");
    auto const timestamps = [](std::uint32_t tsVal, std::uint32_t tsEcr) {
        std::vector<std::byte> o{std::byte{1}, std::byte{1}, std::byte{8}, std::byte{10}};
        for(std::uint32_t const value : {tsVal, tsEcr}) {
            for(int shift = 24; shift >= 0; shift -= 8) {
                o.push_back(static_cast<std::byte>((value >> shift) & 0xffU));
            }
        }
        return o;
    };
    for(std::uint32_t const peerIss : {1000U, 0x8000'0000U, 0xc000'0000U}) {
        Board board;
        auto& link = board.link;
        link.lastFrame.clear();
        auto*      c      = link.stack.tcp.connect(inFamily(peerIp), peerPort, FuzzClock::now());
        auto const ourSyn = lastTcpSegment(link.lastFrame);
        if(c == nullptr || !ourSyn || !ourSyn->hasTimestamps) {
            check(false, "precondition: our SYN, with timestamps, went on the wire");
            return;
        }
        link.refuseFrames        = true;
        auto const synAckOptions = timestamps(7000, ourSyn->tsVal);
        auto       synAck        = segmentWithOptions(peerPort,
                                                      ourSyn->sport,
                                                      peerIss,
                                                      (c->iss + 1).value(),
                                                      tcp_flag::syn | tcp_flag::ack,
                                                      4096,
                                                      synAckOptions);
        deliver(link.stack, synAck);
        link.refuseFrames = false;
        check(c->state == TcpState::established && c->ts.ok && c->ts.recent.value() == 7000,
              "precondition: ESTABLISHED with timestamps, the third step refused by the link");

        // At once: the next service sends the acknowledgement the link refused, and with it Last.ACK.sent would
        // be IRS + 1 either way.
        std::vector<std::byte> const data(100, std::byte{0x5a});
        auto const                   dataOptions = timestamps(7050, ourSyn->tsVal);
        auto                         first       = segmentWithOptions(peerPort,
                                                                      ourSyn->sport,
                                                                      peerIss + 1U,
                                                                      (c->iss + 1).value(),
                                                                      tcp_flag::ack | tcp_flag::psh,
                                                                      4096,
                                                                      dataOptions,
                                                                      data);
        deliver(link.stack, first);
        check(c->available() == data.size() && c->ts.recent.value() == 7050,
              "the peer's first data, at IRS + 1, is taken and its TSval recorded");
        link.keepFrames = true;
        board.tick(std::chrono::milliseconds{500});
        std::optional<WireSegment> ack{};
        for(auto const& frame : link.frames) {
            if(auto const s = lastTcpSegment(frame)) { ack = s; }
        }
        check(ack && (ack->flags & tcp_flag::ack) != 0 && ack->ack == peerIss + 101U
                && ack->tsEcr == 7050,
              "our acknowledgement of it echoes that TSval");
    }
}

void testTheWindowAfterAnActiveOpenIsTheBuffersWhateverThePeersSequenceNumbers() {
    // The window we offer is the room we have (RFC 9293 section 3.8.6.2.1 adds: its right edge never moves left,
    // so the offer is floored at the edge last put on the wire). Our SYN goes out before the peer's sequence
    // numbers are known; what it promises is its window from the peer's ISS + 1 on. The edge was recorded as if
    // that ISS were zero - and for every peer whose ISS lay "before" it, half of all, the floor then stood up
    // to 2^31 octets ahead: the window offered was 65535 (times the scale) whatever the buffer, until RCV.NXT
    // had passed sequence number zero. A peer that used it had its tail dropped without a counter and
    // retransmitted at its timeout. Seen in the simulation: timeouts on a clean wire.
    std::printf("the window offered after an active open\n");
    for(std::uint32_t const peerIss : {0U,
                                       100U,
                                       1000U,
                                       0x1'0000U,
                                       0x7fff'ffffU,
                                       0x8000'0000U,
                                       0xc000'0000U,
                                       0xffff'f000U,
                                       0xffff'ffffU})
    {
        Board board;
        auto& link = board.link;
        board.tick(std::chrono::seconds{
          5});   // not at the clock's epoch: that instant is "no acknowledgement due"
        auto* c = connectAndEstablish(link, peerPort, peerIss);
        if(c == nullptr) {
            check(false, "precondition");
            return;
        }
        auto const thirdLeg = lastTcpSegment(link.lastFrame);
        bool       right    = thirdLeg.has_value() && thirdLeg->window == FuzzTraits::tcpRxBytes;

        // A hundred octets arrive and stay unread: what is offered is what is left, the edge where it was.
        std::vector<std::byte> const data(100, std::byte{0x44});
        auto                         in = segment(peerPort,
                                                  c->localPort,
                                                  peerIss + 1,
                                                  (c->iss + 1).value(),
                                                  tcp_flag::ack | tcp_flag::psh,
                                                  65535,
                                                  std::span<std::byte const>{data});
        deliver(link.stack, in);
        board.tick(FuzzTraits::tcpDelayedAck + std::chrono::milliseconds{10});
        auto const acked = lastTcpSegment(link.lastFrame);
        right            = right && acked.has_value() && acked->ack == peerIss + 101
                        && acked->window == FuzzTraits::tcpRxBytes - 100;
        std::array<char, 96> what{};
        (void)std::snprintf(what.data(),
                            what.size(),
                            "peer ISS 0x%08x: the buffer's %u, then %u with 100 octets unread",
                            static_cast<unsigned>(peerIss),
                            static_cast<unsigned>(FuzzTraits::tcpRxBytes),
                            static_cast<unsigned>(FuzzTraits::tcpRxBytes - 100));
        check(right, what.data());
        if(!right) {
            std::printf("      third leg %u, then %u\n",
                        thirdLeg ? static_cast<unsigned>(thirdLeg->window) : 0U,
                        acked ? static_cast<unsigned>(acked->window) : 0U);
        }
    }

    // The same when both sides open at once: the peer's bare SYN is where its numbers are learned.
    Board board;
    auto& link  = board.link;
    auto& stack = link.stack;
    board.tick(std::chrono::seconds{5});
    link.lastFrame.clear();
    auto const* c      = stack.tcp.connect(inFamily(peerIp), peerPort, FuzzClock::now());
    auto const  ourSyn = lastTcpSegment(link.lastFrame);
    if(!ourSyn) {
        check(false, "precondition: the SYN went on the wire");
        return;
    }
    if(c == nullptr || !ourSyn) {
        check(false, "precondition");
        return;
    }
    auto peerSyn = segment(peerPort, ourSyn->sport, 0xd000'0000U, 0, tcp_flag::syn, 4096);
    deliver(stack, peerSyn);
    auto peerSynack = segment(peerPort,
                              ourSyn->sport,
                              0xd000'0000U,
                              (c->iss + 1).value(),
                              tcp_flag::syn | tcp_flag::ack,
                              4096);
    deliver(stack, peerSynack);
    auto const established = lastTcpSegment(link.lastFrame);
    check(c->state == TcpState::established && established.has_value()
            && established->window == FuzzTraits::tcpRxBytes,
          "a simultaneous open with the peer's ISS at 0xd0000000: the buffer's too");
}

void testDataFlowsBothWaysOnAnActiveConnection() {
    Board board;
    auto& link  = board.link;
    auto& stack = link.stack;
    auto* c     = connectAndEstablish(link, peerPort, 5000);
    if(c == nullptr) {
        check(false, "precondition: connection up");
        return;
    }
    // Peer -> us.
    std::vector<std::byte> const in(10, std::byte{0x41});
    auto                         seg = segment(peerPort,
                                               c->localPort,
                                               5001,
                                               c->sndNxt.value(),
                                               tcp_flag::ack | tcp_flag::psh,
                                               65535,
                                               std::span<std::byte const>{in});
    deliver(stack, seg);
    check(c->available() == 10, "peer data is queued for the application");
    check(asPeerCounts(c->rcvNxt) == 5011, "and acknowledged in RCV.NXT");

    // Us -> peer.
    std::vector<std::byte> const out(7, std::byte{0x42});
    auto const                   accepted = c->send(std::span<std::byte const>{out});
    check(accepted == 7, "send() takes the bytes");
    link.lastFrame.clear();
    stack.tcp.service(FuzzClock::now());
    auto const w = lastTcpSegment(link.lastFrame);
    check(w.has_value() && w->payloadSize == 7, "they go out in one segment");
    check(w.has_value() && w->seq == (c->iss + 1).value(), "with the right sequence number");
    check(w.has_value() && w->ack == 5011, "and the right acknowledgement");
}

// ------------------------------------------------------------------ MSS

void testThePeersMssIsFlooredAndCapped() {
    // A SYN-ACK advertising MSS 1 used to be obeyed - one-byte
    // segments, an ACK from us every two bytes. RFC 1122 section 4.2.2.6
    // wants a sane lower bound; the PMTU black-hole floor is the one we have.
    {
        Board       board;
        auto const* c = connectAndEstablish(board.link, peerPort, 100, nullptr, /*mss=*/1);
        check(c != nullptr && c->mss >= 216, "an MSS of 1 from the peer is floored");
    }
    {
        Board       board;
        auto const* c = connectAndEstablish(board.link, peerPort, 100, nullptr, /*mss=*/9000);
        check(c != nullptr && c->mss == ourMss(), "an MSS above ours is capped to ours");
    }
    {
        // Passive side too.
        Board board;
        auto& stack = board.link.stack;
        (void)stack.tcpListen(8080);
        auto const opt = mssOption(1);
        auto       syn = segmentWithOptions(40000,
                                            8080,
                                            100,
                                            0,
                                            tcp_flag::syn,
                                            65535,
                                            std::span<std::byte const>{opt});
        deliver(stack, syn);
        auto const* half = findHalfOpen(stack, 40000, 8080);
        auto        ack  = segment(40000,
                                   8080,
                                   101,
                                   half != nullptr ? (half->iss + 1U).value() : 0U,
                                   tcp_flag::ack,
                                   65535);
        deliver(stack, ack);
        auto const* c = findConn(stack, 40000, 8080);
        check(c != nullptr && c->mss >= 216, "and on a passive open");
    }
}

void testAnIpv6ConnectionAdvertisesAnIpv6Mss() {
    // TcpMss is derived as MTU - 20 - 20, and was advertised to v6
    // peers too, whose header is 40 bytes: every full segment 20 bytes over
    // the path MTU until a Packet Too Big arrived.
    Board             board;
    auto&             link  = board.link;
    auto&             stack = link.stack;
    Ipv6Address const peer6{"fe80::200:ff:fe00:2"};
    stack.ndp.insert(peer6, peerMac, FuzzClock::now());
    link.lastFrame.clear();
    auto const* c = stack.tcp.connect(IpAddr{peer6}, peerPort, FuzzClock::now());
    check(c != nullptr, "a v6 connect() yields a connection");
    // Ethernet + IPv6 (40) + TCP.
    auto const& f = link.lastFrame;
    check(f.size() >= 14 + 40 + 24
            && loadBigEndian<std::uint16_t>(std::span<std::byte const>{f}, 12) == 0x86dd,
          "the SYN went out over IPv6");
    if(f.size() < 14 + 40 + 24) { return; }
    auto const tcp  = std::span<std::byte const>{f}.subspan(14 + 40);
    auto const kind = std::to_integer<std::uint8_t>(tcp[20]);
    auto const mss  = loadBigEndian<std::uint16_t>(tcp, 22);
    check(kind == 2 && mss == FuzzTraits::tcpMss - 20,
          "advertising MTU - 40 - 20, not MTU - 20 - 20");
    check(c != nullptr && c->mss == 1220,
          "and assuming RFC 8200's 1220 until the peer says otherwise");
}

// ------------------------------------------------------------- SYN_SENT + RST

void testARstAckingOurSynAbortsTheConnect() {
    Board board;
    auto& link  = board.link;
    auto& stack = link.stack;
    link.lastFrame.clear();
    auto const* c = stack.tcp.connect(inFamily(peerIp), peerPort, FuzzClock::now());
    if(c == nullptr) {
        check(false, "precondition");
        return;
    }
    auto const syn = lastTcpSegment(link.lastFrame);
    if(!syn) {
        check(false, "precondition: the SYN went on the wire");
        return;
    }
    // What a closed port answers with: <SEQ=0><ACK=SEG.SEQ+1><CTL=RST,ACK>.
    auto rst = segment(peerPort, syn->sport, 0, syn->seq + 1, tcp_flag::rst | tcp_flag::ack, 0);
    deliver(stack, rst);
    check(c->state == TcpState::closed, "a RST that acknowledges our SYN closes the connection");
    check(c->aborted(), "and marks it aborted (connection refused)");
}

void testARstWithAnUnacceptableAckIsIgnoredInSynSent() {
    // RFC 9293 section 3.10.7.3: in SYN-SENT a RST is only honoured when its
    // ACK is acceptable. Otherwise an off-path attacker who knows our port
    // pair could kill every connect with one packet.
    Board board;
    auto& link  = board.link;
    auto& stack = link.stack;
    link.lastFrame.clear();
    auto const* c = stack.tcp.connect(inFamily(peerIp), peerPort, FuzzClock::now());
    if(c == nullptr) {
        check(false, "precondition");
        return;
    }
    auto const syn = lastTcpSegment(link.lastFrame);
    if(!syn) {
        check(false, "precondition: the SYN went on the wire");
        return;
    }
    auto rst = segment(peerPort, syn->sport, 0, syn->seq + 1000, tcp_flag::rst | tcp_flag::ack, 0);
    deliver(stack, rst);
    check(c->state == TcpState::synSent, "a RST acking the wrong number leaves SYN_SENT alone");
    auto bare = segment(peerPort, syn->sport, 0, 0, tcp_flag::rst, 0);
    deliver(stack, bare);
    check(c->state == TcpState::synSent, "so does a RST without an ACK");
}

// The resets among what was sent since `from`, and the number each carried.
std::vector<std::uint32_t> resetsSince(NetFuzz::NullLink const& link,
                                       std::size_t              from) {
    std::vector<std::uint32_t> numbers;
    for(std::size_t i = from; i < link.frames.size(); ++i) {
        auto const s = lastTcpSegment(link.frames[i]);
        if(s && (s->flags & tcp_flag::rst) != 0) { numbers.push_back(s->seq); }
    }
    return numbers;
}

// RFC 9293 section 3.10.7.3, SYN-SENT: "If SEG.ACK =< ISS or SEG.ACK > SND.NXT, send a reset (unless the RST bit is
// set, if so drop the segment and return) <SEQ=SEG.ACK><CTL=RST> and discard the segment." Section 3.5.1, figure 9:
// a peer that still holds an old connection on the four-tuple answers our SYN with that one's acknowledgement, and
// only this reset ends it - counted and dropped unanswered, the peer answered every SYN so and the open gave up.
// One reset a segment, from the budget of the reset for no connection (tcpResetRate).
void testAnUnacceptableAckInSynSentIsAnsweredWithAReset() {
    Board board;
    auto& link      = board.link;
    auto& stack     = link.stack;
    link.keepFrames = true;
    link.lastFrame.clear();
    auto const* c = stack.tcp.connect(inFamily(peerIp), peerPort, FuzzClock::now());
    if(c == nullptr) {
        check(false, "precondition");
        return;
    }
    auto const syn = lastTcpSegment(link.lastFrame);
    if(!syn) {
        check(false, "precondition: the SYN went on the wire");
        return;
    }
    std::uint32_t const iss  = syn->seq;
    auto const          bad0 = stack.host.stats.tcpBadAckDropped;
    // Figure 9, line 4: the old connection's acknowledgement, behind our ISS; then one at the ISS itself, and a
    // SYN-ACK of more than our SYN.
    std::array<std::uint32_t, 3> const acks{iss - 1000U, iss, iss + 2U};
    std::array<std::uint8_t, 3> const  flags{tcp_flag::ack,
                                             tcp_flag::ack,
                                             tcp_flag::syn | tcp_flag::ack};
    for(std::size_t i = 0; i < acks.size(); ++i) {
        auto const before = link.frames.size();
        auto       answer = segment(peerPort, syn->sport, 300, acks[i], flags[i], 65535);
        deliver(stack, answer);
        auto const resets = resetsSince(link, before);
        auto const sent   = link.frames.size() - before;
        check(sent == 1 && resets.size() == 1 && resets[0] == acks[i],
              "an unacceptable ACK in SYN-SENT draws one <SEQ=SEG.ACK><CTL=RST> ("
                + std::to_string(i) + ")");
        auto const rst = lastTcpSegment(link.frames.back());
        check(rst && (rst->flags & tcp_flag::ack) == 0 && c->state == TcpState::synSent,
              "without an ACK, and the open goes on");
    }
    check(stack.host.stats.tcpBadAckDropped == bad0 + 3, "each counted as an unacceptable ACK");
    {
        auto const before = link.frames.size();
        auto       rst
          = segment(peerPort, syn->sport, 300, iss + 1000U, tcp_flag::rst | tcp_flag::ack, 0);
        deliver(stack, rst);
        check(link.frames.size() == before && c->state == TcpState::synSent,
              "a RST with an unacceptable ACK draws none");
    }
    // One a segment, no more than the budget: a flood the size of the budget and five more at one instant.
    {
        auto const before  = link.frames.size();
        auto const limited = stack.host.stats.tcpResetsRateLimited;
        auto const budget  = FuzzTraits::tcpResetRate.count;
        for(std::size_t i = 0; i < budget + 5U; ++i) {
            auto answer = segment(peerPort, syn->sport, 300, iss - 1000U, tcp_flag::ack, 65535);
            deliver(stack, answer);
        }
        // Three of the budget went above.
        check(resetsSince(link, before).size() == budget - 3U
                && stack.host.stats.tcpResetsRateLimited == limited + 8U,
              "a flood of them draws the budget's resets, the rest counted as held back");
    }
    // The peer, reset, answers the SYN sent again: the open completes.
    board.tick(std::chrono::milliseconds{1100});
    auto synAck
      = segment(peerPort, syn->sport, 5000, iss + 1U, tcp_flag::syn | tcp_flag::ack, 65535);
    deliver(stack, synAck);
    check(c->state == TcpState::established, "and the SYN-ACK of our SYN establishes");
}

// The reset for an unacceptable ACK in SYN-SENT rids the peer of the old connection it answered from (RFC 9293
// section 3.5.1, figure 9); the SYN that it will answer then goes again tcpRtoMin (200 ms by default) after - not
// tcpRtoStart (a second) after the first, as Linux's tcp_rcv_synsent_state_process re-arms the retransmission at
// TCP_TIMEOUT_MIN while icsk_retransmits is 0 ("Previous FIN/ACK or RST/ACK might be ignored"). Only while nothing
// was retransmitted: the next bad ACK waits out the backed-off timer.
void testTheSynGoesAgainSoonAfterTheResetOfAnUnacceptableAck() {
    Board board;
    auto& link      = board.link;
    auto& stack     = link.stack;
    link.keepFrames = true;
    link.lastFrame.clear();
    auto const* c   = stack.tcp.connect(inFamily(peerIp), peerPort, FuzzClock::now());
    auto const  syn = lastTcpSegment(link.lastFrame);
    if(c == nullptr || !syn) {
        check(false, "precondition: a connect and its SYN");
        return;
    }
    std::uint32_t const iss = syn->seq;
    // The time from now to the next SYN on the wire, walked in steps of 10 ms; none when none within `within`.
    auto const nextSyn
      = [&](std::chrono::milliseconds within) -> std::optional<std::chrono::milliseconds> {
        std::size_t seen = link.frames.size();
        for(std::chrono::milliseconds at{10}; at <= within; at += std::chrono::milliseconds{10}) {
            board.tick(std::chrono::milliseconds{10});
            for(; seen < link.frames.size(); ++seen) {
                auto const s = lastTcpSegment(link.frames[seen]);
                if(s && (s->flags & tcp_flag::syn) != 0) { return at; }
            }
        }
        return std::nullopt;
    };
    auto const shown = [](std::optional<std::chrono::milliseconds> at) {
        return at ? std::to_string(at->count()) + " ms" : std::string{"none"};
    };
    board.tick(std::chrono::milliseconds{100});
    auto const oldAck = [&] {
        auto old = segment(peerPort, syn->sport, 300, iss - 1000U, tcp_flag::ack, 65535);
        deliver(stack, old);
    };
    oldAck();
    check(c->state == TcpState::synSent,
          "precondition: an old connection's acknowledgement 100 ms on, reset");
    // Another 150 ms later: the SYN stays due where the first put it - a sender who keeps forging them does not
    // push it out (Linux's tcp_reset_xmit_timer sets the timer anew each time; here the earlier time stands).
    check(!nextSyn(std::chrono::milliseconds{150}), "no SYN within the next 150 ms");
    oldAck();
    auto const first = nextSyn(std::chrono::milliseconds{1500});
    check(first == FuzzTraits::tcpRtoMin - std::chrono::milliseconds{150},
          "the SYN goes again tcpRtoMin after the first reset, not later for the second ("
            + shown(first) + " after the second)");
    auto again = segment(peerPort, syn->sport, 300, iss - 1000U, tcp_flag::ack, 65535);
    deliver(stack, again);
    auto const second = nextSyn(std::chrono::milliseconds{5000});
    check(second && *second >= 2 * FuzzTraits::tcpRtoStart - std::chrono::milliseconds{10},
          "after a retransmission another bad ACK waits out the backed-off timer (after "
            + shown(second) + ")");
    auto synAck
      = segment(peerPort, syn->sport, 5000, iss + 1U, tcp_flag::syn | tcp_flag::ack, 65535);
    deliver(stack, synAck);
    check(c->state == TcpState::established, "and the SYN-ACK of our SYN establishes");
}

// And so when that reset is held back by its budget (tcpResetRate): the bad ACK says the peer answered the SYN from an
// old connection either way, and the SYN that goes again draws another reset from a budget that has refilled by then.
// Brought forward before the budget is asked (Tcp::processSynSent).
void testTheSynGoesAgainSoonWhenTheResetsBudgetIsSpent() {
    Board board;
    auto& link      = board.link;
    auto& stack     = link.stack;
    link.keepFrames = true;
    link.lastFrame.clear();
    auto const* c   = stack.tcp.connect(inFamily(peerIp), peerPort, FuzzClock::now());
    auto const  syn = lastTcpSegment(link.lastFrame);
    if(c == nullptr || !syn) {
        check(false, "precondition: a connect and its SYN");
        return;
    }
    board.tick(std::chrono::milliseconds{100});
    // The budget spent by segments for no connection: an acknowledgement each, from ports nothing is open on.
    for(std::uint32_t i = 0; i <= FuzzTraits::tcpResetRate.count; ++i) {
        auto stray = segment(static_cast<std::uint16_t>(9000 + i),
                             syn->sport,
                             300,
                             12345,
                             tcp_flag::ack,
                             65535);
        deliver(stack, stray);
    }
    auto const limited = stack.host.stats.tcpResetsRateLimited;
    auto       old     = segment(peerPort, syn->sport, 300, syn->seq - 1000U, tcp_flag::ack, 65535);
    deliver(stack, old);
    check(c->state == TcpState::synSent && stack.host.stats.tcpResetsRateLimited == limited + 1U,
          "precondition: an old connection's acknowledgement 100 ms on, its reset held back by the "
          "budget");
    std::size_t                              seen = link.frames.size();
    std::optional<std::chrono::milliseconds> at;
    for(std::chrono::milliseconds ms{10}; ms <= std::chrono::milliseconds{1500} && !at;
        ms += std::chrono::milliseconds{10})
    {
        board.tick(std::chrono::milliseconds{10});
        for(; seen < link.frames.size(); ++seen) {
            auto const s = lastTcpSegment(link.frames[seen]);
            if(s && (s->flags & tcp_flag::syn) != 0) { at = ms; }
        }
    }
    check(at == FuzzTraits::tcpRtoMin,
          "the SYN goes again tcpRtoMin after it all the same (after "
            + (at ? std::to_string(at->count()) + " ms" : std::string{"none"}) + ")");
}

// --------------------------------------------------------- SYN retransmission

// "0, 1000, 3000 ms": the times of a check's message.
std::string listed(std::vector<std::chrono::milliseconds> const& times) {
    std::string text;
    for(auto const at : times) {
        if(!text.empty()) { text += ", "; }
        text += std::to_string(at.count());
    }
    return (text.empty() ? std::string{"none"} : text) + " ms";
}

std::string listed(std::optional<std::chrono::milliseconds> at) {
    return at ? std::to_string(at->count()) + " ms" : std::string{"never"};
}

// An open nobody answers, walked in steps of 10 ms: when each SYN left and when the open ended, from the first SYN
// on. `answer` sees each SYN as it leaves and may deliver something to the stack at that instant.
struct UnansweredOpen {
    std::vector<std::chrono::milliseconds>   synTimes;
    std::optional<std::chrono::milliseconds> endedAt;
    TcpState                                 state{TcpState::synSent};
    bool                                     aborted{false};
    TcpCloseReason                           reason{TcpCloseReason::none};
};

template<typename Answer>
UnansweredOpen walkAnUnansweredOpen(Board& board,
                                    Answer answer) {
    using namespace std::chrono_literals;
    auto& link           = board.link;
    link.keepFrames      = true;
    auto const     start = FuzzClock::now();
    auto const*    c     = link.stack.tcp.connect(inFamily(peerIp), peerPort, start);
    UnansweredOpen walk;
    if(c == nullptr) { return walk; }
    auto const since = [&] {
        return std::chrono::duration_cast<std::chrono::milliseconds>(FuzzClock::now() - start);
    };
    std::size_t seen    = 0;
    auto const  collect = [&] {
        for(; seen < link.frames.size(); ++seen) {
            auto const s = lastTcpSegment(link.frames[seen]);
            if(s && (s->flags & tcp_flag::syn)) {
                walk.synTimes.push_back(since());
                answer(*s);
            }
        }
    };
    collect();   // the SYN connect() sent
    while(since() < 300s && !walk.endedAt) {
        board.tick(10ms);
        collect();
        if(c->state != TcpState::synSent) {
            walk.endedAt = since();
            walk.state   = c->state;
            walk.aborted = c->aborted();
            walk.reason  = c->reason();
        }
    }
    return walk;
}

void testTheSynIsRetransmittedWithBackoffThenGivenUp() {
    using namespace std::chrono_literals;
    Board       board;
    auto const  walk     = walkAnUnansweredOpen(board, [](WireSegment const&) {});
    auto const& synTimes = walk.synTimes;
    check(synTimes.size() >= 3,
          "the SYN is retransmitted (" + std::to_string(synTimes.size()) + " retransmissions)");
    bool doubling = synTimes.size() >= 3;
    for(std::size_t i = 2; i < synTimes.size(); ++i) {
        auto const prev = synTimes[i - 1] - synTimes[i - 2];
        auto const cur  = synTimes[i] - synTimes[i - 1];
        // Doubling until the RTO ceiling, then flat.
        if(cur < prev * 2 - 20ms && cur < FuzzTraits::tcpRtoMax - 20ms) { doubling = false; }
    }
    check(doubling, "with exponential backoff up to tcpRtoMax");
    // RFC 6298 section 2.5: a ceiling only "at least 60 seconds". Under the
    // old 8 s one the gaps went 1, 2, 4, 8, 8, 8 s.
    std::chrono::milliseconds longest{0};
    for(std::size_t i = 1; i < synTimes.size(); ++i) {
        longest = std::max(longest, synTimes[i] - synTimes[i - 1]);
    }
    check(longest >= 32s,
          "the backoff goes past 8 s: the longest gap is " + std::to_string(longest.count())
            + " ms");
    check(walk.state == TcpState::closed, "and gives up after tcpMaxRetries");
    check(walk.aborted, "reporting an abort");
    check(synTimes.size() <= FuzzTraits::tcpMaxRetries + 1U, "without exceeding the retry budget");
    // RFC 9293 section 3.8.3: "R2 for a SYN segment MUST be set large enough to provide retransmission of the
    // segment for at least 3 minutes" (MUST-23). The timer starts at tcpRtoStart (1 s) and doubles up to tcpRtoMax
    // (60 s); the open is given up at the timeout after the eighth retransmission (tcpMaxRetries). At six the last
    // SYN left after 63 s and the open was given up at 123 s. The user timeout (tcpUserTimeout, 120 s) has no say in
    // SYN-SENT: only data owed is its business (Tcp::withinUserTimeout).
    std::vector<std::chrono::milliseconds> const
      expected{0s, 1s, 3s, 7s, 15s, 31s, 63s, 123s, 183s};
    check(synTimes == expected,
          "the SYN leaves at 0, 1, 3, 7, 15, 31, 63, 123 and 183 s: at " + listed(synTimes));
    check(synTimes.size() >= 2 && synTimes.back() - synTimes.front() >= 3min,
          "the SYN is sent for at least 3 minutes: at " + listed(synTimes));
    check(walk.endedAt == 243s && walk.reason == TcpCloseReason::connectTimeout,
          "and the open is given up 243 s after the first SYN, as connect_timeout: after "
            + listed(walk.endedAt));
    check(board.link.stack.host.stats.neighborResolutionFailed == 0,
          "a peer whose hardware address is known counts as no unresolved neighbour");
}

// MUST-23 against a sender off the path. An unacceptable ACK in SYN-SENT brings the SYN forward to tcpRtoMin
// (Tcp::processSynSent) - only while nothing has been retransmitted. A forger that answers every SYN so moves the
// first retransmission from 1 s to 0.2 s and none after it: the SYN still goes for three minutes, the last 182.2 s
// after the first, and the open is given up at 242.2 s. Brought forward every time, the eight retransmissions all
// went within two seconds of the first SYN.
void testAForgedAnswerToEverySynLeavesItsThreeMinutes() {
    using namespace std::chrono_literals;
    Board      board;
    auto&      stack = board.link.stack;
    auto const walk  = walkAnUnansweredOpen(board, [&](WireSegment const& syn) {
        auto forged = segment(peerPort, syn.sport, 300, syn.seq - 1000U, tcp_flag::ack, 65535);
        deliver(stack, forged);
    });
    std::vector<std::chrono::milliseconds> const
      expected{0ms, 200ms, 2200ms, 6200ms, 14200ms, 30200ms, 62200ms, 122200ms, 182200ms};
    check(walk.synTimes == expected,
          "a forged ACK after every SYN brings the first retransmission forward only: at "
            + listed(walk.synTimes));
    check(walk.synTimes.size() >= 2 && walk.synTimes.back() - walk.synTimes.front() >= 3min,
          "the SYN is sent for at least 3 minutes whatever a forger answers");
    check(walk.endedAt == 242200ms && walk.reason == TcpCloseReason::connectTimeout,
          "and the open is given up 242.2 s after the first SYN, as connect_timeout: after "
            + listed(walk.endedAt));
}

// The SYN|ACK of a handshake in the listen backlog is a SYN segment as well (MUST-23) and is resent on the same
// count (Tcp::retransmitHalfOpen, tcpMaxRetries) from tcpRtoStart: sent at 0, 1, 3, 7, 15, 31, 63, 123 and 183 s,
// and at 243 s the half-open is given up with <SEQ=ISS+1><ACK=IRS+1><CTL=RST,ACK> and leaves the backlog. At six
// retries the last SYN|ACK left after 63 s and the half-open was given up at 123 s.
void testAnUnansweredSynAckIsGivenUpLikeAnUnansweredSyn() {
    using namespace std::chrono_literals;
    Board board;
    auto& link      = board.link;
    auto& stack     = link.stack;
    link.keepFrames = true;
    (void)stack.tcpListen(8080);
    auto const start    = FuzzClock::now();
    auto const timedOut = stack.host.stats.tcpHalfOpenTimeouts;
    auto       syn      = segment(40000, 8080, 700, 0, tcp_flag::syn, 65535);
    deliver(stack, syn);
    auto const* half = findHalfOpen(stack, 40000, 8080);
    if(half == nullptr) {
        check(false, "precondition: the SYN waits in the backlog");
        return;
    }
    Seq const                                iss = half->iss;
    std::vector<std::chrono::milliseconds>   synAckTimes;
    std::optional<std::chrono::milliseconds> resetAt;
    std::optional<std::chrono::milliseconds> goneAt;
    bool                                     resetRight = false;
    auto const                               since      = [&] {
        return std::chrono::duration_cast<std::chrono::milliseconds>(FuzzClock::now() - start);
    };
    std::size_t seen    = 0;
    auto const  collect = [&] {
        for(; seen < link.frames.size(); ++seen) {
            auto const s = lastTcpSegment(link.frames[seen]);
            if(!s) { continue; }
            if(s->flags == (tcp_flag::syn | tcp_flag::ack)) { synAckTimes.push_back(since()); }
            if((s->flags & tcp_flag::rst) != 0 && !resetAt) {
                resetAt    = since();
                resetRight = s->flags == (tcp_flag::rst | tcp_flag::ack)
                          && s->seq == (iss + 1U).value() && s->ack == 701U;
            }
        }
    };
    collect();   // the SYN|ACK the SYN drew
    while(since() < 300s && !goneAt) {
        board.tick(10ms);
        collect();
        if(findHalfOpen(stack, 40000, 8080) == nullptr) { goneAt = since(); }
    }
    std::vector<std::chrono::milliseconds> const
      expected{0s, 1s, 3s, 7s, 15s, 31s, 63s, 123s, 183s};
    check(synAckTimes == expected,
          "a SYN|ACK nobody acknowledges leaves at 0, 1, 3, 7, 15, 31, 63, 123 and 183 s: at "
            + listed(synAckTimes));
    // The reset is <SEQ=ISS+1><ACK=IRS+1><CTL=RST,ACK>, as an abort from SYN-RECEIVED sends it.
    check(goneAt == 243s && resetAt == 243s && resetRight,
          "and the half-open is given up 243 s after the first, with a reset: after "
            + listed(goneAt));
    check(stack.host.stats.tcpHalfOpenTimeouts == timedOut + 1U,
          "counted once as a half-open timeout");
}

// ---------------------------------------------------------- simultaneous open

void testSimultaneousOpen() {
    // RFC 9293 section 3.5, figure 7: both sides SYN, both answer SYN-ACK,
    // both establish. Rare in practice, required by the state machine.
    Board board;
    auto& link  = board.link;
    auto& stack = link.stack;
    link.lastFrame.clear();
    auto const* c = stack.tcp.connect(inFamily(peerIp), peerPort, FuzzClock::now());
    if(c == nullptr) {
        check(false, "precondition");
        return;
    }
    auto const ourSyn = lastTcpSegment(link.lastFrame);
    if(!ourSyn) {
        check(false, "precondition: the SYN went on the wire");
        return;
    }

    auto peerSyn = segment(peerPort, ourSyn->sport, 7000, 0, tcp_flag::syn, 4096);
    deliver(stack, peerSyn);
    check(c->state == TcpState::synReceived, "a bare SYN in SYN_SENT moves to SYN_RECEIVED");
    auto const synack = lastTcpSegment(link.lastFrame);
    check(synack.has_value() && synack->flags == (tcp_flag::syn | tcp_flag::ack),
          "and we answer with a SYN-ACK");
    check(synack.has_value() && synack->seq == c->iss.value() && synack->ack == 7001,
          "repeating our ISS and acknowledging theirs");
    check(c->sndWnd == 4096, "the peer's window is recorded from its SYN");

    auto peerSynack = segment(peerPort,
                              ourSyn->sport,
                              7000,
                              (c->iss + 1).value(),
                              tcp_flag::syn | tcp_flag::ack,
                              4096);
    deliver(stack, peerSynack);
    check(c->state == TcpState::established, "their SYN-ACK establishes the connection");
}

// The peer's SYN-ACK of a simultaneous open is a SYN too: its sequence number is the peer's ISS, taken by the SYN,
// and what it carries begins one past it, at RCV.NXT. SYN-RECEIVED handed it on as if the SYN took no number, so its
// first octet was cut off as one already received. And a SYN-ACK at another ISS established the connection just
// the same; RFC 9293 section 3.10.7.4 (fourth, SYN-RECEIVED of an active open: "handle per the directions for
// synchronized states") and RFC 5961 section 4.2 have it challenged. fuzz_tcp found the first from the octets the
// application read.
void testTheSynAckOfASimultaneousOpenIsTakenAsASyn() {
    for(bool const elsewhere : {false, true}) {
        Board board;
        auto& link  = board.link;
        auto& stack = link.stack;
        link.lastFrame.clear();
        auto* c = stack.tcp.connect(inFamily(peerIp), peerPort, FuzzClock::now());
        if(c == nullptr) {
            check(false, "precondition");
            return;
        }
        auto const ourSyn = lastTcpSegment(link.lastFrame);
        if(!ourSyn) {
            check(false, "precondition: the SYN went on the wire");
            return;
        }
        auto peerSyn = segment(peerPort, ourSyn->sport, 7000, 0, tcp_flag::syn, 4096);
        deliver(stack, peerSyn);
        check(c->state == TcpState::synReceived, "precondition: SYN-RECEIVED");

        std::vector<std::byte> const data{std::byte{'h'},
                                          std::byte{'e'},
                                          std::byte{'l'},
                                          std::byte{'l'},
                                          std::byte{'o'}};
        auto const                   before = stack.host.stats.tcpChallengeAcks;
        auto peerSynack                     = segment(peerPort,
                                                      ourSyn->sport,
                                                      elsewhere ? 9000 : 7000,
                                                      (c->iss + 1).value(),
                                                      tcp_flag::syn | tcp_flag::ack | tcp_flag::psh,
                                                      4096,
                                                      data);
        deliver(stack, peerSynack);
        if(!elsewhere) {
            std::array<std::byte, 8> got{};
            auto const               read = c->receive(got);
            check(c->state == TcpState::established && asPeerCounts(c->rcvNxt) == 7006
                    && read.size() == 5 && std::equal(read.begin(), read.end(), data.begin()),
                  "the data on their SYN-ACK begins one past their SYN: all five octets, in order");
        } else {
            check(c->state == TcpState::synReceived
                    && stack.host.stats.tcpChallengeAcks == before + 1 && c->available() == 0,
                  "a SYN-ACK at another ISS is challenged, and establishes nothing");
        }
    }
}

// A SYN-ACK at the peer's ISS that acknowledges anything but our SYN is a SYN on the connection as much as one at
// another ISS: challenged (RFC 9293 section 3.10.7.4, fourth step; RFC 5961 section 4.2), as Linux does. The fifth
// step's <SEQ=SEG.ACK><CTL=RST> is for an ACK alone - sent for a SYN-ACK, its sequence number was one the SYN-ACK
// chose.
void testASynAckWithAnotherAcknowledgementIsChallengedNotReset() {
    Board board;
    auto& link  = board.link;
    auto& stack = link.stack;
    link.lastFrame.clear();
    auto* c = stack.tcp.connect(inFamily(peerIp), peerPort, FuzzClock::now());
    if(c == nullptr) {
        check(false, "precondition");
        return;
    }
    auto const ourSyn = lastTcpSegment(link.lastFrame);
    if(!ourSyn) {
        check(false, "precondition: the SYN went on the wire");
        return;
    }
    auto peerSyn = segment(peerPort, ourSyn->sport, 7000, 0, tcp_flag::syn, 4096);
    deliver(stack, peerSyn);
    check(c->state == TcpState::synReceived, "precondition: SYN-RECEIVED");

    auto const challenges = stack.host.stats.tcpChallengeAcks;
    auto const resets     = stack.host.stats.tcpResetsSent;
    link.lastFrame.clear();
    auto synack = segment(peerPort,
                          ourSyn->sport,
                          7000,
                          (c->iss + 5).value(),
                          tcp_flag::syn | tcp_flag::ack,
                          4096);
    deliver(stack, synack);
    auto const answer = lastTcpSegment(link.lastFrame);
    check(c->state == TcpState::synReceived && stack.host.stats.tcpChallengeAcks == challenges + 1
            && stack.host.stats.tcpResetsSent == resets && answer
            && (answer->flags & tcp_flag::rst) == 0,
          "a SYN-ACK acknowledging what we never sent is challenged, not reset");
}

// A SYN alone in SYN-RECEIVED of a simultaneous open is handled "per the directions for synchronized states" (RFC 9293
// section 3.10.7.4, fourth step): a challenge ACK, whatever its sequence number (RFC 5961 section 4.2), and nothing
// changes - as Linux's tcp_validate_incoming answers a SYN in SYN_RECV. One at another ISS was counted as a repeat of
// the peer's SYN and dropped unanswered; the repeat itself, wholly behind RCV.NXT, is owed an acknowledgement too
// (section 3.10.7.4, first step).
void testASynAloneInTheSynReceivedOfASimultaneousOpenIsChallenged() {
    for(std::uint32_t const at : {9000U, 7000U}) {
        Board board;
        auto& link  = board.link;
        auto& stack = link.stack;
        link.lastFrame.clear();
        auto* c = stack.tcp.connect(inFamily(peerIp), peerPort, FuzzClock::now());
        if(c == nullptr) {
            check(false, "precondition");
            return;
        }
        auto const ourSyn = lastTcpSegment(link.lastFrame);
        if(!ourSyn) {
            check(false, "precondition: the SYN went on the wire");
            return;
        }
        auto peerSyn = segment(peerPort, ourSyn->sport, 7000, 0, tcp_flag::syn, 4096);
        deliver(stack, peerSyn);
        check(c->state == TcpState::synReceived, "precondition: SYN-RECEIVED");

        auto const challenges = stack.host.stats.tcpChallengeAcks;
        auto const repeats    = stack.host.stats.tcpDuplicateSyns;
        link.lastFrame.clear();
        auto again = segment(peerPort, ourSyn->sport, at, 0, tcp_flag::syn, 4096);
        deliver(stack, again);
        auto const answer = lastTcpSegment(link.lastFrame);
        check(answer && answer->flags == tcp_flag::ack && answer->seq == (c->iss + 1U).value()
                && answer->ack == 7001,
              at == 7000 ? "the peer's SYN again: answered <SEQ=SND.NXT><ACK=RCV.NXT><CTL=ACK>"
                         : "a SYN at another ISS: answered <SEQ=SND.NXT><ACK=RCV.NXT><CTL=ACK>");
        check(stack.host.stats.tcpChallengeAcks == challenges + 1
                && stack.host.stats.tcpDuplicateSyns == repeats + 1,
              "a challenge ACK, and the SYN counted in SYN-RECEIVED");
        check(c->state == TcpState::synReceived && asPeerCounts(c->rcvNxt) == 7001,
              "and nothing changes: still SYN-RECEIVED, RCV.NXT where the first SYN put it");

        auto peerSynack = segment(peerPort,
                                  ourSyn->sport,
                                  7000,
                                  (c->iss + 1U).value(),
                                  tcp_flag::syn | tcp_flag::ack,
                                  4096);
        deliver(stack, peerSynack);
        check(c->state == TcpState::established,
              "the peer's SYN-ACK establishes the connection after it");
    }
}

// And its window is a SYN's: RFC 7323 section 2.2, "The window field in a segment where the SYN bit is set (i.e., a
// <SYN> or <SYN,ACK>) MUST NOT be scaled." SYN-RECEIVED took it scaled by the shift the peer's SYN had offered - 4096
// read as half a megabyte - and the window update of the same segment did it again once the SYN was stripped.
void testTheSynAckOfASimultaneousOpenCarriesAnUnscaledWindow() {
    Board board;
    auto& link  = board.link;
    auto& stack = link.stack;
    link.lastFrame.clear();
    auto* c = stack.tcp.connect(inFamily(peerIp), peerPort, FuzzClock::now());
    if(c == nullptr) {
        check(false, "precondition");
        return;
    }
    auto const ourSyn = lastTcpSegment(link.lastFrame);
    if(!ourSyn) {
        check(false, "precondition: the SYN went on the wire");
        return;
    }
    // MSS 1460, then NOP and window scale 7 (RFC 7323 section 2.2: kind 3, length 3).
    auto options = mssOption(1460);
    options.insert(options.end(), {std::byte{1}, std::byte{3}, std::byte{3}, std::byte{7}});
    auto peerSyn = segmentWithOptions(peerPort,
                                      ourSyn->sport,
                                      7000,
                                      0,
                                      tcp_flag::syn,
                                      4096,
                                      std::span<std::byte const>{options});
    deliver(stack, peerSyn);
    check(c->state == TcpState::synReceived && c->wscaleOk && c->sndWnd == 4096,
          "precondition: SYN-RECEIVED, scaling agreed, the SYN's window taken as it is");

    auto peerSynack = segmentWithOptions(peerPort,
                                         ourSyn->sport,
                                         7000,
                                         (c->iss + 1).value(),
                                         tcp_flag::syn | tcp_flag::ack,
                                         4096,
                                         std::span<std::byte const>{options});
    deliver(stack, peerSynack);
    check(c->state == TcpState::established && c->sndWnd == 4096,
          "their SYN-ACK establishes the connection with the window it carries, unscaled");

    auto later = segment(peerPort, ourSyn->sport, 7001, (c->iss + 1).value(), tcp_flag::ack, 64);
    deliver(stack, later);
    check(c->sndWnd == 64U << 7U, "and the segments after it are scaled");
}

// ------------------------------------------------------------ closing paths

void testSimultaneousCloseGoesThroughClosing() {
    // RFC 9293 figure 14: we FIN, the peer FINs before acking ours, we go
    // FIN_WAIT_1 -> CLOSING -> TIME_WAIT.
    Board board;
    auto& link  = board.link;
    auto& stack = link.stack;
    auto* c     = connectAndEstablish(link, peerPort, 9000);
    if(c == nullptr) {
        check(false, "precondition");
        return;
    }
    c->close();
    link.lastFrame.clear();
    stack.tcp.service(FuzzClock::now());
    auto const fin = lastTcpSegment(link.lastFrame);
    check(fin.has_value() && ((fin->flags & tcp_flag::fin) != 0), "close() sends a FIN");
    check(c->state == TcpState::finWait1, "FIN_WAIT_1");

    // The peer's FIN, acknowledging only our data (none), not our FIN.
    auto peerFin = segment(peerPort,
                           c->localPort,
                           9001,
                           (c->iss + 1).value(),
                           tcp_flag::fin | tcp_flag::ack,
                           65535);
    deliver(stack, peerFin);
    check(c->state == TcpState::closing, "a FIN that does not ack ours: CLOSING");
    auto const ack = lastTcpSegment(link.lastFrame);
    check(ack.has_value() && ack->ack == 9002, "their FIN is acknowledged");

    auto ackOurs
      = segment(peerPort, c->localPort, 9002, (c->iss + 2).value(), tcp_flag::ack, 65535);
    deliver(stack, ackOurs);
    check(c->state == TcpState::timeWait, "the ack of our FIN: TIME_WAIT");
}

// The same close, and the peer's acknowledgement of our FIN is lost - it sends its FIN again, now acknowledging ours
// (RFC 9293 figure 14: <SEQ=300><ACK=101><CTL=ACK,FIN> after the crossing FINs). That segment ends at RCV.NXT: table 6
// refuses it, and refused whole, the acknowledgement on it was lost and CLOSING waited for our FIN's retransmission
// timer. Taken for its acknowledgement as Linux (tcp_sequence: it does not end before RCV.WUP) and BSD
// (tcp_do_segment: the duplicate FIN trimmed, TF_ACKNOW) take it: TIME-WAIT at once, and the FIN acknowledged again.
void testAFinSentAgainThatAcknowledgesOursEndsClosing() {
    Board board;
    auto& link  = board.link;
    auto& stack = link.stack;
    auto* c     = connectAndEstablish(link, peerPort, 9050);
    if(c == nullptr) {
        check(false, "precondition");
        return;
    }
    c->close();
    stack.tcp.service(FuzzClock::now());
    auto peerFin = segment(peerPort,
                           c->localPort,
                           9051,
                           (c->iss + 1).value(),
                           tcp_flag::fin | tcp_flag::ack,
                           65535);
    deliver(stack, peerFin);
    check(c->state == TcpState::closing, "precondition: crossing FINs, CLOSING");
    board.tick(std::chrono::milliseconds{50});

    link.transmitted = 0;
    auto again       = segment(peerPort,
                               c->localPort,
                               9051,
                               (c->iss + 2).value(),
                               tcp_flag::fin | tcp_flag::ack,
                               65535);
    deliver(stack, again);
    auto const reply = lastTcpSegment(link.lastFrame);
    check(c->state == TcpState::timeWait,
          "the peer's FIN again, acknowledging ours: TIME_WAIT at once");
    check(link.transmitted == 1 && reply && reply->flags == tcp_flag::ack && reply->ack == 9052,
          "and its FIN is acknowledged again");
}

void testTimeWaitReacksARetransmittedFin() {
    Board board;
    auto& link  = board.link;
    auto& stack = link.stack;
    auto* c     = connectAndEstablish(link, peerPort, 9100);
    if(c == nullptr) {
        check(false, "precondition");
        return;
    }
    c->close();
    stack.tcp.service(FuzzClock::now());
    auto ackFin = segment(peerPort, c->localPort, 9101, (c->iss + 2).value(), tcp_flag::ack, 65535);
    deliver(stack, ackFin);
    check(c->state == TcpState::finWait2, "FIN_WAIT_2 once our FIN is acked");
    auto peerFin = segment(peerPort,
                           c->localPort,
                           9101,
                           (c->iss + 2).value(),
                           tcp_flag::fin | tcp_flag::ack,
                           65535);
    deliver(stack, peerFin);
    check(c->state == TcpState::timeWait, "TIME_WAIT after theirs");

    link.transmitted = 0;
    deliver(stack, peerFin);   // our ACK was lost; they retransmit
    auto const re = lastTcpSegment(link.lastFrame);
    check(link.transmitted == 1 && re && re->ack == 9102,
          "a retransmitted FIN in TIME_WAIT is acknowledged again");
    link.tick(FuzzTraits::tcpTimeWait / 2);
    check(c->state == TcpState::timeWait, "and the 2MSL timer was restarted");
    link.tick(FuzzTraits::tcpTimeWait);
    check(c->state == TcpState::closed, "then it closes");
}

void testARetransmittedFinInCloseWaitIsAcked() {
    // Peer FINs, we ACK, our ACK is lost, the peer retransmits its
    // bare FIN. RFC 9293 section 3.10.7.4: any segment not at RCV.NXT gets an
    // ACK. Without it the peer retransmits the FIN to exhaustion.
    Board       board;
    auto&       link  = board.link;
    auto&       stack = link.stack;
    auto const* c     = connectAndEstablish(link, peerPort, 9200);
    if(c == nullptr) {
        check(false, "precondition");
        return;
    }
    auto peerFin = segment(peerPort,
                           c->localPort,
                           9201,
                           (c->iss + 1).value(),
                           tcp_flag::fin | tcp_flag::ack,
                           65535);
    deliver(stack, peerFin);
    check(c->state == TcpState::closeWait, "CLOSE_WAIT after the peer's FIN");
    link.transmitted = 0;
    deliver(stack, peerFin);
    auto const re = lastTcpSegment(link.lastFrame);
    check(link.transmitted == 1 && re && re->ack == 9202 && ((re->flags & tcp_flag::ack) != 0),
          "a retransmitted FIN in CLOSE_WAIT draws an ACK");
}

// --------------------------------------------------- half-close receive side

void testDelayedAcksAndWindowUpdatesRunInFinWait() {
    // After close() we may still RECEIVE (FIN_WAIT_1/2, RFC 9293
    // section 3.10.7.4 processes data there), but the delayed-ACK expiry and
    // the receiver window-update rule ran only for ESTABLISHED/CLOSE_WAIT. A
    // peer streaming into a half-closed connection saw its small segments
    // acknowledged only on the 2*MSS rule, and once it filled our window it
    // was never told the window reopened - a deadlock until the FIN_WAIT_2
    // timer fired.
    Board board;
    auto& link  = board.link;
    auto& stack = link.stack;
    auto* c     = connectAndEstablish(link, peerPort, 2000, nullptr, 1460, 65535);
    if(c == nullptr) {
        check(false, "precondition");
        return;
    }
    c->close();
    stack.tcp.service(FuzzClock::now());
    auto ackFin = segment(peerPort, c->localPort, 2001, (c->iss + 2).value(), tcp_flag::ack, 65535);
    deliver(stack, ackFin);
    check(c->state == TcpState::finWait2, "half-closed: FIN_WAIT_2");

    // A small segment: the ACK is delayed, and must come out on the timer.
    std::vector<std::byte> const small(10, std::byte{0x31});
    link.keepFrames = true;
    link.frames.clear();
    link.transmitted = 0;
    auto s1          = segment(peerPort,
                               c->localPort,
                               2001,
                               (c->iss + 2).value(),
                               tcp_flag::ack,
                               65535,
                               std::span<std::byte const>{small});
    deliver(stack, s1);
    check(tcpSegments(link) == 0, "a lone small segment in FIN_WAIT_2 is not acknowledged at once");
    link.tick(FuzzTraits::tcpDelayedAck + std::chrono::milliseconds{5});
    check(tcpSegments(link) == 1, "the delayed ACK fires in FIN_WAIT_2");
    std::vector<std::byte> drained(small.size());
    (void)c->receive(std::span<std::byte>{drained});

    // Fill the window, drain it, and expect an update.
    std::size_t const            window = c->receiveSpace();
    std::vector<std::byte> const big(window, std::byte{0x32});
    std::uint32_t                seq = 2011;
    std::size_t                  at  = 0;
    while(at < big.size()) {
        auto const n   = std::min<std::size_t>(1460, big.size() - at);
        auto       seg = segment(peerPort,
                                 c->localPort,
                                 seq,
                                 (c->iss + 2).value(),
                                 tcp_flag::ack,
                                 65535,
                                 std::span<std::byte const>{big}.subspan(at, n));
        deliver(stack, seg);
        seq += static_cast<std::uint32_t>(n);
        at += n;
    }
    stack.tcp.service(FuzzClock::now());
    link.tick(FuzzTraits::tcpDelayedAck + std::chrono::milliseconds{5});
    check(c->receiveSpace() == 0, "the peer has filled our window");
    auto const beforeDrain = lastTcpSegment(link.lastFrame);
    check(beforeDrain.has_value() && beforeDrain->window == 0, "and was told it is zero");

    std::vector<std::byte> sink(window);
    (void)c->receive(std::span<std::byte>{sink});
    link.frames.clear();
    link.tick(std::chrono::milliseconds{1});
    bool updateSeen = false;
    for(auto const& f : link.frames) {
        auto const w = lastTcpSegment(f);
        if(w && w->window > 0) { updateSeen = true; }
    }
    check(updateSeen, "draining the ring in FIN_WAIT_2 sends a window update");
}

// ------------------------------------------------------ keepalive and persist

void testKeepaliveDoesNotProbeWhileDataIsInFlight() {
    // A probe is an ACK for a byte already sent; with data
    // outstanding the peer answers it with a duplicate ACK, three probes made
    // three duplicates, and fast retransmit halved cwnd with no loss at all.
    // While data is in flight the RTO is the liveness check; the probe is
    // for an idle connection.
    Board board;
    auto& link  = board.link;
    auto& stack = link.stack;
    auto* c     = connectAndEstablish(link, peerPort, 2100);
    if(c == nullptr) {
        check(false, "precondition");
        return;
    }
    std::vector<std::byte> const out(100, std::byte{0x45});
    (void)c->send(std::span<std::byte const>{out});
    stack.tcp.service(FuzzClock::now());
    check(c->sndNxt != c->sndUna, "data is in flight");
    // Retransmissions will go out; count only probes (ACK at snd_nxt-1, no data).
    link.keepFrames   = true;
    auto const before = link.frames.size();
    for(int i = 0; i < 8; ++i) { board.tick(FuzzTraits::tcpKeepaliveIdle / 4); }
    std::size_t probes = 0;
    for(std::size_t i = before; i < link.frames.size(); ++i) {
        auto const s = lastTcpSegment(link.frames[i]);
        if(s && s->payloadSize == 0 && s->seq == (c->sndNxt - 1).value()
           && c->state != TcpState::closed)
        {
            ++probes;
        }
    }
    check(probes == 0, "no keepalive probe is sent while data is unacknowledged");
}

// RFC 9293 section 3.8.4: "if a keep-alive mechanism is implemented it MUST NOT interpret failure to respond to
// any specific probe as a dead connection" (MUST-29), and "An implementation SHOULD send a keep-alive segment with
// no data" (SHLD-12). The one check there was - a probe goes out, and in the end the connection is given up -
// passed just as well with a give-up after the first probe nobody answered.
void testOneUnansweredKeepaliveProbeIsNotTheEnd() {
    Board board;
    auto& link = board.link;
    auto* c    = connectAndEstablish(link, peerPort, 2100);
    if(c == nullptr) {
        check(false, "precondition");
        return;
    }
    link.keepFrames      = true;
    auto const before    = link.frames.size();
    auto const probeFrom = (c->sndNxt - 1).value();
    // The probes among what was sent since: segments from one octet below SND.NXT, where an ordinary
    // acknowledgement is from SND.NXT itself. And whether any of them carried something.
    std::size_t carried = 0;
    auto const  probes  = [&] {
        std::size_t count = 0;
        carried           = 0;
        for(std::size_t i = before; i < link.frames.size(); ++i) {
            auto const sent = lastTcpSegment(link.frames[i]);
            if(sent && sent->seq == probeFrom && (sent->flags & tcp_flag::rst) == 0) {
                ++count;
                carried += sent->payloadSize;
            }
        }
        return count;
    };
    auto const second = std::chrono::milliseconds{1000};
    auto const pass   = [&](std::chrono::milliseconds time) {
        for(auto done = std::chrono::milliseconds{0}; done < time; done += second) {
            board.tick(second);
        }
    };

    pass(FuzzTraits::tcpKeepaliveIdle - second);
    check(probes() == 0, "an idle connection is left alone until tcpKeepaliveIdle has passed");
    pass(2 * second);
    check(probes() == 1 && carried == 0, "then one probe: a segment from SND.NXT - 1 with no data");
    pass(FuzzTraits::tcpKeepaliveInterval);
    check(
      probes() == 2 && c->state == TcpState::established,
      "nobody answered it: a second probe one interval later, and the connection is still there");
    // The others, each an interval apart; and only when the last of them has gone unanswered too, the end.
    pass((FuzzTraits::tcpKeepaliveProbes - 2) * FuzzTraits::tcpKeepaliveInterval);
    check(probes() == FuzzTraits::tcpKeepaliveProbes && c->state == TcpState::established,
          "tcpKeepaliveProbes probes in all, and after the last one it is still open");
    pass(FuzzTraits::tcpKeepaliveInterval);
    check(probes() == FuzzTraits::tcpKeepaliveProbes && c->state == TcpState::closed,
          "one interval after the last probe it is given up, and no probe more is sent");
}

// RFC 9293 section 3.8.4 (MUST-26): a keep-alive goes out after an interval of silence from the peer - from the last
// segment of its that was taken (Tcp::heard). On an active open its first is the SYN-ACK: counted from the open
// instead, a SYN-ACK that came after our SYN had gone out again left the keepalive due that much earlier.
void testTheKeepaliveCountsFromALateSynAck() {
    Board board;
    auto& link      = board.link;
    auto& stack     = link.stack;
    link.keepFrames = true;
    link.lastFrame.clear();
    auto const* c   = stack.tcp.connect(inFamily(peerIp), peerPort, FuzzClock::now());
    auto const  syn = lastTcpSegment(link.lastFrame);
    if(c == nullptr || !syn) {
        check(false, "precondition: an open, its SYN on the wire");
        return;
    }
    auto const second = std::chrono::milliseconds{1000};
    for(int i = 0; i < 4; ++i) { board.tick(second); }
    std::size_t syns = 0;
    for(auto const& frame : link.frames) {
        auto const s = lastTcpSegment(frame);
        syns += s && (s->flags & tcp_flag::syn) != 0 ? 1U : 0U;
    }
    check(syns == 3 && c->state == TcpState::synSent,
          "precondition: four seconds in, the SYN sent three times and unanswered");
    auto synAck
      = segment(peerPort, syn->sport, 5000, syn->seq + 1, tcp_flag::syn | tcp_flag::ack, 65535);
    deliver(stack, synAck);
    check(c->state == TcpState::established, "precondition: the late SYN-ACK establishes");
    auto const probes = [&] { return stack.host.stats.tcpKeepaliveProbes; };
    auto const before = probes();
    for(auto done = second; done < FuzzTraits::tcpKeepaliveIdle; done += second) {
        board.tick(second);
    }
    check(probes() == before,
          "no keepalive until tcpKeepaliveIdle after the SYN-ACK, the peer's first word");
    board.tick(2 * second);
    check(probes() == before + 1, "then the first");
}

// RFC 9293 section 3.7.1: "If an MSS Option is not received at connection setup, TCP implementations MUST assume a
// default send MSS of 536 (576 - 40) for IPv4 or 1220 (1280 - 60) for IPv6" (MUST-15). Many tests open without the
// option; none looked at what was assumed.
void testWithoutAnMssOptionTheDefaultIsAssumed() {
    constexpr std::uint16_t listening = 8080;
    Board                   board;
    auto&                   link = board.link;
    (void)link.stack.tcpListen(listening);
    auto* c = establish(link.stack, listening, peerPort);   // its SYN carries no option
    if(c == nullptr) {
        check(false, "precondition");
        return;
    }
    std::uint16_t const assumed = peerOverIpv6 ? std::uint16_t{1220} : std::uint16_t{536};
    check(c->mss == assumed,
          peerOverIpv6 ? "a SYN without an MSS option over IPv6: 1220 is assumed"
                       : "a SYN without an MSS option over IPv4: 536 is assumed");
    // And that is what a segment then carries (the test stack's send buffer holds 1024 octets).
    link.keepFrames = true;
    link.frames.clear();
    std::vector<std::byte> const data(1024, std::byte{0x4d});
    (void)c->send(std::span<std::byte const>{data});
    link.stack.serviceFast(FuzzClock::now());
    std::size_t first = 0;
    for(auto const& frame : link.frames) {
        if(auto const sent = lastTcpSegment(frame); sent && sent->payloadSize != 0) {
            first = sent->payloadSize;
            break;
        }
    }
    check(first == std::min<std::size_t>(assumed, 1024),
          "and the first segment of a kilobyte is no longer than that");
}

// RFC 9293 section 3.8.6.1: "A TCP receiver MUST process the RST and URG fields of all incoming segments, even when
// the receive window is zero" (MUST-66). (URG is not there at all: Tcp.md.)
void testAResetIsObeyedWhenTheReceiveWindowIsShut() {
    Board board;
    auto& link = board.link;
    auto* c    = connectAndEstablish(link, peerPort, 2100);
    if(c == nullptr) {
        check(false, "precondition");
        return;
    }
    // The application reads nothing: the buffer fills, and the window offered is zero.
    std::vector<std::byte> const data(FuzzTraits::tcpRxBytes, std::byte{0x52});
    auto                         full = segment(peerPort,
                                                c->localPort,
                                                2101,
                                                (c->iss + 1).value(),
                                                tcp_flag::ack | tcp_flag::psh,
                                                65535,
                                                std::span<std::byte const>{data});
    link.keepFrames                   = true;
    link.frames.clear();
    deliver(link.stack, full);
    board.tick(FuzzTraits::tcpDelayedAck + std::chrono::milliseconds{10});
    // The acknowledgement of it, wherever it is among what the stack sent meanwhile.
    std::optional<WireSegment> offered;
    for(auto const& frame : link.frames) {
        if(auto const sent = lastTcpSegment(frame); sent && (sent->flags & tcp_flag::ack) != 0) {
            offered = sent;
        }
    }
    check(offered.has_value() && offered->window == 0,
          "precondition: the receive buffer is full, the window zero");

    // One octet beyond RCV.NXT: with a window of zero nothing is "in the window" - and RFC 5961 section 3.2 still
    // wants a reset there challenged, not passed over: the window counts as one octet for that.
    std::uint32_t const next       = 2101 + FuzzTraits::tcpRxBytes;
    auto const          challenges = link.stack.host.stats.tcpChallengeAcks;
    auto                ahead      = segment(peerPort, c->localPort, next + 1, 0, tcp_flag::rst, 0);
    deliver(link.stack, ahead);
    check(c->state == TcpState::established && link.stack.host.stats.tcpChallengeAcks == challenges,
          "a reset beyond a shut window is not obeyed and not challenged");
    auto exact = segment(peerPort, c->localPort, next, 0, tcp_flag::rst, 0);
    deliver(link.stack, exact);
    check(c->state == TcpState::closed, "a reset at RCV.NXT is obeyed although the window is shut");
}

// RFC 9293 section 3.8.6: "a sending TCP peer MUST be robust against window shrinking, which may cause the 'usable
// window' ... to become negative" (MUST-34), and "If this happens, the sender SHOULD NOT send new data" (SHLD-15).
// Every test of a shut window had the peer acknowledge everything first; none took window back that was in use.
void testAPeerThatTakesWindowBackIsSentNothingNew() {
    Board board;
    auto& link = board.link;
    auto* c    = connectAndEstablish(link, peerPort, 2100);
    if(c == nullptr) {
        check(false, "precondition");
        return;
    }
    // Without Nagle: with it a small segment waits behind data in flight whatever the window says, and this
    // test passed with the window's own check taken out.
    c->setNodelay(true);
    // 900 octets leave into a window of 65535, and nothing of them is acknowledged.
    std::vector<std::byte> const first(900, std::byte{0x61});
    (void)c->send(std::span<std::byte const>{first});
    link.stack.serviceFast(FuzzClock::now());
    auto const flightEnd = c->sndNxt;
    check((c->sndNxt - c->sndUna) == 900, "precondition: 900 octets are in flight");

    // The peer now says its window is 200 from the same acknowledgement number: the right edge moved 700 octets
    // to the left, behind what is already on the wire.
    auto shrunk = segment(peerPort, c->localPort, 2101, (c->iss + 1).value(), tcp_flag::ack, 200);
    deliver(link.stack, shrunk);
    link.keepFrames = true;
    link.frames.clear();
    std::vector<std::byte> const more(100, std::byte{0x62});
    (void)c->send(std::span<std::byte const>{more});
    link.stack.serviceFast(FuzzClock::now());
    std::size_t newData = 0;
    for(auto const& frame : link.frames) {
        if(auto const sent = lastTcpSegment(frame);
           sent && sent->payloadSize != 0 && sent->seq == flightEnd.value())
        {
            ++newData;
        }
    }
    check(newData == 0 && c->sndNxt == flightEnd && c->state == TcpState::established,
          "the window shrank below what is in flight: nothing new is sent, and the connection is "
          "as it was");

    // And when the timer fires, what is sent again is what the window still takes. (Other frames go out
    // meanwhile - the neighbour is asked about again - so the wait is for a segment with data, bounded.)
    link.frames.clear();
    std::optional<WireSegment> again;
    for(int i = 0; i < 80 && !again; ++i) {
        board.tick(std::chrono::milliseconds{100});
        for(auto const& frame : link.frames) {
            if(auto const sent = lastTcpSegment(frame); sent && sent->payloadSize != 0 && !again) {
                again = sent;
            }
        }
    }
    check(again.has_value() && again->seq == (c->iss + 1).value() && again->payloadSize <= 200,
          "the retransmission is from SND.UNA and no longer than the window the peer left");
}

// RFC 9293 section 3.10.1: "Every passive OPEN call either creates a new connection record in LISTEN state, or it
// returns an error; it MUST NOT affect any previously created connection record" (MUST-41). And section 3.5.3:
// "TCP implementations SHOULD allow a received RST segment to include data" (SHLD-2).
void testAListenLeavesAConnectionAloneAndAResetMayCarryData() {
    Board board;
    auto& link = board.link;
    auto* c    = connectAndEstablish(link, peerPort, 2100);
    if(c == nullptr) {
        check(false, "precondition");
        return;
    }
    auto const local = c->localPort;
    auto const next  = c->sndNxt;
    // On another port, and on the very port the connection has.
    (void)link.stack.tcpListen(8080);
    (void)link.stack.tcpListen(local);
    std::vector<std::byte> const data(50, std::byte{0x70});
    auto                         in = segment(peerPort,
                                              local,
                                              2101,
                                              (c->iss + 1).value(),
                                              tcp_flag::ack | tcp_flag::psh,
                                              65535,
                                              std::span<std::byte const>{data});
    deliver(link.stack, in);
    std::array<std::byte, 64> got{};
    check(c->state == TcpState::established && c->localPort == local && c->sndNxt == next
            && c->receive(std::span<std::byte>{got}).size() == 50,
          "two passive opens later the connection is as it was, and its data arrives");

    std::vector<std::byte> const reason(20, std::byte{0x21});
    auto                         reset
      = segment(peerPort, local, 2151, 0, tcp_flag::rst, 0, std::span<std::byte const>{reason});
    deliver(link.stack, reset);
    check(c->state == TcpState::closed,
          "a reset at RCV.NXT that carries twenty octets is obeyed like any other");
}

void testThePersistBackoffIsForgottenWhenTheWindowReopens() {
    // Zero-window probes back the RTO off to tcpRtoMax; a window
    // update that reopens the window (ack == SND.UNA, so it advances nothing)
    // left it there, and the next real loss cost 8 s instead of 200 ms.
    Board board;
    auto& link  = board.link;
    auto& stack = link.stack;
    auto* c     = connectAndEstablish(link, peerPort, 2200, nullptr, 1460, /*window=*/0);
    if(c == nullptr) {
        check(false, "precondition");
        return;
    }
    std::vector<std::byte> const out(500, std::byte{0x46});
    (void)c->send(std::span<std::byte const>{out});
    // The handshake's round trip (~0 here, taken as 1 ms) is the first sample, so the first timeout is 1 ms +
    // tcpRtoMin (Congestion::rtoFromEstimate). Doubled, probes go at 0.2, 0.6, 1.4, ... 51.3 s and 102.7 s - and
    // that last backoff, 102.9 s, is cut to the 60 s ceiling. The peer answers them with its shut window - a
    // silent one would be given up by keepalive at 50 s - and all of it inside the 120 s user timeout that ends a
    // peer making no progress.
    for(int i = 0; i < 220; ++i) {
        board.tick(std::chrono::milliseconds{500});
        if(i % 10 == 9) {
            auto shut = segment(peerPort, c->localPort, 2201, c->sndUna.value(), tcp_flag::ack, 0);
            deliver(stack, shut);
        }
    }
    check(c->rto == FuzzTraits::tcpRtoMax, "persisting has backed the RTO off to the maximum");
    // The default ceiling is RFC 6298 section 2.5's floor for one, 60 s.
    check(c->rto == Millis32{60'000}, "which is 60 s");
    check(c->state == TcpState::established, "without giving the connection up");

    auto open = segment(peerPort, c->localPort, 2201, c->sndUna.value(), tcp_flag::ack, 65535);
    deliver(stack, open);
    check(c->sndWnd == 65535, "a pure window update reopens the window");
    check(c->rto < FuzzTraits::tcpRtoMax, "and the RTO returns to the estimate");
}

// The last TCP segment among frames kept (the stack's housekeeping - ARP, neighbour discovery - lies between).
std::optional<WireSegment> lastTcpAmong(std::vector<std::vector<std::byte>> const& frames) {
    std::optional<WireSegment> last;
    for(auto const& frame : frames) {
        if(auto const sent = lastTcpSegment(frame)) { last = sent; }
    }
    return last;
}

void testAZeroWindowProbeThePeerTakesIsDataItAcknowledged() {
    // RFC 9293 section 3.8.6.1: into a shut window the sender "must regularly transmit at least one octet of new
    // data". New data: when the window has in fact opened and the update that said so was lost - the case the
    // probe is for - the peer takes that octet and acknowledges it. That acknowledgement is for data we sent.
    // It used to be read as "an ACK for something not yet sent" (the probe leaves SND.NXT where it was), answered
    // with a challenge ACK and dropped, window and all: the connection probed on, each probe taken and
    // acknowledged and dropped again, until the user timeout reset it two minutes later. Seen in the simulation
    // at 5 % loss; the window update after a full receive buffer was the frame the wire lost.
    Board       board;
    auto&       link  = board.link;
    auto&       stack = link.stack;
    auto const& stats = stack.host.stats;
    auto*       c     = connectAndEstablish(link, peerPort, 2300, nullptr, 1460, /*window=*/0);
    if(c == nullptr) {
        check(false, "precondition");
        return;
    }
    std::vector<std::byte> out(500);
    for(std::size_t i = 0; i < out.size(); ++i) { out[i] = static_cast<std::byte>(i & 0xff); }
    (void)c->send(std::span<std::byte const>{out});
    auto const first = c->sndUna.value();

    // The first probe: one octet, the first of what waits.
    link.keepFrames = true;
    link.frames.clear();
    for(int i = 0; i < 30 && tcpSegments(link) == 0; ++i) {
        board.tick(std::chrono::milliseconds{100});
    }
    auto const probe = lastTcpAmong(link.frames);
    check(probe.has_value() && probe->seq == first && probe->payloadSize == 1
            && stats.tcpZeroWindowProbes == 1,
          "into the shut window goes a probe of one octet, the first that waits");

    // The peer's window had opened; it takes the octet and says so.
    auto const challenges = stats.tcpChallengeAcks;
    link.frames.clear();
    auto taken = segment(peerPort, c->localPort, 2301, first + 1, tcp_flag::ack, 65535);
    deliver(stack, taken);
    check(stats.tcpChallengeAcks == challenges,
          "the acknowledgement of the probe's octet is not answered as one for data never sent");
    check(c->sndUna.value() == first + 1 && c->sndWnd == 65535,
          "it is taken: the octet is acknowledged and the window is open");
    stack.tcp.service(FuzzClock::now());
    std::vector<std::byte> rest;
    std::uint32_t          restSeq = 0;
    for(auto const& frame : link.frames) {
        auto const sent = lastTcpSegment(frame);
        if(!sent || sent->payloadSize == 0) { continue; }
        if(rest.empty()) { restSeq = sent->seq; }
        rest.insert(rest.end(),
                    frame.end() - static_cast<std::ptrdiff_t>(sent->payloadSize),
                    frame.end());
    }
    check(restSeq == first + 1 && rest.size() == 499
            && std::equal(rest.begin(), rest.end(), out.begin() + 1),
          "and the other 499 octets follow at once, from the second on: none twice, none missing");

    auto all = segment(peerPort, c->localPort, 2301, first + 500, tcp_flag::ack, 65535);
    deliver(stack, all);
    check(c->tx.empty() && c->sndUna.value() == first + 500 && c->state == TcpState::established,
          "the peer acknowledges all of it and nothing is left to send");

    // The octet taken while the window stays shut (a receiver that had room for exactly one): the next probe
    // carries the next octet.
    Board other;
    auto* d = connectAndEstablish(other.link, peerPort, 2400, nullptr, 1460, /*window=*/0);
    if(d == nullptr) {
        check(false, "precondition");
        return;
    }
    (void)d->send(std::span<std::byte const>{out});
    auto const start      = d->sndUna.value();
    other.link.keepFrames = true;
    other.link.frames.clear();
    for(int i = 0; i < 30 && tcpSegments(other.link) == 0; ++i) {
        other.tick(std::chrono::milliseconds{100});
    }
    // One octet went out, one may be acknowledged: an acknowledgement of two is still for data never sent.
    auto const refusedBefore = other.link.stack.host.stats.tcpChallengeAcks;
    auto       tooFar = segment(peerPort, d->localPort, 2401, start + 2, tcp_flag::ack, 65535);
    deliver(other.link.stack, tooFar);
    check(d->sndUna.value() == start && d->sndWnd == 0
            && other.link.stack.host.stats.tcpChallengeAcks == refusedBefore + 1,
          "an acknowledgement one octet beyond the probe is refused as before");
    auto shut = segment(peerPort, d->localPort, 2401, start + 1, tcp_flag::ack, 0);
    deliver(other.link.stack, shut);
    other.link.frames.clear();
    for(int i = 0; i < 100 && tcpSegments(other.link) == 0; ++i) {
        other.tick(std::chrono::milliseconds{100});
    }
    auto const next = lastTcpAmong(other.link.frames);
    check(d->sndUna.value() == start + 1 && next.has_value() && next->seq == start + 1
            && next->payloadSize == 1 && d->state == TcpState::established,
          "an octet taken into a window that stays shut: the next probe carries the next octet");
}

void testAPeerThatNeverLetsUsDeliverIsGivenUpOn() {
    // RFC 9293 section 3.8.3. A peer that advertises a zero
    // window and answers every probe with another zero-window ACK is alive
    // (keepalive never fires), the persist probes do not count as retries,
    // and our send queue is full for ever. The user timeout is what ends it.
    Board board;
    auto& link  = board.link;
    auto& stack = link.stack;
    auto* c     = connectAndEstablish(link, peerPort, 2300, nullptr, 1460, /*window=*/0);
    if(c == nullptr) {
        check(false, "precondition");
        return;
    }
    std::vector<std::byte> const out(300, std::byte{0x47});
    (void)c->send(std::span<std::byte const>{out});
    link.keepFrames  = true;
    auto const start = FuzzClock::now();
    // Answer every probe with a zero-window ACK, as the hostile peer would.
    std::size_t seen = 0;
    bool        gone = false;
    while(FuzzClock::now() - start < FuzzTraits::tcpUserTimeout + std::chrono::seconds{10}) {
        board.tick(std::chrono::milliseconds{250});
        for(; seen < link.frames.size(); ++seen) {
            auto const w = lastTcpSegment(link.frames[seen]);
            if(w && !(w->flags & tcp_flag::rst) && c->state == TcpState::established) {
                auto reply
                  = segment(peerPort, c->localPort, 2301, c->sndUna.value(), tcp_flag::ack, 0);
                deliver(stack, reply);
            }
        }
        if(c->state == TcpState::closed) {
            gone = true;
            break;
        }
    }
    check(gone, "the connection is aborted once nothing has been deliverable for tcpUserTimeout");
    check(FuzzClock::now() - start >= FuzzTraits::tcpUserTimeout, "and not before");
    check(stack.host.stats.tcpUserTimeouts == 1, "counted as a user timeout");
    bool rst = false;
    for(auto const& f : link.frames) {
        auto const w = lastTcpSegment(f);
        if(w && (w->flags & tcp_flag::rst)) { rst = true; }
    }
    check(rst, "and the peer is told with a RST");

    // An IDLE connection - nothing to deliver - is not the user timeout's
    // business; it lives as long as the peer answers keepalives.
    Board       idleBoard;
    auto const* idle          = connectAndEstablish(idleBoard.link, peerPort, 2400);
    idleBoard.link.keepFrames = true;
    std::size_t seen2         = 0;
    for(int i = 0; i < 600 && idle != nullptr && idle->state == TcpState::established; ++i) {
        idleBoard.tick(std::chrono::milliseconds{250});
        for(; seen2 < idleBoard.link.frames.size(); ++seen2) {
            auto const w = lastTcpSegment(idleBoard.link.frames[seen2]);
            if(w && !(w->flags & tcp_flag::rst)) {
                auto reply = segment(peerPort,
                                     idle->localPort,
                                     2401,
                                     idle->sndNxt.value(),
                                     tcp_flag::ack,
                                     65535);
                deliver(idleBoard.link.stack, reply);
            }
        }
    }
    check(idle != nullptr && idle->state == TcpState::established,
          "an idle connection whose peer answers keepalives outlives tcpUserTimeout");
}

// The user timeout is how long sent data may stay unacknowledged (RFC 9293 section 3.8.3, RFC 5482). Its clock ran
// from the last acknowledgement that moved, or data that came in - and nothing restarted it when the connection had
// nothing outstanding. So after a quiet spell longer than the timeout, whatever was sent next counted the quiet as
// time spent waiting for its acknowledgement: the connection was reset on the first pass after the send, before any
// peer could have answered. fuzz_tcp found it on a FIN: a released connection quiet since its handshake.
void testSendingAfterAQuietSpellStartsTheUserTimeoutAfresh() {
    Board board;
    auto& link  = board.link;
    auto& stack = link.stack;
    auto* c     = connectAndEstablish(link, peerPort, 2500);
    if(c == nullptr) {
        check(false, "precondition");
        return;
    }
    // Quiet for longer than the user timeout: the peer answers the keepalives, nothing is owed either way.
    link.keepFrames  = true;
    std::size_t seen = 0;
    auto const  from = FuzzClock::now();
    while(FuzzClock::now() - from < FuzzTraits::tcpUserTimeout + std::chrono::seconds{30}) {
        board.tick(std::chrono::milliseconds{500});
        for(; seen < link.frames.size(); ++seen) {
            auto const w = lastTcpSegment(link.frames[seen]);
            if(w && !(w->flags & tcp_flag::rst) && c->state == TcpState::established) {
                auto reply
                  = segment(peerPort, c->localPort, 2501, c->sndNxt.value(), tcp_flag::ack, 65535);
                deliver(stack, reply);
            }
        }
    }
    check(c->state == TcpState::established, "precondition: still open after the quiet spell");

    std::vector<std::byte> const out(100, std::byte{0x51});
    check(c->send(std::span<std::byte const>{out}) == out.size(),
          "precondition: the data is queued");
    board.tick(std::chrono::milliseconds{1});
    board.tick(std::chrono::milliseconds{1});
    check(
      c->state == TcpState::established && stack.host.stats.tcpUserTimeouts == 0,
      "the connection lives on while the data waits a few milliseconds for its acknowledgement");
    auto ack = segment(peerPort, c->localPort, 2501, c->sndNxt.value(), tcp_flag::ack, 65535);
    deliver(stack, ack);
    check(c->state == TcpState::established && c->sndUna == c->sndNxt,
          "and the acknowledgement is taken");
}

void testTimeWaitAcceptsANewConnectionOnTheSameTuple() {
    // RFC 9293 section 3.10.7.4, TIME-WAIT: a SYN with SEG.SEQ > RCV.NXT is
    // a new incarnation and is accepted (with a fresh ISN). A client reusing
    // its source port within 2MSL used to get a challenge ACK instead, reply
    // RST, and be refused for the rest of the TIME_WAIT.
    Board board;
    auto& link  = board.link;
    auto& stack = link.stack;
    (void)stack.tcpListen(8080);
    auto* c = establish(stack, 8080, 40000, 3000);
    if(c == nullptr) {
        check(false, "precondition");
        return;
    }
    c->close();
    stack.tcp.service(FuzzClock::now());
    auto ackFin = segment(40000, 8080, 3001, c->sndNxt.value(), tcp_flag::ack, 65535);
    deliver(stack, ackFin);
    auto peerFin
      = segment(40000, 8080, 3001, c->sndNxt.value(), tcp_flag::fin | tcp_flag::ack, 65535);
    deliver(stack, peerFin);
    check(c->state == TcpState::timeWait, "TIME_WAIT");
    auto const oldIss = c->iss;

    link.tick(std::chrono::milliseconds{50});   // the ISN is clocked
    link.lastFrame.clear();
    auto syn = segment(40000, 8080, 3002 + 5000, 0, tcp_flag::syn, 65535);
    deliver(stack, syn);
    auto const* fresh = findHalfOpen(stack, 40000, 8080);
    check(fresh != nullptr && findConn(stack, 40000, 8080) == nullptr,
          "a SYN above RCV.NXT on the same tuple opens a new connection");
    auto const synack = lastTcpSegment(link.lastFrame);
    check(synack.has_value() && synack->flags == (tcp_flag::syn | tcp_flag::ack),
          "answered with a SYN-ACK");
    check(fresh != nullptr && fresh->iss != oldIss, "with a fresh ISN");
}

// ------------------------------------------------------------- TIME-WAIT (S2)
//
// The device closes first (an HTTP server, the admin port), so it is the one
// in TIME-WAIT, and the client that comes back from the same port meets it.

// NOP NOP TS(val, ecr): RFC 7323 section 3's layout, as a peer sends it.
std::vector<std::byte> timestamps(std::uint32_t tsVal,
                                  std::uint32_t tsEcr) {
    std::vector<std::byte> o(12);
    o[0] = std::byte{1};
    o[1] = std::byte{1};
    o[2] = std::byte{8};
    o[3] = std::byte{10};
    storeBigEndian<std::uint32_t>(o, 4, tsVal);
    storeBigEndian<std::uint32_t>(o, 8, tsEcr);
    return o;
}

// Passive open from `sport` (with timestamps from 1000 up when `withTs`), the
// device sends `bytes` and closes, the peer acknowledges and sends its FIN:
// the connection is in TIME-WAIT. Nothing advances the clock. `bytes` fits
// one segment (the SYN offers no MSS: 536).
template<typename Stack>
auto* reachTimeWait(Stack&        stack,
                    std::uint16_t sport,
                    std::uint32_t peerIss,
                    bool          withTs,
                    std::size_t   bytes = 0) {
    std::uint32_t tsVal = 1000;
    auto const    opts  = [&](std::uint32_t ecr) {
        return withTs ? timestamps(tsVal++, ecr) : std::vector<std::byte>{};
    };
    auto const synOpts = opts(0);
    auto       syn     = segmentWithOptions(sport,
                                            8080,
                                            peerIss,
                                            0,
                                            tcp_flag::syn,
                                            65535,
                                            std::span<std::byte const>{synOpts});
    deliver(stack, syn);
    auto const* half = findHalfOpen(stack, sport, 8080);
    if(half == nullptr) { return findConn(stack, sport, 8080); }
    auto const ackOpts = opts(0);
    auto       ack     = segmentWithOptions(sport,
                                            8080,
                                            peerIss + 1,
                                            (half->iss + 1U).value(),
                                            tcp_flag::ack,
                                            65535,
                                            std::span<std::byte const>{ackOpts});
    deliver(stack, ack);
    auto* c = findConn(stack, sport, 8080);
    if(c == nullptr) { return c; }
    if(bytes != 0) {
        std::vector<std::byte> const data(bytes, std::byte{0x54});
        (void)c->send(std::span<std::byte const>{data});
        stack.tcp.service(FuzzClock::now());
        auto const dataOpts = opts(0);
        auto       dataAck  = segmentWithOptions(sport,
                                                 8080,
                                                 peerIss + 1,
                                                 c->sndNxt.value(),
                                                 tcp_flag::ack,
                                                 65535,
                                                 std::span<std::byte const>{dataOpts});
        deliver(stack, dataAck);
    }
    c->close();
    stack.tcp.service(FuzzClock::now());
    auto const finAckOpts = opts(0);
    auto       finAck     = segmentWithOptions(sport,
                                               8080,
                                               peerIss + 1,
                                               c->sndNxt.value(),
                                               tcp_flag::ack,
                                               65535,
                                               std::span<std::byte const>{finAckOpts});
    deliver(stack, finAck);
    auto const peerFinOpts = opts(0);
    auto       peerFin     = segmentWithOptions(sport,
                                                8080,
                                                peerIss + 1,
                                                c->sndNxt.value(),
                                                tcp_flag::fin | tcp_flag::ack,
                                                65535,
                                                std::span<std::byte const>{peerFinOpts});
    deliver(stack, peerFin);
    return c;
}

void testTimeWaitIgnoresAReset() {
    // RFC 1337 section 3, fix (F1): "Ignore RST segments in TIME-WAIT state."
    // An old duplicate's RST, or a forged one, used to end TIME-WAIT at once
    // if it sat at RCV.NXT - and reopened the four-tuple to the old
    // incarnation's stray segments (hazards H1-H3, section 2).
    Board board;
    auto& link  = board.link;
    auto& stack = link.stack;
    (void)stack.tcpListen(8080);
    auto* c = reachTimeWait(stack, 40010, 3000, /*withTs=*/false);
    if(c == nullptr || c->state != TcpState::timeWait) {
        check(false, "precondition: TIME_WAIT");
        return;
    }
    auto const& stats   = stack.host.stats;
    auto const  ignored = stats.tcpTimeWaitRstIgnored;
    auto        rst     = segment(40010, 8080, asPeerCounts(c->rcvNxt), 0, tcp_flag::rst, 0);
    deliver(stack, rst);
    check(c->state == TcpState::timeWait, "a RST exactly at RCV.NXT does not end TIME-WAIT");
    auto rstAck = segment(40010,
                          8080,
                          asPeerCounts(c->rcvNxt),
                          c->sndNxt.value(),
                          tcp_flag::rst | tcp_flag::ack,
                          0);
    deliver(stack, rstAck);
    check(c->state == TcpState::timeWait, "nor does a RST|ACK");
    check(stats.tcpTimeWaitRstIgnored == ignored + 2, "both are counted");

    // What TIME-WAIT is for still works: the peer's FIN, retransmitted, is
    // acknowledged again.
    link.lastFrame.clear();
    auto finAgain = segment(40010,
                            8080,
                            asPeerCounts(c->rcvNxt) - 1,
                            c->sndNxt.value(),
                            tcp_flag::fin | tcp_flag::ack,
                            65535);
    deliver(stack, finAgain);
    auto const reply = lastTcpSegment(link.lastFrame);
    check(reply.has_value() && reply->flags == tcp_flag::ack
            && reply->ack == asPeerCounts(c->rcvNxt),
          "a retransmitted FIN is acknowledged");
    board.tick(FuzzTraits::tcpTimeWait + std::chrono::milliseconds{10});
    check(c->state == TcpState::closed, "and TIME-WAIT still ends on its own timer");
}

// RFC 9293 section 3.10.7.4, first - TIME-WAIT among its states: "If an incoming segment is not acceptable, an
// acknowledgment should be sent in reply". TIME-WAIT answered the FIN only; a peer whose acknowledgement of our FIN was
// lost probes with a keepalive or sends what it still had, and heard nothing. Linux's tcp_timewait_state_process
// answers every segment but a bare acknowledgement (or RST) at RCV.NXT (TCP_TW_ACK, rate limited); here the answer to
// an empty segment is rate limited as in every state (Tcp::refuse), and the timer restarts on the FIN only.
void testTimeWaitAnswersWhatIsNotAcceptable() {
    Board board;
    auto& link  = board.link;
    auto& stack = link.stack;
    (void)stack.tcpListen(8080);
    auto* c = reachTimeWait(stack, 40020, 3000, /*withTs=*/false);
    if(c == nullptr || c->state != TcpState::timeWait) {
        check(false, "precondition: TIME_WAIT");
        return;
    }
    auto const next     = asPeerCounts(c->rcvNxt);
    auto const deadline = c->timeWaitDeadline;
    auto const answered = [&](std::uint32_t seq, std::size_t octets) {
        std::vector<std::byte> const payload(octets, std::byte{0x41});
        auto in = segment(40020, 8080, seq, c->sndNxt.value(), tcp_flag::ack, 65535, payload);
        link.transmitted = 0;
        link.lastFrame.clear();
        deliver(stack, in);
        auto const reply = lastTcpSegment(link.lastFrame);
        return link.transmitted == 1 && reply && reply->flags == tcp_flag::ack && reply->ack == next
            && reply->seq == c->sndNxt.value();
    };
    check(!answered(next, 0) && link.transmitted == 0,
          "an acknowledgement at RCV.NXT: nothing to answer");
    check(answered(next - 1U, 0), "a keepalive behind RCV.NXT is answered with an ACK");
    check(answered(next + 5000U, 10), "data, beyond the window as after the FIN, is answered");
    check(answered(next, 10), "data at RCV.NXT, octets after the peer's FIN, is answered too");
    auto const limited = stack.host.stats.tcpOutOfWindowLimited;
    check(!answered(next + 5000U, 0) && stack.host.stats.tcpOutOfWindowLimited == limited + 1,
          "an empty one again within half a second: held back (the rate limit), and counted");
    board.tick(std::chrono::milliseconds{600});
    check(answered(next - 1U, 0), "and half a second on, answered again");
    check(c->state == TcpState::timeWait && c->timeWaitDeadline == deadline,
          "TIME-WAIT stays, its timer as it was");
    // The one thing that may arrive (RFC 9293 section 3.10.7.4, fifth): the peer's FIN again, our acknowledgement
    // of it lost - "Acknowledge it, and restart the 2 MSL timeout".
    auto fin
      = segment(40020, 8080, next - 1U, c->sndNxt.value(), tcp_flag::fin | tcp_flag::ack, 65535);
    link.transmitted = 0;
    link.lastFrame.clear();
    deliver(stack, fin);
    auto const finAck = lastTcpSegment(link.lastFrame);
    check(link.transmitted == 1 && finAck && finAck->flags == tcp_flag::ack && finAck->ack == next,
          "the peer's FIN again is acknowledged");
    check(c->state == TcpState::timeWait && deadline.set() && c->timeWaitDeadline.set()
            && c->timeWaitDeadline.at() > deadline.at(),
          "and restarts the 2 MSL timer");
}

// One SYN against a fresh TIME-WAIT: does it open the next incarnation?
// `prevTs` = the old incarnation used timestamps; `synTs` = the SYN carries
// a timestamp, `tsFromRecent` from the old incarnation's last one (TS.Recent;
// without one, the TSval itself); `seqFromRcvNxt` = its sequence number from
// RCV.NXT, one past the peer's FIN.
struct ReopenCase {
    char const*  what;
    bool         prevTs;
    bool         synTs;
    std::int32_t tsFromRecent;
    std::int32_t seqFromRcvNxt;
    bool         reopens;
};

void testTimeWaitReopensOnlyForAProvablyNewerSyn() {
    // RFC 6191 section 2, every branch. Before, a SYN reopened TIME-WAIT
    // only for SEG.SEQ > RCV.NXT, whatever its timestamp, and was otherwise
    // challenged (an ACK on the wire) - the RFC says "silently drop".
    std::array const cases{
      ReopenCase{"timestamps both ways: a higher TSval reopens, below RCV.NXT",
                 true,  true,
                 1,   -100,
                 true                                                                                          },
      ReopenCase{   "an equal TSval reopens with a sequence number at RCV.NXT",
                 true,  true,
                 0,      0,
                 true                                                                                          },
      ReopenCase{       "an equal TSval with a lower sequence number does not",  true,  true,  0,     -1, false},
      ReopenCase{             "a lower TSval does not, even far above RCV.NXT",  true,  true, -1, 100000, false},
      ReopenCase{  "no timestamp on the SYN: the sequence decides, at RCV.NXT",
                 true, false,
                 0,      0,
                 true                                                                                          },
      ReopenCase{                              "and below RCV.NXT it does not",  true, false,  0,     -1, false},
      ReopenCase{  "timestamps only on the new SYN: it reopens, below RCV.NXT",
                 false,  true,
                 7,    -50,
                 true                                                                                          },
      ReopenCase{ "no timestamps at all: a sequence number at RCV.NXT reopens",
                 false, false,
                 0,      0,
                 true                                                                                          },
      ReopenCase{                    "no timestamps at all: below it does not", false, false,  0,     -1, false},
    };
    for(auto const& one : cases) {
        Board board;
        auto& link  = board.link;
        auto& stack = link.stack;
        (void)stack.tcpListen(8080);
        auto* c = reachTimeWait(stack, 40020, 3000, one.prevTs);
        if(c == nullptr || c->state != TcpState::timeWait) {
            check(false, std::string{"precondition: TIME_WAIT for "} + one.what);
            continue;
        }
        auto const dropped = stack.host.stats.tcpTimeWaitSynDropped;
        auto const sent    = link.transmitted;
        auto const seq     = static_cast<std::uint32_t>(
          static_cast<std::int64_t>(asPeerCounts(c->rcvNxt)) + one.seqFromRcvNxt);
        std::int64_t const base  = one.prevTs ? std::int64_t{c->ts.recent.value()} : 0;
        auto const         tsVal = static_cast<std::uint32_t>(base + one.tsFromRecent);
        auto const         opts  = one.synTs ? timestamps(tsVal, 0) : std::vector<std::byte>{};
        auto               syn   = segmentWithOptions(40020,
                                                      8080,
                                                      seq,
                                                      0,
                                                      tcp_flag::syn,
                                                      65535,
                                                      std::span<std::byte const>{opts});
        deliver(stack, syn);
        bool const reopened = findHalfOpen(stack, 40020, 8080) != nullptr;
        if(one.reopens) {
            check(reopened && c->state == TcpState::closed && link.transmitted == sent + 1,
                  one.what);
        } else {
            check(!reopened && c->state == TcpState::timeWait && link.transmitted == sent
                    && stack.host.stats.tcpTimeWaitSynDropped == dropped + 1,
                  std::string{one.what} + " (dropped silently, counted)");
        }
    }
}

void testAReopenedConnectionStartsAboveTheOldOne() {
    // RFC 9293 section 3.6.1 (MAY-2): reopening from TIME-WAIT needs an ISS
    // "larger than the largest sequence number it used on the previous
    // connection incarnation". M + F of the same four-tuple is the old ISS
    // plus the 4 us ticks since - here none: 500 bytes and a close at one
    // instant - so the plain RFC 6528 ISN would restart inside the old
    // incarnation's sequence space.
    Board board;
    auto& link  = board.link;
    auto& stack = link.stack;
    (void)stack.tcpListen(8080);
    auto* c = reachTimeWait(stack, 40030, 3000, /*withTs=*/false, 500);
    if(c == nullptr || c->state != TcpState::timeWait) {
        check(false, "precondition: TIME_WAIT after a transfer");
        return;
    }
    Seq const oldIss  = c->iss;
    Seq const oldNext = c->sndNxt;   // one past our FIN
    check(oldNext == oldIss + 502U, "the old incarnation used ISS .. ISS + 501 (SYN, 500, FIN)");
    auto syn = segment(40030, 8080, asPeerCounts(c->rcvNxt) + 10, 0, tcp_flag::syn, 65535);
    deliver(stack, syn);
    auto const* half = findHalfOpen(stack, 40030, 8080);
    check(half != nullptr, "the SYN reopens it");
    check(half != nullptr && seqGeq(half->iss, oldNext),
          "with an ISS above every sequence number the old incarnation used");
}

// ------------------------------------------------------- acceptability replies

// ----------------------------------------------- TIME-WAIT under slot pressure
//
// A connection in TIME-WAIT holds its slot for one thing: to acknowledge the peer's FIN again, should our last
// acknowledgement be lost. With every slot taken the next connection - ours or a peer's - used to be refused
// while slots sat there for connections whose application had long let go: a client that closes first got
// `connections / tcpTimeWait` new connections a second, sustained. What others do about it: lwIP gives up its
// oldest TIME-WAIT connection (tcp_kill_timewait), Linux bounds their number (tcp_max_tw_buckets). RFC 9293
// section 3.6.1 asks for the full linger (MUST-13): giving one up is a stated deviation, taken only where the
// alternative is to refuse a connection.

// An active connection to `port`, closed by us first and taken through to TIME-WAIT. The application - the test -
// still holds it.
template<typename Link>
auto* activeInTimeWait(Link&         link,
                       std::uint16_t port,
                       std::uint32_t peerIss) {
    auto& stack = link.stack;
    auto* c     = connectAndEstablish(link, port, peerIss);
    if(c == nullptr) { return c; }
    c->close();
    stack.tcp.service(FuzzClock::now());
    auto ackFin
      = segment(port, c->localPort, peerIss + 1, (c->iss + 2).value(), tcp_flag::ack, 65535);
    deliver(stack, ackFin);
    auto peerFin = segment(port,
                           c->localPort,
                           peerIss + 1,
                           (c->iss + 2).value(),
                           tcp_flag::fin | tcp_flag::ack,
                           65535);
    deliver(stack, peerFin);
    return c;
}

void testAFullPoolGivesUpItsOldestReleasedTimeWait() {
    Board       board;
    auto&       link  = board.link;
    auto&       stack = link.stack;
    auto const& stats = stack.host.stats;

    // The oldest of all is one the application still holds. Then every other slot, a millisecond apart: a
    // connection in TIME-WAIT whose application has let go.
    auto*                       held = activeInTimeWait(link, 7000, 9100);
    std::vector<decltype(held)> released;
    for(std::size_t i = 1; i < FuzzTraits::tcpConnections; ++i) {
        board.tick(std::chrono::milliseconds{1});
        auto* c = activeInTimeWait(link,
                                   static_cast<std::uint16_t>(7000 + i),
                                   static_cast<std::uint32_t>(9100 + 1000 * i));
        stack.tcp.release(c);
        released.push_back(c);
    }
    bool ready = held != nullptr && held->state == TcpState::timeWait;
    for(auto const* c : released) {
        ready = ready && c != nullptr && c->state == TcpState::timeWait;
    }
    if(!ready || released.size() < 2) {
        check(false, "precondition: every slot in TIME_WAIT, all but one released");
        return;
    }
    auto const oldPort   = released.front()->localPort;
    auto const oldSndNxt = released.front()->sndNxt.value();

    link.lastFrame.clear();
    auto* fresh = stack.tcp.connect(inFamily(peerIp), 9000, FuzzClock::now());
    check(fresh != nullptr, "with every slot in TIME_WAIT a connect still gets one");
    check(fresh == released.front(), "the oldest of those nobody holds");
    check(held->state == TcpState::timeWait && held->remotePort == 7000,
          "not the still older one the application holds");
    bool younger = true;
    for(std::size_t i = 1; i < released.size(); ++i) {
        younger = younger && released[i]->state == TcpState::timeWait;
    }
    check(younger, "and no younger one");
    check(stats.tcpTimeWaitRecycled == 1, "which is counted");
    auto const syn = lastTcpSegment(link.lastFrame);
    check(fresh != nullptr && fresh->state == TcpState::synSent && fresh->remotePort == 9000
            && !fresh->timeWaitDeadline.set() && syn.has_value() && syn->flags == tcp_flag::syn
            && syn->dport == 9000,
          "the slot starts clean: nothing of the old connection, and the SYN leaves");

    // The price, stated: the connection given up no longer answers. Its peer's FIN, sent again because our last
    // acknowledgement was lost, meets no connection and draws a reset where TIME-WAIT would have acknowledged it.
    link.lastFrame.clear();
    auto finAgain = segment(7001, oldPort, 10101, oldSndNxt, tcp_flag::fin | tcp_flag::ack, 65535);
    deliver(stack, finAgain);
    auto const reply = lastTcpSegment(link.lastFrame);
    check(reply.has_value() && (reply->flags & tcp_flag::rst) != 0 && reply->dport == 7001,
          "the price: the old peer's retransmitted FIN now draws a reset");

    // The rest of the released ones go the same way, oldest first; the held one never does.
    bool inOrder = true;
    for(std::size_t i = 1; i < released.size(); ++i) {
        auto* next = stack.tcp.connect(inFamily(peerIp),
                                       static_cast<std::uint16_t>(9000 + i),
                                       FuzzClock::now());
        inOrder    = inOrder && next == released[i];
    }
    check(inOrder && stats.tcpTimeWaitRecycled == released.size(),
          "every further connect takes the next oldest");
    check(stack.tcp.connect(inFamily(peerIp), 9900, FuzzClock::now()) == nullptr
            && held->state == TcpState::timeWait && stats.tcpTimeWaitRecycled == released.size(),
          "a TIME_WAIT slot the application still holds is never taken: the connect is refused");
}

void testATimeWaitSlotIsLeftAloneWhileAnotherIsFree() {
    Board       board;
    auto&       link  = board.link;
    auto&       stack = link.stack;
    auto const& stats = stack.host.stats;
    auto*       c     = activeInTimeWait(link, 7000, 9100);
    if(c == nullptr || c->state != TcpState::timeWait) {
        check(false, "precondition: TIME_WAIT");
        return;
    }
    stack.tcp.release(c);
    auto* fresh = stack.tcp.connect(inFamily(peerIp), 9000, FuzzClock::now());
    check(fresh != nullptr && fresh != c && c->state == TcpState::timeWait
            && stats.tcpTimeWaitRecycled == 0,
          "with a slot free, a released TIME_WAIT connection keeps its own");
    link.lastFrame.clear();
    auto finAgain
      = segment(7000, c->localPort, 9101, c->sndNxt.value(), tcp_flag::fin | tcp_flag::ack, 65535);
    deliver(stack, finAgain);
    auto const reply = lastTcpSegment(link.lastFrame);
    check(reply.has_value() && reply->flags == tcp_flag::ack && reply->ack == 9102,
          "and does what it is there for: the FIN sent again is acknowledged again");
}

void testAnInboundConnectionGetsAReleasedTimeWaitSlotToo() {
    Board       board;
    auto&       link  = board.link;
    auto&       stack = link.stack;
    auto const& stats = stack.host.stats;
    (void)stack.tcpListen(8080);
    bool ready = true;
    for(std::size_t i = 0; i < FuzzTraits::tcpConnections; ++i) {
        board.tick(std::chrono::milliseconds{1});
        auto* c = activeInTimeWait(link,
                                   static_cast<std::uint16_t>(7000 + i),
                                   static_cast<std::uint32_t>(9100 + 1000 * i));
        ready   = ready && c != nullptr && c->state == TcpState::timeWait;
        stack.tcp.release(c);
    }
    if(!ready) {
        check(false, "precondition: every slot in TIME_WAIT");
        return;
    }
    auto const  refused = stats.tcpConnectionsRefused;
    auto const* inbound = establish(stack, 8080, 40050);
    check(inbound != nullptr && inbound->state == TcpState::established,
          "a peer's handshake completes with every slot in released TIME_WAIT");
    check(stats.tcpConnectionsRefused == refused && stats.tcpTimeWaitRecycled == 1,
          "nothing is refused; one TIME_WAIT connection was given up for it");
}

// ---------------------------------------------- FIN-WAIT-2 under slot pressure
//
// Behind TIME-WAIT, the connection nobody holds whose peer has acknowledged our whole answer and the FIN: only the
// peer's FIN is missing, and what the peer still sends is read by nobody. A server that refuses a request and closes
// has one for a minute (tcpFinWait2) for every client that goes on sending; as many of those as there are slots
// kept everybody else out.

// An active connection to `port`, closed by us, everything of ours acknowledged; the application still holds it.
template<typename Link>
auto* activeInFinWait2(Link&         link,
                       std::uint16_t port,
                       std::uint32_t peerIss) {
    auto& stack = link.stack;
    auto* c     = connectAndEstablish(link, port, peerIss);
    if(c == nullptr) { return c; }
    c->close();
    stack.tcp.service(FuzzClock::now());
    auto ackFin
      = segment(port, c->localPort, peerIss + 1, (c->iss + 2).value(), tcp_flag::ack, 65535);
    deliver(stack, ackFin);
    return c;
}

void testAFullPoolGivesUpItsOldestReleasedFinWait2() {
    Board       board;
    auto&       link  = board.link;
    auto&       stack = link.stack;
    auto const& stats = stack.host.stats;
    (void)stack.tcpListen(8080);

    // The oldest of all is one the application still holds, the others follow a second apart.
    auto*                       held = activeInFinWait2(link, 7000, 9100);
    std::vector<decltype(held)> released;
    for(std::size_t i = 1; i < FuzzTraits::tcpConnections; ++i) {
        board.tick(std::chrono::seconds{1});
        released.push_back(activeInFinWait2(link,
                                            static_cast<std::uint16_t>(7000 + i),
                                            static_cast<std::uint32_t>(9100 + 1000 * i)));
        stack.tcp.release(released.back());
    }
    bool ready = held != nullptr && held->state == TcpState::finWait2;
    for(auto const* c : released) {
        ready = ready && c != nullptr && c->state == TcpState::finWait2;
    }
    if(!ready || released.size() < 3) {
        check(false, "precondition: every slot in FIN_WAIT_2, all but one released");
        return;
    }

    // The oldest one's peer is heard once more, a bare acknowledgement: that makes it no younger. (Octets would be
    // answered with a reset, nobody being there to read them.)
    auto more = segment(7001,
                        released[0]->localPort,
                        10101,
                        (released[0]->iss + 2).value(),
                        tcp_flag::ack,
                        65535);
    deliver(stack, more);

    auto const oldPort   = released[0]->localPort;
    auto const oldSndNxt = released[0]->sndNxt.value();
    auto const refused   = stats.tcpConnectionsRefused;
    link.lastFrame.clear();
    auto const* inbound = establish(stack, 8080, 40050);
    check(inbound == released[0] && inbound->state == TcpState::established
            && inbound->remotePort == 40050,
          "with every slot in FIN_WAIT_2 a peer's handshake gets the oldest of those nobody holds, "
          "though its peer was heard since");
    auto const reset = lastTcpSegment(link.lastFrame);
    check(reset.has_value() && (reset->flags & tcp_flag::rst) != 0 && reset->dport == 7001
            && reset->sport == oldPort && reset->seq == oldSndNxt,
          "whose peer is told: a reset it takes");
    check(stats.tcpFinWait2Recycled == 1 && stats.tcpTimeWaitRecycled == 0
            && stats.tcpFinWait2Timeouts == 0 && stats.tcpConnectionsRefused == refused,
          "which is counted, and nothing refused");
    check(held->state == TcpState::finWait2 && held->remotePort == 7000
            && released[1]->state == TcpState::finWait2,
          "not the older one the application holds, and no younger one");

    // One of the younger ones comes to TIME-WAIT: it goes first, its peer has nothing to say any more.
    auto* const last   = released.back();
    auto        itsFin = segment(static_cast<std::uint16_t>(7000 + released.size()),
                                 last->localPort,
                                 static_cast<std::uint32_t>(9101 + 1000 * released.size()),
                                 (last->iss + 2).value(),
                                 tcp_flag::fin | tcp_flag::ack,
                                 65535);
    deliver(stack, itsFin);
    check(last->state == TcpState::timeWait, "precondition: the youngest in TIME_WAIT");
    check(stack.tcp.connect(inFamily(peerIp), 9000, FuzzClock::now()) == last
            && stats.tcpTimeWaitRecycled == 1 && stats.tcpFinWait2Recycled == 1,
          "a released TIME_WAIT connection goes before any in FIN_WAIT_2, however young");

    // The rest go oldest first, for connect() as well; the held one never does.
    bool inOrder = true;
    for(std::size_t i = 1; i + 1 < released.size(); ++i) {
        inOrder = inOrder
               && stack.tcp.connect(inFamily(peerIp),
                                    static_cast<std::uint16_t>(9000 + i),
                                    FuzzClock::now())
                    == released[i];
    }
    check(inOrder && stats.tcpFinWait2Recycled == released.size() - 1,
          "every further connect takes the next oldest");
    check(stack.tcp.connect(inFamily(peerIp), 9900, FuzzClock::now()) == nullptr
            && held->state == TcpState::finWait2
            && stats.tcpFinWait2Recycled == released.size() - 1,
          "a FIN_WAIT_2 slot the application still holds is never taken: the connect is refused");
}

void testAFinWait2SlotIsLeftAloneWhileAnotherIsFree() {
    Board board;
    auto& link  = board.link;
    auto& stack = link.stack;
    auto* c     = activeInFinWait2(link, 7000, 9100);
    if(c == nullptr || c->state != TcpState::finWait2) {
        check(false, "precondition: FIN_WAIT_2");
        return;
    }
    stack.tcp.release(c);
    auto const* fresh = stack.tcp.connect(inFamily(peerIp), 9000, FuzzClock::now());
    check(fresh != nullptr && fresh != c && c->state == TcpState::finWait2
            && stack.host.stats.tcpFinWait2Recycled == 0,
          "with a slot free, a released FIN_WAIT_2 connection keeps its own");
}

// Released with the answer not taken: the peer holds its window shut, so the answer and our FIN are still ours to
// deliver. Not taken for a new connection; tcpUserTimeout ends it.
void testAnAnswerNotDeliveredKeepsItsSlot() {
    Board       board;
    auto&       link  = board.link;
    auto&       stack = link.stack;
    auto const& stats = stack.host.stats;
    bool        ready = true;
    for(std::size_t i = 0; i < FuzzTraits::tcpConnections; ++i) {
        auto* c = connectAndEstablish(link,
                                      static_cast<std::uint16_t>(7000 + i),
                                      static_cast<std::uint32_t>(9100 + 1000 * i),
                                      nullptr,
                                      1460,
                                      0);
        std::vector<std::byte> const text(100, std::byte{0x61});
        ready = ready && c != nullptr && c->send(std::span<std::byte const>{text}) == text.size();
        stack.tcp.release(c);
    }
    board.tick(std::chrono::seconds{1});
    if(!ready) {
        check(false, "precondition: every slot connected, the answer queued");
        return;
    }
    check(stack.tcp.connect(inFamily(peerIp), 9000, FuzzClock::now()) == nullptr
            && stats.tcpFinWait2Recycled == 0 && stats.tcpTimeWaitRecycled == 0,
          "released connections whose answer the peer has not taken keep their slots: the connect "
          "is refused");
}

void testAConnectionStillClosingKeepsItsSlot() {
    // Released, but still closing: our FIN is out and not acknowledged. That connection has work to do - only one
    // with nothing left but to wait may go.
    Board       board;
    auto&       link  = board.link;
    auto&       stack = link.stack;
    auto const& stats = stack.host.stats;
    bool        ready = true;
    for(std::size_t i = 0; i < FuzzTraits::tcpConnections; ++i) {
        auto* c = connectAndEstablish(link,
                                      static_cast<std::uint16_t>(7000 + i),
                                      static_cast<std::uint32_t>(9100 + 1000 * i));
        ready   = ready && c != nullptr && c->state == TcpState::established;
        stack.tcp.release(c);   // closes, and lets go
    }
    stack.tcp.service(FuzzClock::now());
    if(!ready) {
        check(false, "precondition: every slot connected");
        return;
    }
    check(stack.tcp.connect(inFamily(peerIp), 9000, FuzzClock::now()) == nullptr
            && stats.tcpTimeWaitRecycled == 0 && stats.tcpFinWait2Recycled == 0,
          "released connections that are still closing keep their slots: the connect is refused");
}

// ------------------------------------------------------- the FIN and the data before it
//
// RFC 9293 section 3.10.4, CLOSE in ESTABLISHED: "Queue this until all preceding SENDs have been segmentized, then
// form a FIN segment and send it." Segmentized - not acknowledged. The FIN used to wait for the acknowledgement of
// everything before it; a peer with nothing to send back delays that acknowledgement (Linux: up to 200 ms), our
// retransmission timer (200 ms at least) then sent the last segment again, and only the answer to that let the FIN
// go: every close with data still unacknowledged came 200 ms late and cost a needless retransmission. A FIN
// behind the last data draws the acknowledgement of both at once. Seen against the kernel on a clean wire.

// The TCP segments among the frames kept, in order.
std::vector<WireSegment> tcpOf(std::vector<std::vector<std::byte>> const& frames) {
    std::vector<WireSegment> all;
    for(auto const& frame : frames) {
        if(auto const sent = lastTcpSegment(frame)) { all.push_back(*sent); }
    }
    return all;
}

void testTheFinFollowsTheLastDataWithoutWaitingForItsAcknowledgement() {
    std::printf("the FIN and the data before it\n");
    constexpr std::uint8_t finAck = tcp_flag::fin | tcp_flag::ack;
    {
        Board board;
        auto& link  = board.link;
        auto& stack = link.stack;
        board.tick(std::chrono::seconds{5});
        auto* c = connectAndEstablish(link, peerPort, 3000);
        if(c == nullptr) {
            check(false, "precondition");
            return;
        }
        auto const first = c->sndNxt.value();
        link.keepFrames  = true;
        link.frames.clear();
        std::vector<std::byte> const data(100, std::byte{0x31});
        (void)c->send(std::span<std::byte const>{data});
        c->close();
        stack.tcp.service(FuzzClock::now());
        auto const sent = tcpOf(link.frames);
        check(sent.size() == 2 && sent[0].seq == first && sent[0].payloadSize == 100
                && sent[1].flags == finAck && sent[1].seq == first + 100
                && sent[1].payloadSize == 0,
              "send, close, one pass: the data and behind it the FIN, nothing acknowledged yet");
        check(c->state == TcpState::finWait1 && c->sndNxt.value() == first + 101,
              "FIN_WAIT_1, with the FIN counted");

        // The peer acknowledges both at once and closes: the ordinary end.
        auto both = segment(peerPort, c->localPort, 3001, first + 101, tcp_flag::ack, 65535);
        deliver(stack, both);
        check(c->state == TcpState::finWait2 && c->tx.empty(),
              "one acknowledgement for the data and the FIN: FIN_WAIT_2, nothing left to send");
        auto peerFin = segment(peerPort, c->localPort, 3001, first + 101, finAck, 65535);
        deliver(stack, peerFin);
        check(c->state == TcpState::timeWait, "and the peer's FIN ends it in TIME_WAIT");
    }
    {
        // Only the data is acknowledged: what the timer sends again is the FIN, alone.
        Board board;
        auto& link  = board.link;
        auto& stack = link.stack;
        board.tick(std::chrono::seconds{5});
        auto* c = connectAndEstablish(link, peerPort, 3000);
        if(c == nullptr) {
            check(false, "precondition");
            return;
        }
        auto const                   first = c->sndNxt.value();
        std::vector<std::byte> const data(100, std::byte{0x32});
        (void)c->send(std::span<std::byte const>{data});
        c->close();
        stack.tcp.service(FuzzClock::now());
        auto dataOnly = segment(peerPort, c->localPort, 3001, first + 100, tcp_flag::ack, 65535);
        deliver(stack, dataOnly);
        check(c->state == TcpState::finWait1 && c->tx.empty(),
              "the data acknowledged and not the FIN: still FIN_WAIT_1");
        link.keepFrames = true;
        link.frames.clear();
        board.tick(std::chrono::seconds{3});
        auto const again = tcpOf(link.frames);
        check(!again.empty() && again[0].flags == finAck && again[0].seq == first + 100
                && again[0].payloadSize == 0,
              "the timer sends the FIN again, and no data");
    }
    {
        // Nothing is acknowledged: the timer sends the data again first; the FIN keeps its place behind it.
        Board board;
        auto& link  = board.link;
        auto& stack = link.stack;
        board.tick(std::chrono::seconds{5});
        auto* c = connectAndEstablish(link, peerPort, 3000);
        if(c == nullptr) {
            check(false, "precondition");
            return;
        }
        auto const                   first = c->sndNxt.value();
        std::vector<std::byte> const data(100, std::byte{0x33});
        (void)c->send(std::span<std::byte const>{data});
        c->close();
        stack.tcp.service(FuzzClock::now());
        link.keepFrames = true;
        link.frames.clear();
        board.tick(std::chrono::seconds{3});
        auto const again = tcpOf(link.frames);
        check(!again.empty() && again[0].seq == first && again[0].payloadSize == 100,
              "nothing acknowledged: the timer sends the data again");
        auto all = segment(peerPort, c->localPort, 3001, first + 101, tcp_flag::ack, 65535);
        deliver(stack, all);
        check(c->state == TcpState::finWait2,
              "and an acknowledgement of everything is taken as that");
    }
    {
        // The timer that runs for the data is the data's: a FIN that leaves later does not start it again.
        Board board;
        auto& link  = board.link;
        auto& stack = link.stack;
        board.tick(std::chrono::seconds{5});
        auto* c = connectAndEstablish(link, peerPort, 3000);
        if(c == nullptr) {
            check(false, "precondition");
            return;
        }
        auto const                   first = c->sndNxt.value();
        std::vector<std::byte> const data(100, std::byte{0x37});
        (void)c->send(std::span<std::byte const>{data});
        stack.tcp.service(FuzzClock::now());
        auto const due = c->rtoDeadline;
        // Inside the first timeout: 201 ms, tcpRtoMin past the handshake's round trip (~0, taken as 1 ms).
        board.tick(std::chrono::milliseconds{100});
        c->close();
        stack.tcp.service(FuzzClock::now());
        check(c->state == TcpState::finWait1 && c->rtoDeadline == due,
              "a FIN sent while the data's timer runs leaves that timer where it was");
        link.keepFrames = true;
        link.frames.clear();
        board.tick(std::chrono::milliseconds{150});
        auto const again = tcpOf(link.frames);
        check(!again.empty() && again[0].seq == first && again[0].payloadSize == 100,
              "so the data is sent again when its own time is up, not a FIN's later");
    }
    {
        // The FIN does not overtake data: with a window for half of it, the FIN waits until the rest is sent.
        Board board;
        auto& link  = board.link;
        auto& stack = link.stack;
        board.tick(std::chrono::seconds{5});
        auto* c = connectAndEstablish(link, peerPort, 3000, nullptr, 1460, /*window=*/50);
        if(c == nullptr) {
            check(false, "precondition");
            return;
        }
        auto const                   first = c->sndNxt.value();
        std::vector<std::byte> const data(100, std::byte{0x34});
        (void)c->send(std::span<std::byte const>{data});
        c->close();
        link.keepFrames = true;
        link.frames.clear();
        stack.tcp.service(FuzzClock::now());
        auto const before = tcpOf(link.frames);
        bool       noFin  = c->state == TcpState::established;
        for(auto const& sent : before) { noFin = noFin && (sent.flags & tcp_flag::fin) == 0; }
        check(noFin && !before.empty() && before[0].payloadSize == 50,
              "a window for half the data: that half goes, and no FIN yet");
        link.frames.clear();
        auto open = segment(peerPort, c->localPort, 3001, first + 50, tcp_flag::ack, 65535);
        deliver(stack, open);
        stack.tcp.service(FuzzClock::now());
        auto const after = tcpOf(link.frames);
        check(after.size() == 2 && after[0].seq == first + 50 && after[0].payloadSize == 50
                && after[1].flags == finAck && after[1].seq == first + 100,
              "the window opens: the rest, and the FIN behind it");
    }
    {
        // A small segment waiting for the acknowledgement of the one before it (Nagle) is waiting for more data
        // to fill it. After close there is none to come: it goes, and the FIN with it.
        Board board;
        auto& link  = board.link;
        auto& stack = link.stack;
        board.tick(std::chrono::seconds{5});
        auto* c = connectAndEstablish(link, peerPort, 3000);
        if(c == nullptr) {
            check(false, "precondition");
            return;
        }
        auto const                   first = c->sndNxt.value();
        std::vector<std::byte> const one(10, std::byte{0x35});
        (void)c->send(std::span<std::byte const>{one});
        stack.tcp.service(FuzzClock::now());   // the first small segment, now unacknowledged
        (void)c->send(std::span<std::byte const>{one});
        link.keepFrames = true;
        link.frames.clear();
        stack.tcp.service(FuzzClock::now());
        check(tcpOf(link.frames).empty(),
              "control: a second small write waits for the first one's acknowledgement");
        c->close();
        stack.tcp.service(FuzzClock::now());
        auto const sent = tcpOf(link.frames);
        check(sent.size() == 2 && sent[0].seq == first + 10 && sent[0].payloadSize == 10
                && sent[1].flags == finAck && sent[1].seq == first + 20,
              "after close it does not wait: the held bytes go, and the FIN behind them");
    }
    {
        // The other side of a close: the peer finished first (CLOSE_WAIT), we send what we have and close.
        Board board;
        auto& link  = board.link;
        auto& stack = link.stack;
        board.tick(std::chrono::seconds{5});
        auto* c = connectAndEstablish(link, peerPort, 3000);
        if(c == nullptr) {
            check(false, "precondition");
            return;
        }
        auto const first   = c->sndNxt.value();
        auto       peerFin = segment(peerPort, c->localPort, 3001, first, finAck, 65535);
        deliver(stack, peerFin);
        std::vector<std::byte> const data(100, std::byte{0x36});
        (void)c->send(std::span<std::byte const>{data});
        c->close();
        link.keepFrames = true;
        link.frames.clear();
        stack.tcp.service(FuzzClock::now());
        auto const sent = tcpOf(link.frames);
        bool       fin  = false;
        bool       body = false;
        for(auto const& one : sent) {
            body = body || (one.seq == first && one.payloadSize == 100);
            fin  = fin || (one.flags == finAck && one.seq == first + 100);
        }
        check(body && fin && c->state == TcpState::lastAck,
              "from CLOSE_WAIT the same: the data, the FIN behind it, LAST_ACK");
        auto all = segment(peerPort, c->localPort, 3002, first + 101, tcp_flag::ack, 65535);
        deliver(stack, all);
        check(c->state == TcpState::closed, "and one acknowledgement closes it");
    }
}

// ------------------------------------------------- the local address of a connection
//
// RFC 1122 section 4.2.3.7: once a segment has been sent or received on a connection, "TCP MUST use the same local
// address" for every other. A host with several addresses - over IPv6 every host: a link-local one and whatever it
// was given or formed - is reached at one of them, and answers from that one. The segments used to leave from the
// address source selection picks for the peer: a SYN to one address was answered from another whenever the two
// differed, and the peer reset an answer it had not asked for. Seen in the simulation: a router with a link-local
// address could open no connection to the addresses it had itself handed out.

// A TCP segment the stack sent over IPv6: the two addresses of its header, and the fields a test asks about.
struct Sent6 {
    Ipv6Address   src{};
    Ipv6Address   dst{};
    std::uint16_t sport{};
    std::uint16_t dport{};
    std::uint32_t seq{};
    std::uint32_t ack{};
    std::uint8_t  flags{};
    std::size_t   payload{};
};

// RFC 8200 section 3: version/class/label (4), payload length (2), next header (1), hop limit (1), source (16),
// destination (16). No extension headers: the stack sends none before TCP.
std::optional<Sent6> tcp6(std::vector<std::byte> const& frame) {
    auto const f = std::span<std::byte const>{frame};
    if(f.size() < 14 + 40 + 20 || loadBigEndian<std::uint16_t>(f, 12) != 0x86dd
       || std::to_integer<unsigned>(f[14 + 6]) != 6)
    {
        return std::nullopt;
    }
    Sent6 sent{};
    std::ranges::copy(f.subspan(14 + 8, 16), sent.src.bytes.begin());
    std::ranges::copy(f.subspan(14 + 24, 16), sent.dst.bytes.begin());
    auto const tcp = f.subspan(14 + 40);
    sent.sport     = loadBigEndian<std::uint16_t>(tcp, 0);
    sent.dport     = loadBigEndian<std::uint16_t>(tcp, 2);
    sent.seq       = loadBigEndian<std::uint32_t>(tcp, 4);
    sent.ack       = loadBigEndian<std::uint32_t>(tcp, 8);
    sent.flags     = std::to_integer<std::uint8_t>(tcp[13]);
    if((sent.flags & tcp_flag::ack) != 0) { sent.ack -= peerShift; }   // as the peer counts
    auto const header = std::to_integer<std::size_t>(tcp[12] >> 4) * 4;
    auto const length = loadBigEndian<std::uint16_t>(f, 14 + 4);
    sent.payload      = length >= header ? length - header : 0;
    return sent;
}

// The TCP segments among the frames kept, in order.
std::vector<Sent6> allTcp6(std::vector<std::vector<std::byte>> const& frames) {
    std::vector<Sent6> all;
    for(auto const& frame : frames) {
        if(auto const sent = tcp6(frame)) { all.push_back(*sent); }
    }
    return all;
}

// A segment from `from` to our address `to`, as the IPv6 layer hands it up.
template<typename Stack>
void deliver6(Stack&                  stack,
              std::vector<std::byte>& seg,
              Ipv6Address const&      from,
              Ipv6Address const&      to) {
    IpAddr const src{from};
    IpAddr const dst{to};
    storeBigEndian<std::uint16_t>(seg, 16, 0);
    std::span<std::byte> const view{seg.data(), seg.size()};
    storeBigEndian<std::uint16_t>(
      seg,
      16,
      l4ChecksumIp(src, dst, std::to_underlying(IpProto::tcp), std::span<std::byte const>{view}));
    stack.tcp.onSegment(L4In{src, dst, std::to_underlying(IpProto::tcp), view}, FuzzClock::now());
}

Ipv6Address const nearPeer{"fe80::200:ff:fe00:2"};   // on the link, with a link-local address only
Ipv6Address const farPeer{"2001:db8::99"};           // with a global one
Ipv6Address const ourAssigned{"2001:db8::5"};        // ours, beside the link-local one

// A board with two IPv6 addresses - the link-local one and an assigned one - that knows both peers' hardware
// addresses and listens on 8080.
struct TwoAddresses {
    Board       board;
    Ipv6Address linkLocal{};

    TwoAddresses() {
        auto& stack            = board.link.stack;
        linkLocal              = linkLocalFromMac(stack.host.mac);
        stack.host.v6LinkLocal = linkLocal;
        stack.host.v6Dhcp      = ourAssigned;
        stack.host.v6HasDhcp   = true;
        stack.host.v6Prefix    = Ipv6Address{"2001:db8::"};   // the far peer is on the link too
        stack.ndp.insert(nearPeer, peerMac, FuzzClock::now());
        stack.ndp.insert(farPeer, peerMac, FuzzClock::now());
        (void)stack.tcpListen(8080);
        board.link.keepFrames = true;
    }
};

void testAConnectionAnswersFromTheAddressItWasReachedAt() {
    std::printf("the local address of a connection\n");
    {
        // A peer with a link-local address reaches us at the assigned one. Source selection for that peer says
        // "our link-local address"; the connection says where it was reached.
        TwoAddresses two;
        auto&        link  = two.board.link;
        auto&        stack = link.stack;
        link.frames.clear();
        auto syn = segment(40100, 8080, 5000, 0, tcp_flag::syn, 65535);
        deliver6(stack, syn, nearPeer, ourAssigned);
        auto const first    = allTcp6(link.frames);
        bool const answered = first.size() == 1 && first[0].flags == (tcp_flag::syn | tcp_flag::ack)
                           && first[0].ack == 5001;
        check(answered && first[0].src == ourAssigned && first[0].dst == nearPeer,
              "a SYN to our assigned address from a link-local peer: the SYN-ACK comes from the "
              "assigned one");
        if(!answered) { return; }
        auto ack = segment(40100, 8080, 5001, first[0].seq + 1, tcp_flag::ack, 65535);
        deliver6(stack, ack, nearPeer, ourAssigned);
        decltype(stack.tcp.conns.data()) c = nullptr;
        for(auto& connection : stack.tcp.conns) {
            if(connection.state == TcpState::established && connection.remotePort == 40100) {
                c = &connection;
            }
        }
        check(c != nullptr, "the handshake completes");
        if(c == nullptr) { return; }
        link.frames.clear();
        std::vector<std::byte> const data(100, std::byte{0x61});
        (void)c->send(std::span<std::byte const>{data});
        stack.tcp.service(FuzzClock::now());
        two.board.tick(std::chrono::seconds{2});   // not acknowledged: sent again
        auto dataAck = segment(40100, 8080, 5001, first[0].seq + 101, tcp_flag::ack, 65535);
        deliver6(stack, dataAck, nearPeer, ourAssigned);
        c->close();
        stack.tcp.service(FuzzClock::now());
        auto const  rest         = allTcp6(link.frames);
        bool        same         = !rest.empty();
        std::size_t dataSegments = 0;
        bool        fin          = false;
        for(auto const& sent : rest) {
            same = same && sent.src == ourAssigned && sent.dst == nearPeer;
            if(sent.payload == 100) { ++dataSegments; }
            fin = fin || (sent.flags & tcp_flag::fin) != 0;
        }
        check(same && dataSegments >= 2 && fin,
              "and so does every segment after it: the data, the data sent again, the FIN");
    }
    {
        // The other way round: a peer with a global address, on the link, reaches us at the link-local one.
        TwoAddresses two;
        auto&        link  = two.board.link;
        auto&        stack = link.stack;
        link.frames.clear();
        auto syn = segment(40200, 8080, 6000, 0, tcp_flag::syn, 65535);
        deliver6(stack, syn, farPeer, two.linkLocal);
        auto const sent = allTcp6(link.frames);
        check(sent.size() == 1 && sent[0].flags == (tcp_flag::syn | tcp_flag::ack)
                && sent[0].src == two.linkLocal && sent[0].dst == farPeer,
              "a SYN to our link-local address from a global peer: the SYN-ACK comes from the "
              "link-local one");
    }
    {
        // Nobody listens: the reset, too, comes from the address that was tried.
        TwoAddresses two;
        auto&        link  = two.board.link;
        auto&        stack = link.stack;
        link.frames.clear();
        auto syn = segment(40300, 9, 7000, 0, tcp_flag::syn, 65535);
        deliver6(stack, syn, nearPeer, ourAssigned);
        auto stray = segment(40301, 9, 7000, 1234, tcp_flag::ack, 65535);
        deliver6(stack, stray, farPeer, two.linkLocal);
        auto const sent = allTcp6(link.frames);
        check(sent.size() == 2 && (sent[0].flags & tcp_flag::rst) != 0 && sent[0].src == ourAssigned
                && (sent[1].flags & tcp_flag::rst) != 0 && sent[1].src == two.linkLocal,
              "a reset for a port nobody listens on comes from the address that was tried");
    }
    {
        // One peer, one port, both of our addresses: two connections, each answered from its own address.
        TwoAddresses two;
        auto&        link  = two.board.link;
        auto&        stack = link.stack;
        link.frames.clear();
        auto toAssigned = segment(40400, 8080, 8000, 0, tcp_flag::syn, 65535);
        deliver6(stack, toAssigned, farPeer, ourAssigned);
        auto toLinkLocal = segment(40400, 8080, 9000, 0, tcp_flag::syn, 65535);
        deliver6(stack, toLinkLocal, farPeer, two.linkLocal);
        auto const offers = allTcp6(link.frames);
        bool const both   = offers.size() == 2 && offers[0].flags == (tcp_flag::syn | tcp_flag::ack)
                         && offers[1].flags == (tcp_flag::syn | tcp_flag::ack);
        check(both && offers[0].src == ourAssigned && offers[0].ack == 8001
                && offers[1].src == two.linkLocal && offers[1].ack == 9001,
              "the same peer and port to each of our addresses: two handshakes, each from its own "
              "address");
        if(!both) { return; }
        auto ackAssigned = segment(40400, 8080, 8001, offers[0].seq + 1, tcp_flag::ack, 65535);
        deliver6(stack, ackAssigned, farPeer, ourAssigned);
        auto ackLinkLocal = segment(40400, 8080, 9001, offers[1].seq + 1, tcp_flag::ack, 65535);
        deliver6(stack, ackLinkLocal, farPeer, two.linkLocal);
        std::size_t established = 0;
        for(auto const& connection : stack.tcp.conns) {
            if(connection.state == TcpState::established && connection.remotePort == 40400) {
                ++established;
            }
        }
        check(established == 2, "and two connections");
    }
}

void testAnActiveConnectionKeepsTheAddressItStartedFrom() {
    // "... TCP MUST ask the IP layer to select a local IP address before sending the (first) SYN" - once, then.
    Board      board;
    auto&      link        = board.link;
    auto&      stack       = link.stack;
    auto const linkLocal   = linkLocalFromMac(stack.host.mac);
    stack.host.v6LinkLocal = linkLocal;
    stack.host.v6Prefix    = Ipv6Address{"2001:db8::"};   // the far peer is on the link
    stack.ndp.insert(farPeer, peerMac, FuzzClock::now());
    link.keepFrames = true;
    link.frames.clear();
    auto*      c   = stack.tcp.connect(IpAddr{farPeer}, peerPort, FuzzClock::now());
    auto const syn = allTcp6(link.frames);
    if(c == nullptr || syn.size() != 1) {
        check(false, "precondition: the SYN went out");
        return;
    }
    check(syn[0].src == linkLocal, "with a link-local address only, the SYN leaves from it");

    // An assigned address arrives - the one source selection would now pick for this peer.
    stack.host.v6Dhcp    = ourAssigned;
    stack.host.v6HasDhcp = true;
    link.frames.clear();
    board.tick(std::chrono::seconds{2});
    stack.ndp.insert(farPeer, peerMac, FuzzClock::now());
    auto const again = allTcp6(link.frames);
    check(!again.empty() && again[0].flags == tcp_flag::syn && again[0].src == linkLocal,
          "an address the host is given meanwhile changes nothing: the SYN is sent again from the "
          "first one");

    link.frames.clear();
    auto synAck
      = segment(peerPort, syn[0].sport, 4000, syn[0].seq + 1, tcp_flag::syn | tcp_flag::ack, 65535);
    deliver6(stack, synAck, farPeer, linkLocal);
    std::vector<std::byte> const data(50, std::byte{0x62});
    (void)c->send(std::span<std::byte const>{data});
    stack.tcp.service(FuzzClock::now());
    auto const after = allTcp6(link.frames);
    bool       same  = c->state == TcpState::established && after.size() >= 2;
    for(auto const& sent : after) { same = same && sent.src == linkLocal; }
    check(same,
          "the peer's SYN-ACK to that address establishes, and the ACK and the data leave from it");
}

// The same host with the switch off: the linger is always served out (RFC 9293 section 3.6.1, MUST-13).
struct FullLingerSizing : NetFuzz::FuzzSizing {
    static constexpr bool tcpTimeWaitGivesWay = false;
};

struct FullLingerConfig {
    using Traits = ResolvedTraits<FullLingerSizing>;

    static constexpr MacAddress       mac      = NetFuzz::FuzzConfig::mac;
    static constexpr std::string_view hostname = "full-linger";
    static constexpr StaticIpConfig   ipConfig = NetFuzz::FuzzConfig::ipConfig;
};

struct FullLingerLink {
    using Traits = FullLingerConfig::Traits;
    using Stack  = NetStack<FuzzClock, FullLingerConfig>;

    FullLingerLink() {
        FuzzClock::reset();
        stack.host.packetSink    = PacketSink<Traits>::template bind<&FullLingerLink::sink>(*this);
        stack.host.ip            = FullLingerConfig::ipConfig.ownIp;
        stack.host.gateway       = FullLingerConfig::ipConfig.gateway;
        stack.host.subnet        = FullLingerConfig::ipConfig.subnetMask;
        stack.host.mac           = FullLingerConfig::mac;
        stack.host.secret        = NetFuzz::testKey(0x5eed);
        stack.dhcpClient.enabled = false;
        stack.dhcpv6.enabled     = false;
        meet(stack);
    }

    FullLingerLink(FullLingerLink const&)            = delete;
    FullLingerLink& operator=(FullLingerLink const&) = delete;

    bool sink(Packet<Traits>&& frame) {
        auto const bytes = frame.data();
        lastFrame.assign(bytes.begin(), bytes.end());
        return true;
    }

    void tick(std::chrono::milliseconds by) {
        FuzzClock::advance(by);
        stack.serviceFast(FuzzClock::now());
        stack.serviceSlow(FuzzClock::now());
    }

    Stack                  stack{NetFuzz::testKey(0x5eed)};
    std::vector<std::byte> lastFrame{};
};

void testWithTheSwitchOffALingeringConnectionKeepsItsSlot() {
    FullLingerLink link;
    auto&          stack = link.stack;
    auto const&    stats = stack.host.stats;
    bool           ready = true;
    for(std::size_t i = 0; i < FullLingerConfig::Traits::tcpConnections; ++i) {
        link.tick(std::chrono::milliseconds{1});
        auto* c = activeInTimeWait(link,
                                   static_cast<std::uint16_t>(7000 + i),
                                   static_cast<std::uint32_t>(9100 + 1000 * i));
        ready   = ready && c != nullptr && c->state == TcpState::timeWait;
        stack.tcp.release(c);
    }
    if(!ready) {
        check(false, "precondition: every slot in TIME_WAIT, released");
        return;
    }
    check(stack.tcp.connect(inFamily(peerIp), 9000, FuzzClock::now()) == nullptr
            && stats.tcpTimeWaitRecycled == 0,
          "tcpTimeWaitGivesWay = false: with every slot lingering, a connect is refused and none "
          "is given up");
    link.tick(FullLingerConfig::Traits::tcpTimeWait + std::chrono::milliseconds{50});
    check(stack.tcp.connect(inFamily(peerIp), 9000, FuzzClock::now()) != nullptr
            && stats.tcpTimeWaitRecycled == 0,
          "and gets a slot once the linger has run out by itself");
}

void testUnacceptableAcksAreAnsweredNotIgnored() {
    // RFC 9293 section 3.10.7.4. SYN-RECEIVED: an ACK that is not for our
    // SYN gets <SEQ=SEG.ACK><CTL=RST>. Synchronized: an ACK beyond SND.NXT
    // gets an ACK (a challenge, one a connection each interval, RFC 5961). Both were silent.
    Board board;
    auto& link  = board.link;
    auto& stack = link.stack;
    (void)stack.tcpListen(8080);
    auto syn = segment(40000, 8080, 700, 0, tcp_flag::syn, 65535);
    deliver(stack, syn);
    auto const* half = findHalfOpen(stack, 40000, 8080);
    if(half == nullptr) {
        check(false, "precondition");
        return;
    }
    Seq const sndNxt = half->iss + 1U;
    link.lastFrame.clear();
    auto bad = segment(40000, 8080, 701, (sndNxt + 99).value(), tcp_flag::ack, 65535);
    deliver(stack, bad);
    auto const rst = lastTcpSegment(link.lastFrame);
    check(rst.has_value() && ((rst->flags & tcp_flag::rst) != 0)
            && rst->seq == (sndNxt + 99).value(),
          "SYN_RECEIVED answers a wrong ACK with a RST at SEG.ACK");
    check(findHalfOpen(stack, 40000, 8080) == half, "and stays half-open for the right one");

    auto good = segment(40000, 8080, 701, sndNxt.value(), tcp_flag::ack, 65535);
    deliver(stack, good);
    auto const* c = findConn(stack, 40000, 8080);
    check(c != nullptr && c->state == TcpState::established, "which establishes it");
    if(c == nullptr) { return; }

    link.lastFrame.clear();
    auto ahead = segment(40000, 8080, 701, (c->sndNxt + 1000).value(), tcp_flag::ack, 65535);
    deliver(stack, ahead);
    auto const challenge = lastTcpSegment(link.lastFrame);
    check(challenge.has_value() && challenge->flags == tcp_flag::ack && challenge->ack == 701,
          "an ACK for data never sent draws an ACK back");
    check(c->sndUna == c->iss + 1, "and moves nothing");
}

// ----------------------------------------------------------- abort sends RST

void testGivingUpOnAConnectionTellsThePeer() {
    // When the retransmission budget runs out the engine forgets
    // the connection; RFC 9293 section 3.10.7 wants <SEQ=SND.NXT><CTL=RST> so
    // the peer does not keep a dead socket for hours.
    Board board;
    auto& link = board.link;
    auto* c    = connectAndEstablish(link, peerPort, 9300);
    if(c == nullptr) {
        check(false, "precondition");
        return;
    }
    std::vector<std::byte> const out(100, std::byte{0x43});
    (void)c->send(std::span<std::byte const>{out});
    link.keepFrames = true;
    // With the RTO backing off to 60 s the budget runs out after ~2 minutes
    // (the user timeout, 120 s, comes first).
    for(int i = 0; i < 400 && c->state != TcpState::closed; ++i) {
        board.tick(std::chrono::milliseconds{500});
    }
    check(c->state == TcpState::closed, "unacknowledged data eventually aborts the connection");
    bool rstSeen = false;
    for(auto const& f : link.frames) {
        auto const s = lastTcpSegment(f);
        if(s && (s->flags & tcp_flag::rst)) { rstSeen = true; }
    }
    check(rstSeen, "and a RST was sent to the peer");
}

// RFC 9293 section 3.8.3: "The value of R2 SHOULD correspond to at least 100 seconds" (SHLD-11). R2 here is a count
// of retransmissions in a row, tcpMaxRetries (8). At a round trip of a millisecond the timer is 201 ms (SRTT +
// tcpRtoMin); data nobody acknowledges goes again 1, 3, 7, 15, 31, 63, 127 and 255 of them after it first left, and the
// connection is given up at the next timeout: 201 ms x (2^9 - 1) = 102.7 s, before the user timeout (tcpUserTimeout,
// 120 s), which ends it where the round trip is longer than 34 ms. At six retries it was given up after 25.4 s.
void testUnacknowledgedDataIsGivenUpAfterAHundredSeconds() {
    using namespace std::chrono_literals;
    Board board;
    auto& link = board.link;
    auto* c    = connectAndEstablish(link, peerPort, 9400);
    if(c == nullptr) {
        check(false, "precondition");
        return;
    }
    // The handshake's round trip (~0) is the first sample, and counts as a millisecond.
    constexpr auto first = 1ms + FuzzTraits::tcpRtoMin;
    constexpr auto tick  = 3ms;
    static_assert(first % tick == 0ms, "every timeout falls on a tick");

    link.keepFrames                   = true;
    std::size_t                  seen = link.frames.size();
    std::vector<std::byte> const out(100, std::byte{0x53});
    (void)c->send(std::span<std::byte const>{out});
    std::optional<FuzzClock::time_point>     leftAt;
    std::optional<std::chrono::milliseconds> rtoWhenItLeft;
    std::vector<std::chrono::milliseconds>   sent;
    std::optional<std::chrono::milliseconds> resetAt;
    std::optional<std::chrono::milliseconds> endedAt;
    auto const                               since = [&] {
        return std::chrono::duration_cast<std::chrono::milliseconds>(FuzzClock::now() - *leftAt);
    };
    for(int step = 0; step < 100'000 && !endedAt; ++step) {
        board.tick(tick);
        for(; seen < link.frames.size(); ++seen) {
            auto const s = lastTcpSegment(link.frames[seen]);
            if(s && s->payloadSize != 0) {
                if(!leftAt) {
                    leftAt        = FuzzClock::now();
                    rtoWhenItLeft = c->rto;
                }
                sent.push_back(since());
            }
            if(s && (s->flags & tcp_flag::rst) && leftAt) { resetAt = since(); }
        }
        if(c->state != TcpState::established) { endedAt = leftAt ? since() : 0ms; }
    }
    check(rtoWhenItLeft == first,
          "precondition: the timer runs at 1 ms + tcpRtoMin when the data leaves");
    std::vector<std::chrono::milliseconds> expected;
    for(int const timeouts : {0, 1, 3, 7, 15, 31, 63, 127, 255}) {
        expected.push_back(first * timeouts);
    }
    check(sent == expected,
          "the data goes again 1, 3, 7, 15, 31, 63, 127 and 255 first timeouts after it left: at "
            + listed(sent));
    check(endedAt == first * 511 && c->reason() == TcpCloseReason::retransmitLimit,
          "and the connection is given up 511 of them after it left, at the retransmission limit: "
          "after "
            + listed(endedAt));
    check(first * 511 >= 100s, "which is R2's hundred seconds");
    check(resetAt == endedAt, "with a reset to the peer then: at " + listed(resetAt));
}

// ----------------------------------------------------------- the handle API

// RFC 9293 section 3.9.2.3: "A TCP implementation MUST reject as an error a local OPEN call for an invalid remote
// IP address (e.g., a broadcast or multicast address)" (MUST-46). The SYN used to go out - to every station of
// the link, for a broadcast address - and the connection waited two minutes for an answer nobody may give.
void testAnOpenToAnAddressThatIsNoHostIsRefused() {
    FuzzClock::reset();
    NetFuzz::NullLink link;
    auto&             stack = link.stack;
    meet(stack);
    auto const opened = [&] {
        std::size_t count = 0;
        for(auto const& connection : stack.tcp.conns) {
            if(connection.state != TcpState::closed) { ++count; }
        }
        return count;
    };

    struct Case {
        IpAddr      to;
        char const* what;
    };

    Case const cases[]{
      {IpAddr{Ipv4Address{"255.255.255.255"}},  "the limited broadcast address"},
      {    IpAddr{Ipv4Address{"192.0.2.255"}}, "the subnet's broadcast address"},
      {      IpAddr{Ipv4Address{"224.0.0.1"}},                        "a group"},
      {        IpAddr{Ipv4Address{"0.0.0.0"}},        "the unspecified address"},
      {      IpAddr{Ipv4Address{"127.0.0.1"}},             "a loopback address"},
      {                 IpAddr{stack.host.ip},        "this host's own address"},
      {        IpAddr{Ipv6Address{"ff02::1"}},                  "an IPv6 group"},
      {             IpAddr{Ipv6Address{"::"}},   "the unspecified IPv6 address"},
    };
    for(auto const& one : cases) {
        auto const stream = stack.connectTcp(one.to, peerPort);
        stack.serviceFast(FuzzClock::now());
        check(!stream && link.transmitted == 0 && opened() == 0,
              std::string{"an open to "} + one.what + " is refused: no connection, no SYN");
    }
    auto const stream = stack.connectTcp(IpAddr{peerIp}, peerPort);
    stack.serviceFast(FuzzClock::now());
    check(static_cast<bool>(stream) && link.transmitted == 1 && opened() == 1,
          "control: an open to a host's address sends its SYN");
}

void testTheHandleReportsWhyAConnectionEnded() {
    // closed() was the only observable, so "peer closed",
    // "peer reset", "we gave up" and "link lost" were indistinguishable.
    {   // refused
        Board board;
        auto& link  = board.link;
        auto& stack = link.stack;
        link.lastFrame.clear();
        auto const stream = stack.connectTcp(inFamily(peerIp), peerPort);
        check(static_cast<bool>(stream) && stream.reason() == TcpCloseReason::none,
              "an open connection has no reason yet");
        auto const syn = lastTcpSegment(link.lastFrame);
        check(syn.has_value(), "the SYN went on the wire");
        if(syn) {
            auto rst = segment(peerPort,
                               stream.localPort(),
                               0,
                               syn->seq + 1,
                               tcp_flag::rst | tcp_flag::ack,
                               0);
            deliver(stack, rst);
            check(stream.closed() && stream.aborted() && stream.reason() == TcpCloseReason::refused,
                  "a RST to our SYN: closed, aborted, reason refused");
        }
    }
    {   // peer FIN, orderly
        Board board;
        auto& link    = board.link;
        auto& stack   = link.stack;
        auto* c       = connectAndEstablish(link, peerPort, 4000);
        auto  stream  = TcpStream<NetFuzz::NullLink::Stack>{stack, c};
        auto  peerFin = segment(peerPort,
                                c->localPort,
                                4001,
                                (c->iss + 1).value(),
                                tcp_flag::fin | tcp_flag::ack,
                                65535);
        deliver(stack, peerFin);
        check(stream.peerClosed() && !stream.closed(),
              "the peer's FIN shows as peer_closed() while we may still send");
        stream.close();
        stack.tcp.service(FuzzClock::now());
        auto ack
          = segment(peerPort, c->localPort, 4002, (c->iss + 2).value(), tcp_flag::ack, 65535);
        deliver(stack, ack);
        check(stream.closed() && !stream.aborted() && stream.reason() == TcpCloseReason::peerFin,
              "after both FINs: closed, not aborted, reason peer_fin");
    }
    {   // peer RST
        Board      board;
        auto&      link   = board.link;
        auto&      stack  = link.stack;
        auto*      c      = connectAndEstablish(link, peerPort, 4100);
        auto const stream = TcpStream<NetFuzz::NullLink::Stack>{stack, c};
        auto rst = segment(peerPort, c->localPort, 4101, (c->iss + 1).value(), tcp_flag::rst, 0);
        deliver(stack, rst);
        check(stream.aborted() && stream.reason() == TcpCloseReason::peerRst,
              "a RST: reason peer_rst");
    }
    {   // abort() from the application sends a RST
        Board board;
        auto& link   = board.link;
        auto& stack  = link.stack;
        auto* c      = connectAndEstablish(link, peerPort, 4200);
        auto  stream = TcpStream<NetFuzz::NullLink::Stack>{stack, c};
        link.lastFrame.clear();
        stream.abort();
        stack.tcp.service(FuzzClock::now());
        auto const rst = lastTcpSegment(link.lastFrame);
        check(rst.has_value() && ((rst->flags & tcp_flag::rst) != 0),
              "abort() sends a RST at once");
        check(stream.closed() && stream.reason() == TcpCloseReason::userAbort,
              "and reports user_abort");
    }
    {   // connect deadline
        Board      board;
        auto&      link   = board.link;
        auto&      stack  = link.stack;
        auto const stream = stack.connectTcp(inFamily(peerIp),
                                             peerPort,
                                             PortClass::bulk,
                                             std::chrono::milliseconds{3000});
        for(int i = 0; i < 40 && !stream.closed(); ++i) {
            board.tick(std::chrono::milliseconds{100});
        }
        check(stream.closed() && stream.reason() == TcpCloseReason::connectTimeout,
              "a connect with a 3 s deadline gives up at 3 s, not after 243 s");
    }
    {   // releasing a pending connect aborts it
        Board board;
        auto& link  = board.link;
        auto& stack = link.stack;
        auto* raw   = stack.tcp.connect(inFamily(peerIp), peerPort, FuzzClock::now());
        stack.tcp.release(raw);
        board.tick(std::chrono::milliseconds{10});
        check(raw->state == TcpState::closed, "releasing a SYN_SENT handle stops the handshake");
    }
    {   // nodelay
        Board                        board;
        auto&                        link  = board.link;
        auto&                        stack = link.stack;
        auto*                        c     = connectAndEstablish(link, peerPort, 4300);
        std::vector<std::byte> const small(5, std::byte{1});
        (void)c->send(std::span<std::byte const>{small});
        stack.tcp.service(FuzzClock::now());   // first small segment goes (nothing in flight)
        link.transmitted = 0;
        (void)c->send(std::span<std::byte const>{small});
        stack.tcp.service(FuzzClock::now());
        check(link.transmitted == 0, "with Nagle a second small segment waits for the first's ACK");
        c->setNodelay(true);
        stack.tcp.service(FuzzClock::now());
        check(link.transmitted == 1, "with TCP_NODELAY it goes out at once");
    }
}

// ----------------------------------------------------------- restart window

void testAnIdleConnectionRestartsFromTheInitialWindow() {
    // RFC 5681 section 4.1. Grow cwnd with a burst of acked data, go idle
    // for longer than an RTO, and the next send must not use the old window.
    Board board;
    auto& link  = board.link;
    auto& stack = link.stack;
    auto* c     = connectAndEstablish(link, peerPort, 6000);
    if(c == nullptr) {
        check(false, "precondition");
        return;
    }
    auto const initial = FuzzTraits::tcpInitialCwndSegments * c->mss;
    // Several round trips of full acks: cwnd grows well past IW.
    for(int round = 0; round < 6; ++round) {
        std::vector<std::byte> const chunk(4000, std::byte{0x61});
        (void)c->send(std::span<std::byte const>{chunk});
        stack.tcp.service(FuzzClock::now());
        auto const peerAck = c->sndNxt.value();
        auto       ack     = segment(peerPort, c->localPort, 6001, peerAck, tcp_flag::ack, 65535);
        deliver(stack, ack);
        board.tick(std::chrono::milliseconds{20});
    }
    check(c->cwnd > initial,
          "cwnd has grown past the initial window (" + std::to_string(c->cwnd) + ")");

    // Idle for well over an RTO, then send again.
    board.tick(std::chrono::seconds{30});
    std::vector<std::byte> const again(100, std::byte{0x62});
    (void)c->send(std::span<std::byte const>{again});
    stack.tcp.service(FuzzClock::now());
    check(c->cwnd == initial,
          "after an idle RTO the window restarts from IW (" + std::to_string(c->cwnd) + ")");
    check(stack.host.stats.tcpCwndRestarts == 1, "and the restart is counted");
}

// ------------------------------------------------------ out-of-order 3-1-2

void testSegmentsDelivered3Then1Then2AreReassembled() {
    // The reorder case that failed over the radio, on the host: three
    // 200-byte segments handed over as 3, 1, 2 must be delivered as 1, 2, 3.
    Board board;
    auto& stack = board.link.stack;
    (void)stack.tcpListen(8080);
    auto* c = establish(stack, 8080, 41231, 0x30000);
    if(c == nullptr) {
        check(false, "precondition");
        return;
    }
    std::vector<std::byte> const a(200, std::byte{'A'});
    std::vector<std::byte> const b(200, std::byte{'B'});
    std::vector<std::byte> const cc(200, std::byte{'C'});
    std::uint32_t const          base = 0x30001;
    auto                         s3   = segment(41231,
                                                8080,
                                                base + 400,
                                                c->sndNxt.value(),
                                                tcp_flag::ack | tcp_flag::psh,
                                                65535,
                                                std::span<std::byte const>{cc});
    deliver(stack, s3);
    check(c->available() == 0, "the segment ahead of the gap is held, not delivered");
    auto s1 = segment(41231,
                      8080,
                      base,
                      c->sndNxt.value(),
                      tcp_flag::ack | tcp_flag::psh,
                      65535,
                      std::span<std::byte const>{a});
    deliver(stack, s1);
    auto s2 = segment(41231,
                      8080,
                      base + 200,
                      c->sndNxt.value(),
                      tcp_flag::ack | tcp_flag::psh,
                      65535,
                      std::span<std::byte const>{b});
    deliver(stack, s2);
    check(c->available() == 600,
          "once the gap closes all 600 bytes are deliverable (" + std::to_string(c->available())
            + ")");
    std::array<std::byte, 600> out{};
    auto const                 got = c->receive(std::span<std::byte>{out});
    check(got.size() == 600 && out[0] == std::byte{'A'} && out[200] == std::byte{'B'}
            && out[400] == std::byte{'C'},
          "in order A, B, C");
}

// ------------------------------------------------------ sequence wraparound

void testSequenceNumbersWrapCleanlyOnThePeersSide() {
    // No test in this suite ever crossed 2^32. Every comparison in the
    // engine is supposed to be modular; this is where that is checked.
    Board               board;
    auto&               link  = board.link;
    auto&               stack = link.stack;
    std::uint32_t const iss   = 0xffffffff - 4;
    auto const*         c     = connectAndEstablish(link, peerPort, iss);
    if(c == nullptr) {
        check(false, "precondition");
        return;
    }
    check(asPeerCounts(c->rcvNxt) == iss + 1, "RCV.NXT sits just below the wrap");
    std::vector<std::byte> const a(3, std::byte{1});
    std::vector<std::byte> const b(8, std::byte{2});
    auto                         s1 = segment(peerPort,
                                              c->localPort,
                                              iss + 1,
                                              c->sndNxt.value(),
                                              tcp_flag::ack,
                                              65535,
                                              std::span<std::byte const>{a});
    deliver(stack, s1);
    check(asPeerCounts(c->rcvNxt) == iss + 4, "three bytes: RCV.NXT at 0xffffffff");
    auto s2 = segment(peerPort,
                      c->localPort,
                      iss + 4,
                      c->sndNxt.value(),
                      tcp_flag::ack,
                      65535,
                      std::span<std::byte const>{b});
    deliver(stack, s2);
    check(asPeerCounts(c->rcvNxt) == 7, "eight more bytes cross zero: RCV.NXT == 7");
    check(c->available() == 11, "all eleven bytes were accepted in order");
    // An old duplicate from before the wrap is discarded, not treated as new.
    deliver(stack, s1);
    check(c->available() == 11 && asPeerCounts(c->rcvNxt) == 7,
          "a pre-wrap duplicate is recognised as old");
    // Out of order across the wrap: a segment at 7+8 parks, then 7..15 fills.
    std::vector<std::byte> const d(4, std::byte{4});
    std::vector<std::byte> const e(8, std::byte{3});
    auto                         s4 = segment(peerPort,
                                              c->localPort,
                                              15,
                                              c->sndNxt.value(),
                                              tcp_flag::ack,
                                              65535,
                                              std::span<std::byte const>{d});
    deliver(stack, s4);
    check(asPeerCounts(c->rcvNxt) == 7, "a gap after the wrap is held, not advanced over");
    auto s3 = segment(peerPort,
                      c->localPort,
                      7,
                      c->sndNxt.value(),
                      tcp_flag::ack,
                      65535,
                      std::span<std::byte const>{e});
    deliver(stack, s3);
    check(asPeerCounts(c->rcvNxt) == 19 && c->available() == 23,
          "and drains once the gap is filled");
}

void testOurOwnSequenceSpaceWrapsCleanly() {
    // The other direction: OUR sequence numbers cross 2^32 while data is in
    // flight. The ISN comes from a keyed hash, so the test moves the
    // connection there after the handshake - the engine does not care how
    // it got its numbers, only that every comparison is modular.
    Board board;
    auto& link  = board.link;
    auto& stack = link.stack;
    auto* c     = connectAndEstablish(link, peerPort, 3000);
    if(c == nullptr) {
        check(false, "precondition");
        return;
    }
    std::uint32_t const near = 0xffffffff - 9;
    c->iss                   = Seq{near - 1};
    c->sndUna                = Seq{near};
    c->sndNxt                = Seq{near};
    c->cwnd                  = 4000;

    std::vector<std::byte> const out(30, std::byte{0x44});
    (void)c->send(std::span<std::byte const>{out});
    link.lastFrame.clear();
    stack.tcp.service(FuzzClock::now());
    auto const w = lastTcpSegment(link.lastFrame);
    check(w.has_value() && w->seq == near && w->payloadSize == 30,
          "thirty bytes go out starting ten below the wrap");
    check(c->sndNxt.value() == 20, "SND.NXT wrapped to 20");

    // Peer acks the first 10 (up to 0xffffffff+1 == 0).
    auto a1 = segment(peerPort, c->localPort, 3001, 0, tcp_flag::ack, 65535);
    deliver(stack, a1);
    check(c->sndUna.value() == 0, "an ACK of exactly zero is an advance, not a regression");
    auto a2 = segment(peerPort, c->localPort, 3001, 20, tcp_flag::ack, 65535);
    deliver(stack, a2);
    check(c->sndUna.value() == 20 && c->tx.empty(), "the rest is acknowledged across the wrap");
    auto old = segment(peerPort, c->localPort, 3001, near + 5, tcp_flag::ack, 65535);
    deliver(stack, old);
    check(c->sndUna.value() == 20, "a stale pre-wrap ACK does not move SND.UNA backwards");
}

}   // namespace

int main() {
    std::printf("TCP active open, closing paths, wraparound\n");
    // The whole suite, once for each place in the sequence space the peer may be, over IPv4 and over IPv6
    // (TcpPeerShift.hpp).
    forEachPeerShiftAndFamily([] {
        testConnectEmitsAWellFormedSyn();
        testTheFirstSynsLeaveWithTheNeighboursAnswer();
        testASynToNobodyAsksAsAParkedFrameDoes();
        testAQuestionTheLinkRefusedGoesWithTheNextPass();
        testTwoConnectsPickDistinctPortsAndIsns();
        testASynAckEstablishesAndIsAcked();
        testTheFirstDataAfterAThirdStepTheLinkRefusedIsTaken();
        testTheFirstTimestampAfterAThirdStepTheLinkRefusedIsRecorded();
        testTheWindowAfterAnActiveOpenIsTheBuffersWhateverThePeersSequenceNumbers();
        testDataFlowsBothWaysOnAnActiveConnection();
        testThePeersMssIsFlooredAndCapped();
        testAnIpv6ConnectionAdvertisesAnIpv6Mss();
        testARstAckingOurSynAbortsTheConnect();
        testARstWithAnUnacceptableAckIsIgnoredInSynSent();
        testAnUnacceptableAckInSynSentIsAnsweredWithAReset();
        testTheSynGoesAgainSoonAfterTheResetOfAnUnacceptableAck();
        testTheSynGoesAgainSoonWhenTheResetsBudgetIsSpent();
        testTheSynIsRetransmittedWithBackoffThenGivenUp();
        testAForgedAnswerToEverySynLeavesItsThreeMinutes();
        testAnUnansweredSynAckIsGivenUpLikeAnUnansweredSyn();
        testSimultaneousOpen();
        testTheSynAckOfASimultaneousOpenIsTakenAsASyn();
        testTheSynAckOfASimultaneousOpenCarriesAnUnscaledWindow();
        testASynAckWithAnotherAcknowledgementIsChallengedNotReset();
        testASynAloneInTheSynReceivedOfASimultaneousOpenIsChallenged();
        testSimultaneousCloseGoesThroughClosing();
        testAFinSentAgainThatAcknowledgesOursEndsClosing();
        testTimeWaitReacksARetransmittedFin();
        testARetransmittedFinInCloseWaitIsAcked();
        testDelayedAcksAndWindowUpdatesRunInFinWait();
        testKeepaliveDoesNotProbeWhileDataIsInFlight();
        testOneUnansweredKeepaliveProbeIsNotTheEnd();
        testTheKeepaliveCountsFromALateSynAck();
        testWithoutAnMssOptionTheDefaultIsAssumed();
        testAResetIsObeyedWhenTheReceiveWindowIsShut();
        testAPeerThatTakesWindowBackIsSentNothingNew();
        testAListenLeavesAConnectionAloneAndAResetMayCarryData();
        testThePersistBackoffIsForgottenWhenTheWindowReopens();
        testAZeroWindowProbeThePeerTakesIsDataItAcknowledged();
        testTimeWaitAcceptsANewConnectionOnTheSameTuple();
        testTimeWaitIgnoresAReset();
        testTimeWaitAnswersWhatIsNotAcceptable();
        testTimeWaitReopensOnlyForAProvablyNewerSyn();
        testAReopenedConnectionStartsAboveTheOldOne();
        testTheFinFollowsTheLastDataWithoutWaitingForItsAcknowledgement();
        testAConnectionAnswersFromTheAddressItWasReachedAt();
        testAnActiveConnectionKeepsTheAddressItStartedFrom();
        testAFullPoolGivesUpItsOldestReleasedTimeWait();
        testATimeWaitSlotIsLeftAloneWhileAnotherIsFree();
        testAnInboundConnectionGetsAReleasedTimeWaitSlotToo();
        testAFullPoolGivesUpItsOldestReleasedFinWait2();
        testAFinWait2SlotIsLeftAloneWhileAnotherIsFree();
        testAnAnswerNotDeliveredKeepsItsSlot();
        testAConnectionStillClosingKeepsItsSlot();
        testWithTheSwitchOffALingeringConnectionKeepsItsSlot();
        testAPeerThatNeverLetsUsDeliverIsGivenUpOn();
        testSendingAfterAQuietSpellStartsTheUserTimeoutAfresh();
        testUnacceptableAcksAreAnsweredNotIgnored();
        testTheHandleReportsWhyAConnectionEnded();
        testAnIdleConnectionRestartsFromTheInitialWindow();
        testSegmentsDelivered3Then1Then2AreReassembled();
        testGivingUpOnAConnectionTellsThePeer();
        testUnacknowledgedDataIsGivenUpAfterAHundredSeconds();
        testSequenceNumbersWrapCleanlyOnThePeersSide();
        testOurOwnSequenceSpaceWrapsCleanly();
    });
    testAnOpenToAnAddressThatIsNoHostIsRefused();
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

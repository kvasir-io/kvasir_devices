// Echo reply - the one ICMP path a remote peer can drive at will.
//
// There are two ways the stack answers a ping, and they are not variations of
// one another:
//
//   * TURN THE PACKET AROUND. When the request still lives in the pool packet
//     the driver handed over, the reply IS that packet with two bytes changed
//     and the checksum redone. The payload never moves and nothing is
//     allocated. This is what runs on the device.
//   * COPY IT. A reassembled request does not live in a frame packet - it was
//     rebuilt in the reassembly buffer - so it has to be copied into a fresh
//     pool packet first.
//
// Which one applies is decided by a pointer-containment test: is the ICMP
// message inside the packet we were given? Everything below is about that
// decision, because it was the untested half of this file - the copy path is
// what a plain on_frame() takes, so it was covered incidentally by every other
// test, while the path the hardware actually uses was covered by none.
//
// Getting the containment test wrong is not a dropped ping. `remove_prefix` on
// a wrong offset, applied to a packet the message does not live in, rewrites
// somebody else's buffer.

#include "HostEnvironment.hpp"

#include <chrono>
#include <cstdio>
#include <span>
#include <string>
#include <utility>
#include <vector>

using namespace Kvasir::Net;
using NetFuzz::FuzzClock;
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

Ipv4Address const ourIp{"192.0.2.50"};
Ipv4Address const peerIp{"192.0.2.60"};
MacAddress const  ourMac{"02:00:00:00:00:01"};
MacAddress const  peerMac{"02:00:00:00:00:02"};

constexpr std::uint16_t echoId  = 0xbeef;
constexpr std::uint16_t echoSeq = 0x0007;

// An ICMP echo request: type 8, an identifier and sequence the reply must echo
// back untouched, and a recognisable payload.
std::vector<std::byte> echoRequest(std::size_t payloadBytes) {
    std::vector<std::byte> icmp(8 + payloadBytes, std::byte{0});
    icmp[0] = std::byte{8};   // Echo Request
    storeBigEndian<std::uint16_t>(icmp, 4, echoId);
    storeBigEndian<std::uint16_t>(icmp, 6, echoSeq);
    for(std::size_t i = 0; i < payloadBytes; ++i) {
        icmp[8 + i] = static_cast<std::byte>('a' + (i % 26));
    }
    storeBigEndian<std::uint16_t>(icmp, 2, ipChecksum(std::span<std::byte const>{icmp}));
    return icmp;
}

// Ethernet + IPv4 carrying `payload`, optionally as one fragment of a larger
// datagram. `offset_units` is the fragment offset in 8-byte units, exactly as
// the wire field is.
std::vector<std::byte> ipFrame(std::span<std::byte const> payload,
                               std::uint8_t               protocol,
                               std::uint16_t              identification = 0x1234,
                               std::uint16_t              offsetUnits    = 0,
                               bool                       moreFragments  = false) {
    std::vector<std::byte> frame(14 + 20 + payload.size(), std::byte{0});
    std::ranges::copy(ourMac.octets, frame.begin());
    std::ranges::copy(peerMac.octets, frame.begin() + 6);
    storeBigEndian<std::uint16_t>(frame, 12, 0x0800);

    frame[14] = std::byte{0x45};
    storeBigEndian<std::uint16_t>(frame, 14 + 2, static_cast<std::uint16_t>(20 + payload.size()));
    storeBigEndian<std::uint16_t>(frame, 14 + 4, identification);
    storeBigEndian<std::uint16_t>(
      frame,
      14 + 6,
      static_cast<std::uint16_t>((moreFragments ? 0x2000U : 0U) | (offsetUnits & 0x1fffU)));
    frame[14 + 8] = std::byte{64};   // TTL
    frame[14 + 9] = static_cast<std::byte>(protocol);
    std::ranges::copy(peerIp.octets, frame.begin() + 14 + 12);
    std::ranges::copy(ourIp.octets, frame.begin() + 14 + 16);
    storeBigEndian<std::uint16_t>(frame,
                                  14 + 10,
                                  ipChecksum(std::span<std::byte const>{frame}.subspan(14, 20)));
    std::ranges::copy(payload, frame.begin() + 14 + 20);
    return frame;
}

struct Board {
    NetFuzz::NullLink link;

    Board() {
        FuzzClock::reset();
        link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());
        link.transmitted = 0;
        link.lastFrame.clear();
    }

    Board(Board const&)            = delete;
    Board& operator=(Board const&) = delete;

    // Deliver a frame the way a plain (copying) driver does: the stack gets a
    // span and owns no packet.
    void receiveCopying(std::vector<std::byte>& frame) {
        link.stack.onFrame(std::span<std::byte>{frame}, FuzzClock::now());
    }

    // Deliver it the way the real driver does: the frame already lives in a
    // pool packet, and the stack takes ownership of it.
    void receiveZeroCopy(std::vector<std::byte> const& frame) {
        auto packet = link.stack.host.pool->allocate(frame.size());
        if(!packet) {
            check(false, "the harness could allocate a packet for the zero-copy path");
            return;
        }
        std::ranges::copy(frame, packet.data().begin());
        link.stack.onFrame(std::move(packet), FuzzClock::now());
    }

    // The ICMP message of the last frame emitted, if it was one.
    [[nodiscard]] std::span<std::byte const> lastIcmp() const {
        auto const& f = link.lastFrame;
        if(f.size() < 14 + 20 + 8) { return {}; }
        if(f[14 + 9] != static_cast<std::byte>(std::to_underlying(IpProto::icmp))) { return {}; }
        auto const total = loadBigEndian<std::uint16_t>(std::span<std::byte const>{f}, 14 + 2);
        if(total < 20 || 14U + total > f.size()) { return {}; }
        return std::span<std::byte const>{f}.subspan(14 + 20, total - 20U);
    }

    [[nodiscard]] std::size_t poolFree() const { return link.stack.host.pool->available(); }
};

// Everything a correct reply has to satisfy, in one place: it is an echo reply,
// the identifier and sequence came back untouched (that is how ping matches a
// reply to a request), the payload survived, and the checksum is right.
void checkIsValidEchoReply(Board&                     board,
                           std::span<std::byte const> sentPayload,
                           std::string const&         label) {
    auto const icmp = board.lastIcmp();
    if(icmp.size() < 8) {
        check(false, label + ": an ICMP reply was emitted");
        return;
    }
    check(icmp[0] == std::byte{0}, label + ": the reply is an echo reply (type 0)");
    check(icmp[1] == std::byte{0}, label + ": with code 0");
    check(loadBigEndian<std::uint16_t>(icmp, 4) == echoId,
          label + ": the identifier is echoed back unchanged");
    check(loadBigEndian<std::uint16_t>(icmp, 6) == echoSeq, label + ": so is the sequence number");
    check(icmp.size() == 8 + sentPayload.size(), label + ": the payload length is preserved");
    bool payloadIntact = icmp.size() == 8 + sentPayload.size();
    for(std::size_t i = 0; payloadIntact && i < sentPayload.size(); ++i) {
        if(icmp[8 + i] != sentPayload[i]) { payloadIntact = false; }
    }
    check(payloadIntact, label + ": and the payload comes back byte for byte");
    check(ipChecksum(icmp) == 0, label + ": the reply's checksum is valid");
}

// ---------------------------------------------------------------------------

void testAZeroCopyRequestIsTurnedAround() {
    // The path the hardware takes, and the one nothing covered.
    Board                            board;
    auto const                       payload = echoRequest(32);
    auto const                       frame   = ipFrame(payload, std::to_underlying(IpProto::icmp));
    std::span<std::byte const> const sent{payload.data() + 8, 32};

    board.receiveZeroCopy(frame);
    check(board.link.transmitted == 1, "a zero-copy echo request produces exactly one reply");
    checkIsValidEchoReply(board, sent, "zero-copy");
    check(board.link.stack.host.stats.icmpEchoReplies == 1
            && board.link.stack.host.stats.icmpEchoRepliesUnsent == 0,
          "and the reply is counted as handed to the link");
}

// A ping that goes unanswered has to be somebody's. The rate limit, a broadcast destination and an empty pool
// were counted; a reply the link did not take was not, and neither was one it took - so "the board did not
// answer" and "the answer was lost on the way" could not be told apart from the counters.
void testAReplyTheLinkDoesNotTakeIsCounted() {
    Board      board;
    auto const payload = echoRequest(32);
    auto const frame   = ipFrame(payload, std::to_underlying(IpProto::icmp));
    auto&      stats   = board.link.stack.host.stats;

    board.link.refuseFrames = true;
    board.receiveZeroCopy(frame);
    check(board.link.transmitted == 0, "control: the link refuses, no reply leaves");
    check(stats.icmpEchoRepliesUnsent == 1 && stats.icmpEchoReplies == 0,
          "a reply the link did not take is counted as unsent, and not as a reply");

    board.link.refuseFrames = false;
    board.receiveZeroCopy(frame);
    check(board.link.transmitted == 1 && stats.icmpEchoReplies == 1
            && stats.icmpEchoRepliesUnsent == 1,
          "the next one leaves and is counted as a reply");
}

void testTheTurnAroundDoesNotAllocate() {
    // The whole point of turning the packet around: the reply is the request,
    // so answering costs no buffer. Proved by leaving the pool with NOTHING
    // free except the packet carrying the request - on the copying path there
    // would be no packet to build a reply in, and the ping would go unanswered.
    Board      board;
    auto const payload = echoRequest(16);
    auto const frame   = ipFrame(payload, std::to_underlying(IpProto::icmp));

    // Take the request's packet first, then drain everything else.
    auto request = board.link.stack.host.pool->allocate(frame.size());
    check(static_cast<bool>(request), "a packet is available for the request");
    std::ranges::copy(frame, request.data().begin());

    std::vector<Packet<FuzzTraits>> hoarded;
    while(true) {
        auto p = board.link.stack.host.pool->allocate(64);
        if(!p) { break; }
        hoarded.push_back(std::move(p));
    }
    check(board.poolFree() == 0, "the pool is empty apart from the request itself");

    board.link.stack.onFrame(std::move(request), FuzzClock::now());
    check(board.link.transmitted == 1,
          "the ping is answered even with an empty pool, because nothing was allocated");
    std::span<std::byte const> const sent{payload.data() + 8, 16};
    checkIsValidEchoReply(board, sent, "empty pool");
}

void testAReassembledRequestIsCopiedInstead() {
    // The containment test's other answer. A fragmented request is rebuilt in
    // the reassembly buffer, so the message does NOT live inside the packet the
    // driver handed over - even though there IS one. Turning that packet around
    // would send back whatever bytes happen to sit at the computed offset.
    //
    // Delivered zero-copy on purpose: with a null owner the branch is never
    // reached, and it is precisely the "owner exists but the message is
    // elsewhere" case that has to fall through to the copy.
    Board                            board;
    auto const                       payload = echoRequest(16);   // 24 bytes total: 8 header + 16
    std::span<std::byte const> const whole{payload};

    auto const first = ipFrame(whole.first(16), std::to_underlying(IpProto::icmp), 0x4321, 0, true);
    auto const second
      = ipFrame(whole.subspan(16), std::to_underlying(IpProto::icmp), 0x4321, 2, false);

    board.receiveZeroCopy(first);
    check(board.link.transmitted == 0, "the first fragment alone is not answered");
    board.receiveZeroCopy(second);

    check(board.link.transmitted == 1, "the reassembled request is answered once");
    std::span<std::byte const> const sent{payload.data() + 8, 16};
    checkIsValidEchoReply(board, sent, "reassembled");
}

void testAReassembledRequestIsDroppedWhenThePoolIsEmpty() {
    // The copy path's failure mode. It must be a dropped ping - which a peer
    // simply retries - and never a partial reply or a crash.
    Board                            board;
    auto const                       payload = echoRequest(16);
    std::span<std::byte const> const whole{payload};

    auto first  = ipFrame(whole.first(16), std::to_underlying(IpProto::icmp), 0x5555, 0, true);
    auto second = ipFrame(whole.subspan(16), std::to_underlying(IpProto::icmp), 0x5555, 2, false);

    board.receiveCopying(first);
    board.receiveCopying(second);
    auto const answeredWithAFullPool = board.link.transmitted;
    check(answeredWithAFullPool == 1, "control: with buffers free, the reply is sent");

    // Now the same exchange with nothing left to copy into.
    Board                           starved;
    std::vector<Packet<FuzzTraits>> hoarded;
    while(true) {
        auto p = starved.link.stack.host.pool->allocate(64);
        if(!p) { break; }
        hoarded.push_back(std::move(p));
    }
    check(starved.poolFree() == 0, "the pool is empty");

    auto third  = ipFrame(whole.first(16), std::to_underlying(IpProto::icmp), 0x6666, 0, true);
    auto fourth = ipFrame(whole.subspan(16), std::to_underlying(IpProto::icmp), 0x6666, 2, false);
    auto const exhausted = starved.link.stack.host.stats.packetPoolExhausted;
    starved.receiveCopying(third);
    starved.receiveCopying(fourth);
    check(starved.link.transmitted == 0, "with an empty pool the ping is dropped, not half-sent");
    check(starved.link.stack.host.stats.packetPoolExhausted == exhausted + 1,
          "and the pool is counted as the reason, once");

    // And the stack recovers: hand the buffers back and it answers again.
    hoarded.clear();
    auto fifth = ipFrame(whole.first(16), std::to_underlying(IpProto::icmp), 0x7777, 0, true);
    auto sixth = ipFrame(whole.subspan(16), std::to_underlying(IpProto::icmp), 0x7777, 2, false);
    starved.receiveCopying(fifth);
    starved.receiveCopying(sixth);
    check(starved.link.transmitted == 1, "and answers again once buffers come back");
}

void testABroadcastPingIsNotAnsweredOnEitherPath() {
    // RFC 1122 section 3.2.2.6, the smurf amplifier. Worth asserting on the
    // zero-copy path specifically: the destination test happens above this
    // code, so a rearrangement that moved the turn-around earlier would answer
    // it. One forged broadcast ping makes every host reply to the victim at
    // once.
    Board      board;
    auto const payload = echoRequest(16);
    auto       frame   = ipFrame(payload, std::to_underlying(IpProto::icmp));
    // Readdress it to the subnet broadcast, at both layers.
    for(std::size_t i = 0; i < 6; ++i) { frame[i] = std::byte{0xff}; }
    Ipv4Address const broadcast{"192.0.2.255"};
    std::ranges::copy(broadcast.octets, frame.begin() + 14 + 16);
    storeBigEndian<std::uint16_t>(frame, 14 + 10, 0);
    storeBigEndian<std::uint16_t>(frame,
                                  14 + 10,
                                  ipChecksum(std::span<std::byte const>{frame}.subspan(14, 20)));

    board.receiveZeroCopy(frame);
    check(board.link.transmitted == 0, "a broadcast ping is not answered on the zero-copy path");
}

void testAStackWithNoPoolDoesNotAnswer() {
    // A defensive guard rather than a reachable state: NetStack wires host.pool
    // up in its own constructor, so a running stack always has one. It is
    // tested anyway because the copy path dereferences that pointer, and the
    // cost of the check is one comparison against the cost of the alternative.
    //
    // The state is fabricated deliberately and put back straight away - nothing
    // else in this file should run without a pool.
    Board      board;
    auto const payload = echoRequest(16);
    auto       frame   = ipFrame(payload, std::to_underlying(IpProto::icmp));

    auto* const saved          = board.link.stack.host.pool;
    board.link.stack.host.pool = nullptr;
    board.receiveCopying(frame);
    board.link.stack.host.pool = saved;

    check(board.link.transmitted == 0, "a stack with no packet pool answers nothing");
    // And it is not wedged by having been asked.
    board.receiveCopying(frame);
    check(board.link.transmitted == 1, "and answers normally once the pool is back");
}

}   // namespace

int main() {
    std::printf("ICMP echo reply\n");
    testAZeroCopyRequestIsTurnedAround();
    testAReplyTheLinkDoesNotTakeIsCounted();
    testTheTurnAroundDoesNotAllocate();
    testAReassembledRequestIsCopiedInstead();
    testAReassembledRequestIsDroppedWhenThePoolIsEmpty();
    testABroadcastPingIsNotAnsweredOnEitherPath();
    testAStackWithNoPoolDoesNotAnswer();

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

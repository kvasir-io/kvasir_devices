// What a connection has parked out of order lives no longer than the connection - whichever way it ends.
//
// The out-of-order table (TcpOutOfOrder.hpp) is shared by every connection, and a block in it names its connection
// by the slot (OooBlock::owner). A block a SACK block has reported stays until it is delivered or its connection ends
// (OooBlock::told): no newcomer may evict it, since giving it up is reneging (RFC 2018 section 8). A connection that
// ended without giving its blocks back would therefore keep them for good - their pool packets, and entries of the
// table nobody can take - and the next connection in the same slot would inherit them as its own: reported in its
// SACK option, and delivered into its stream as soon as its sequence numbers reach them. Tcp::toClosed gives them
// back, and every way a connection ends or gives its slot up goes through it; before this test nothing showed that
// it does (taking the release out failed no test).
//
// Each case parks four segments of a connection, all of them reported, ends the connection, and asks: are the pool
// packets back; does the slot's next connection get its own out-of-order data parked and reported, and nothing else;
// and does its stream hold what its peer sent and nothing more - though its sequence numbers are chosen to run
// straight into the old connection's blocks. One connection slot, so that the next connection has the old one's;
// and once two connections sharing the table, one of which ends: it gives up its own blocks, and none of the other's.
// The peer is the test; its segments are 300 octets.

#include "TcpTestHelpers.hpp"

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <initializer_list>
#include <ranges>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

using namespace Kvasir::Net;
using namespace KvasirTcpTest;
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

// One connection slot, so that the next connection takes the one the last had; four out-of-order blocks, which one
// connection fills; packets enough that parking is never refused for want of them (TcpOutOfOrder::oooPoolReserve).
struct OneSlot : NetFuzz::FuzzSizing {
    static constexpr TcpSizing    tcp{.connections = 1,
                                      .listeners   = 2,
                                      .rxBytes     = 4096,
                                      .txBytes     = 4096,
                                      .oooBlocks   = 4};
    static constexpr PacketSizing packets{.count = 32, .largeSlots = 2};
};

// The same without the user timeout (RFC 9293 section 3.10.8), so that the retransmission budget (R2, section 3.8.3)
// is what gives up.
struct OneSlotNoUserTimeout : OneSlot {
    static constexpr std::chrono::milliseconds tcpUserTimeout{0};
};

// And the other way round: retransmissions that outlast the user timeout. The handshake is the first RTT sample
// (RFC 6298 section 2.2), a round trip of ~0 here, so the timer starts at 201 ms (SRTT + tcpRtoMin) and eight
// timeouts in a row give up 102.7 s after the data left (NetTraits::tcpMaxRetries) - before the user timeout's 120 s.
struct OneSlotManyRetries : OneSlot {
    static constexpr std::uint8_t tcpMaxRetries = 12;
};

// Two slots sharing the table of four.
struct TwoSlots : OneSlot {
    static constexpr TcpSizing tcp{.connections = 2,
                                   .listeners   = 2,
                                   .rxBytes     = 4096,
                                   .txBytes     = 4096,
                                   .oooBlocks   = 4};
};

template<typename Sizing>
struct SlotConfig {
    using Traits = ResolvedTraits<Sizing>;

    static constexpr MacAddress       mac      = "02:00:00:00:00:01"_mac;
    static constexpr std::string_view hostname = "slot";
    static constexpr StaticIpConfig   ipConfig{"192.0.2.50"_ip,
                                               "192.0.2.1"_gateway,
                                               "255.255.255.0"_subnet_mask};
};

inline constexpr std::uint16_t listening = 8080;
inline constexpr std::uint16_t mss       = 300;   // what the peer's SYN allows

// A peer of the test: its port and ours, its initial sequence number, and what its octets are made of.
struct Peer {
    std::uint16_t port{};
    std::uint32_t iss{};
    std::uint8_t  salt{};
    std::uint16_t ours{listening};

    // The octet `at` octets into its stream.
    [[nodiscard]] std::byte octet(std::uint32_t at) const {
        return static_cast<std::byte>((at * 7U + salt) & 0xffU);
    }

    // Its sequence number `at` octets into its stream (the SYN takes the initial one).
    [[nodiscard]] std::uint32_t seq(std::uint32_t at) const { return iss + 1U + at; }
};

// A segment we sent: the ports, our sequence number, and the peer's numbers as the peer counts them (peerShift
// taken off) - the acknowledgement, with ACK set, and the SACK blocks.
struct Sent {
    std::uint16_t                                        from{};
    std::uint16_t                                        to{};
    std::uint32_t                                        seq{};
    std::uint32_t                                        ack{};
    std::uint8_t                                         flags{};
    std::vector<std::pair<std::uint32_t, std::uint32_t>> blocks{};
};

template<typename Sizing>
struct Board {
    using Config = SlotConfig<Sizing>;
    using Traits = typename Config::Traits;
    using Stack  = NetStack<FuzzClock, Config>;

    Stack             stack;
    std::vector<Sent> sent;
    // The peer answers the stack's questions for its address: a case that waits minutes for its retransmissions
    // or keepalives to run out is not about the peer vanishing.
    NetFuzz::NeighborResponder neighbors{};

    Board() : stack{NetFuzz::testKey(0x5107 + keySalt)} {
        FuzzClock::reset();
        stack.host.packetSink    = PacketSink<Traits>::template bind<&Board::sink>(*this);
        stack.dhcpClient.enabled = false;
        stack.dhcpv6.enabled     = false;
        addressed();
        (void)stack.tcpListen(listening);
    }

    Board(Board const&)            = delete;
    Board& operator=(Board const&) = delete;

    // The host's addresses and its neighbour, as the test link has them; the neighbour answers.
    void addressed() {
        stack.host.ip          = Config::ipConfig.ownIp;
        stack.host.gateway     = Config::ipConfig.gateway;
        stack.host.subnet      = Config::ipConfig.subnetMask;
        stack.host.mac         = Config::mac;
        stack.host.v6LinkLocal = linkLocalFromMac(stack.host.mac);
        meetAnswering(*this);
    }

    bool sink(Packet<Traits>&& frame) {
        auto const             data = frame.data();
        std::vector<std::byte> copy(data.begin(), data.end());
        NetFuzz::requireWellFormed(std::span<std::byte const>{copy}, stack.host.mac);
        neighbors.look(std::span<std::byte const>{copy});
        auto const wire = lastTcpSegment(copy);
        if(!wire) { return true; }
        Sent out{wire->sport, wire->dport, wire->seq, wire->ack, wire->flags, {}};
        // The options behind the fixed header: RFC 9293 section 3.1 (20 octets, then the options up to the data
        // offset), behind IPv4's header (its length in IHL) or IPv6's fixed 40 octets. SACK is kind 5, length 2 + 8
        // a block, each block its left edge and the octet past its right (RFC 2018 section 3).
        std::span<std::byte const> const bytes{copy};
        bool const                       v6 = loadBigEndian<std::uint16_t>(bytes, 12) == 0x86dd;
        std::size_t const                header
          = 14U + (v6 ? 40U : std::to_integer<std::size_t>(copy[14] & std::byte{0x0f}) * 4U);
        std::size_t const options = header + 20U;
        std::size_t const end     = header + wire->dataOffset;
        for(std::size_t at = options; at < end && at < copy.size();) {
            auto const kind = std::to_integer<unsigned>(copy[at]);
            if(kind == 0) { break; }
            if(kind == 1) {
                ++at;
                continue;
            }
            if(at + 1 >= end) { break; }
            auto const size = std::to_integer<std::size_t>(copy[at + 1]);
            if(size < 2) { break; }
            if(kind == 5) {
                for(std::size_t edge = 2; edge + 8 <= size; edge += 8) {
                    out.blocks.emplace_back(
                      loadBigEndian<std::uint32_t>(bytes, at + edge) - peerShift,
                      loadBigEndian<std::uint32_t>(bytes, at + edge + 4) - peerShift);
                }
            }
            at += size;
        }
        sent.push_back(std::move(out));
        return true;
    }

    [[nodiscard]] auto const& stats() const { return stack.host.stats; }

    [[nodiscard]] std::size_t freePackets() const { return stack.host.pool->available(); }

    // `time` passes in steps of `step`, the timers run after each; what the peer answers arrives before.
    void pass(std::chrono::milliseconds time,
              std::chrono::milliseconds step = 10ms) {
        for(auto left = time; left.count() > 0; left -= step) {
            neighbors.answer(stack);
            FuzzClock::advance(step);
            stack.serviceFast(FuzzClock::now());
            stack.serviceSlow(FuzzClock::now());
        }
    }

    // The last segment we sent to `peer`, or null.
    [[nodiscard]] Sent const* lastTo(Peer const& peer) const {
        for(Sent const& at : std::views::reverse(sent)) {
            if(at.to == peer.port && at.from == peer.ours) { return &at; }
        }
        return nullptr;
    }
};

// What a SYN of the peer offers: its segment size (RFC 9293 section 3.7.1: kind 2, length 4) and SACK permitted
// (RFC 2018 section 2: kind 4, length 2).
[[nodiscard]] std::vector<std::byte> offer() {
    return {std::byte{2},
            std::byte{4},
            static_cast<std::byte>(mss >> 8),
            static_cast<std::byte>(mss & 0xff),
            std::byte{4},
            std::byte{2}};
}

// The peer opens a connection to the listener: SYN, our SYN-ACK from the backlog, its ACK. The connection - taken
// by the application (Tcp::accept) unless `taken` is false - or null.
template<typename Board>
[[nodiscard]] auto* opens(Board&      board,
                          Peer const& peer,
                          bool        taken = true) {
    auto const options = offer();
    auto syn = segmentWithOptions(peer.port, listening, peer.iss, 0, tcp_flag::syn, 65535, options);
    deliver(board.stack, syn);
    auto const next = NetFuzz::halfOpenAck(board.stack, peer.port);
    if(next) {
        auto third = segment(peer.port, listening, peer.seq(0), *next, tcp_flag::ack, 65535);
        deliver(board.stack, third);
    }
    return taken ? board.stack.tcp.accept(listening) : findConn(board.stack, peer.port, listening);
}

// We open a connection to the peer: our SYN, its SYN-ACK, our ACK. The connection, or null; `peer.ours` is our
// port afterwards.
template<typename Board>
[[nodiscard]] auto* connects(Board& board,
                             Peer&  peer) {
    board.sent.clear();
    auto* c = board.stack.tcp.connect(inFamily(peerIp), peer.port, FuzzClock::now());
    if(c == nullptr || board.sent.empty() || (board.sent.back().flags & tcp_flag::syn) == 0) {
        return static_cast<decltype(c)>(nullptr);
    }
    peer.ours          = c->localPort;
    auto const options = offer();
    auto       synAck = segmentWithOptions(peer.port,
                                           peer.ours,
                                           peer.iss,
                                           board.sent.back().seq + 1U,
                                           static_cast<std::uint8_t>(tcp_flag::syn | tcp_flag::ack),
                                           65535,
                                           options);
    deliver(board.stack, synAck);
    return c->established() ? c : nullptr;
}

// The peer sends `size` of its octets from `at` on, acknowledging `ack` of ours.
template<typename Board>
void sends(Board&        board,
           Peer const&   peer,
           std::uint32_t at,
           std::size_t   size,
           std::uint32_t ack) {
    std::vector<std::byte> payload(size);
    for(std::size_t index = 0; index < size; ++index) {
        payload[index] = peer.octet(at + static_cast<std::uint32_t>(index));
    }
    auto arriving = segment(peer.port, peer.ours, peer.seq(at), ack, tcp_flag::ack, 65535, payload);
    deliver(board.stack, arriving);
    board.stack.tcp.service(FuzzClock::now());
}

// A segment of the peer without data: `flags` at `at` octets into its stream, acknowledging `ack` of ours.
template<typename Board>
void signals(Board&        board,
             Peer const&   peer,
             std::uint32_t at,
             std::uint8_t  flags,
             std::uint32_t ack) {
    auto arriving = segment(peer.port, peer.ours, peer.seq(at), ack, flags, 65535);
    deliver(board.stack, arriving);
    board.stack.tcp.service(FuzzClock::now());
}

// Whether the last segment to `peer` acknowledges `ack` of its octets and reports exactly the SACK blocks `edges`
// gives, as octets of its stream: the left edge and the octet past the right of each, in the order sent.
template<typename Board>
[[nodiscard]] bool lastSaid(Board const&                         board,
                            Peer const&                          peer,
                            std::uint32_t                        ack,
                            std::initializer_list<std::uint32_t> edges) {
    Sent const* last = board.lastTo(peer);
    if(last == nullptr || (last->flags & tcp_flag::ack) == 0 || last->ack != peer.seq(ack)
       || 2 * last->blocks.size() != edges.size())
    {
        return false;
    }
    auto const* edge = edges.begin();
    for(auto const& [left, right] : last->blocks) {
        if(left != peer.seq(edge[0]) || right != peer.seq(edge[1])) { return false; }
        edge += 2;
    }
    return true;
}

// Whether the application reads exactly `count` octets, those of `peer`'s stream from its start.
template<typename Connection>
[[nodiscard]] bool readsExactly(Connection& connection,
                                Peer const& peer,
                                std::size_t count) {
    std::vector<std::byte> read(count + 2048);
    std::size_t            got = 0;
    for(int round = 0; round < 10; ++round) {
        got += connection.receive(std::span<std::byte>{read}.subspan(got)).size();
    }
    bool intact = got == count;
    for(std::size_t index = 0; intact && index < got; ++index) {
        intact = read[index] == peer.octet(static_cast<std::uint32_t>(index));
    }
    return intact;
}

// How a connection holding reported out-of-order data ends.
enum class Ending {
    peerReset,          // the peer's RST, at RCV.NXT
    applicationAbort,   // the application's abort(): our RST
    retransmissions,    // our data unacknowledged past tcpMaxRetries
    userTimeout,        // our data undeliverable for tcpUserTimeout
    addressLost,        // the IPv4 address it was opened on went
    keepalive,          // the idle peer stopped answering our probes
    linkLost,           // the link went
    finWait2,           // our FIN acknowledged, the peer's never came
    // The peer's FIN in front of data it had sent: its stream ends at the FIN (RFC 9293 section 3.10.7.4, the
    // eighth step), and what lies behind it is never delivered - it stays parked until the connection ends. Not what
    // a peer should send; what a peer can send.
    timeWait,           // TIME-WAIT served out
    timeWaitGivesWay,   // TIME-WAIT given up for the next connection, no slot being free (Tcp::alloc)
    timeWaitReopened,   // TIME-WAIT reopened by the peer's new SYN (RFC 9293 section 3.6.1, MAY-2)
    lastAck,            // the peer closed first, then we did: LAST-ACK, our FIN acknowledged
};

struct Case {
    Ending      ending;
    char const* what;
    bool        weOpen{false};       // the connection holding the blocks is our active open
    bool        weOpenNext{false};   // the slot's next connection is
    // The application took the connection. One it never took has no handle to release: toClosed gives its slot
    // back by itself (the reclaim that keeps a SYN flood from filling the pool), and alloc hands it out again.
    bool taken{true};
};

// The connection ends as `ending` says; whether it did. In TIME-WAIT it still lingers, everywhere else it is
// closed.
template<typename Board,
         typename Connection>
[[nodiscard]] bool ends(Board&       board,
                        Peer const&  peer,
                        Connection*  c,
                        Ending const ending) {
    auto const ourNext = [&] { return c->sndNxt.value(); };
    auto const quiet   = [&](std::chrono::milliseconds limit) {
        for(auto waited = 0ms; waited < limit && c->state != TcpState::closed; waited += 100ms) {
            board.pass(100ms, 100ms);
        }
    };
    // Our FIN out, and the peer's acknowledgement of it.
    auto const finAcknowledged = [&] {
        c->close();
        board.pass(10ms);
        signals(board, peer, 0, tcp_flag::ack, ourNext());
        return c->state == TcpState::finWait2;
    };
    std::vector<std::byte> const ours(300, std::byte{0x6f});
    bool                         ended = false;
    switch(ending) {
    case Ending::peerReset:
        {
            // Read before service() runs: a connection the application never took is reclaimed there at once.
            auto reset = segment(peer.port, peer.ours, peer.seq(0), 0, tcp_flag::rst, 0);
            deliver(board.stack, reset);
            ended = c->reason() == TcpCloseReason::peerRst;
            break;
        }
    case Ending::applicationAbort:
        c->abort();
        board.pass(10ms);
        ended = c->reason() == TcpCloseReason::userAbort;
        break;
    case Ending::retransmissions:
        (void)c->send(std::span<std::byte const>{ours});
        quiet(400s);
        ended = c->reason() == TcpCloseReason::retransmitLimit;
        break;
    case Ending::userTimeout:
        (void)c->send(std::span<std::byte const>{ours});
        quiet(400s);
        ended = c->reason() == TcpCloseReason::userTimeout;
        break;
    case Ending::addressLost:
        board.stack.host.ip = Ipv4Address{"192.0.2.51"};
        board.pass(10ms);
        ended = c->reason() == TcpCloseReason::addressLost;
        board.addressed();
        board.pass(10ms);
        break;
    case Ending::keepalive:
        quiet(400s);
        ended = c->reason() == TcpCloseReason::keepalive;
        break;
    case Ending::linkLost:
        board.stack.onLinkLost(FuzzClock::now());
        ended = c->reason() == TcpCloseReason::linkLost;
        board.addressed();
        break;
    case Ending::finWait2:
        if(!finAcknowledged()) { break; }
        quiet(400s);
        ended = c->reason() == TcpCloseReason::finWait2;
        break;
    case Ending::timeWait:
    case Ending::timeWaitGivesWay:
    case Ending::timeWaitReopened:
        if(!finAcknowledged()) { break; }
        signals(board, peer, 0, tcp_flag::fin | tcp_flag::ack, ourNext());
        ended = c->state == TcpState::timeWait;
        if(ending == Ending::timeWait) {
            quiet(60s);
            ended = ended && c->state == TcpState::closed && c->reason() == TcpCloseReason::peerFin;
        }
        break;
    case Ending::lastAck:
        signals(board, peer, 0, tcp_flag::fin | tcp_flag::ack, ourNext());
        if(c->state != TcpState::closeWait) { break; }
        c->close();
        board.pass(10ms);
        if(c->state != TcpState::lastAck) { break; }
        signals(board, peer, 1, tcp_flag::ack, ourNext());
        ended = c->reason() == TcpCloseReason::peerFin;
        break;
    }
    return ended;
}

template<typename Sizing>
void testAConnectionEnding(Case const& how) {
    std::printf("%s%s%s%s\n",
                how.what,
                how.weOpen ? " (we opened it)" : "",
                how.weOpenNext ? " (we open the next)" : "",
                how.taken ? "" : " (the application never took it)");
    if(how.ending == Ending::addressLost && peerOverIpv6) {
        std::printf("  (an IPv4 address only)\n");
        return;
    }
    Board<Sizing> board;
    Peer          first{.port = 40000, .iss = 1000, .salt = 3};
    auto*         c = how.weOpen ? connects(board, first) : opens(board, first, how.taken);
    if(c == nullptr || !c->established()) {
        check(false, "precondition: an established connection");
        return;
    }
    std::size_t const freePackets = board.freePackets();

    // Four segments behind a hole of 300 octets: all four parked, and reported in one block.
    for(std::uint32_t at = 300; at < 1500; at += 300) {
        sends(board, first, at, 300, c->sndNxt.value());
    }
    check(board.stats().tcpOutOfOrderParked == 4 && board.freePackets() == freePackets - 4
            && lastSaid(board, first, 0, {300, 1500}),
          "precondition: four segments parked, in four pool packets, and reported");

    check(ends(board, first, c, how.ending), "precondition: the connection ends so");
    if(how.taken) { board.stack.tcp.release(c); }   // the application lets go
    board.pass(10ms);
    if(c->state == TcpState::closed) {
        check(board.freePackets() == freePackets,
              "once it is closed, its four pool packets are back");
    }

    // The slot's next connection. Its sequence numbers put the old connection's first block 300 octets into its
    // stream - where they would have been for the old one; 200 when its SYN has to come after the old one's
    // sequence numbers, to reopen TIME-WAIT - and it opens from another port when TIME-WAIT is to give way.
    Peer next{.port = 40000, .iss = 1000, .salt = 0x55};
    if(how.ending == Ending::timeWaitGivesWay) { next.port = 40001; }
    if(how.ending == Ending::timeWaitReopened) { next.iss = 1100; }
    auto const recycledBefore = board.stats().tcpTimeWaitRecycled;
    auto*      d              = how.weOpenNext ? connects(board, next) : opens(board, next);
    if(d != c || !d->established()) {
        check(false, "precondition: the next connection is established, in the same slot");
        return;
    }
    if(how.ending == Ending::timeWaitGivesWay) {
        check(board.stats().tcpTimeWaitRecycled == recycledBefore + 1,
              "precondition: TIME-WAIT gave its slot up for it");
    }
    check(board.freePackets() == freePackets, "the old connection's pool packets are back");

    auto const parked  = board.stats().tcpOutOfOrderParked;
    auto const dropped = board.stats().tcpOutOfOrderDropped;
    sends(board, next, 1800, 300, d->sndNxt.value());
    sends(board, next, 2400, 300, d->sndNxt.value());
    check(board.stats().tcpOutOfOrderParked == parked + 2
            && board.stats().tcpOutOfOrderDropped == dropped,
          "the next connection's out-of-order segments are parked: the table is free again");
    check(lastSaid(board, next, 0, {2400, 2700, 1800, 2100}),
          "and reported, newest first - nothing of the old connection's");

    std::uint32_t const meets = first.seq(300) - next.seq(0);
    sends(board, next, 0, meets, d->sndNxt.value());
    // In order: its acknowledgement may wait for the delay (Traits::tcpDelayedAck).
    board.pass(100ms);
    check(lastSaid(board, next, meets, {2400, 2700, 1800, 2100}),
          "its data up to where the old blocks lay: acknowledged as far as it goes, not into them ("
            + std::to_string(meets) + " octets)");
    check(readsExactly(*d, next, meets),
          "the application reads its peer's octets, nothing of the old connection's");
}

// A connection's end gives up its own blocks, and no other connection's: those stay - giving reported data up is
// reneging (RFC 2018 section 8) - and go in when their hole is filled. Two of each connection in the table of four;
// one connection is reset, and the next connection in its slot parks two of its own, in the entries it had.
void testAnEndGivesUpItsOwnBlocksOnly() {
    std::printf("two connections share the table, and one of them ends\n");
    Board<TwoSlots> board;
    Peer            stays{.port = 40000, .iss = 1000, .salt = 3};
    Peer            goes{.port = 40001, .iss = 5000, .salt = 0x29};
    auto*           kept  = opens(board, stays);
    auto*           ended = opens(board, goes);
    if(kept == nullptr || ended == nullptr || kept == ended) {
        check(false, "precondition: two connections the application holds");
        return;
    }
    std::size_t const freePackets = board.freePackets();
    for(std::uint32_t at = 300; at < 900; at += 300) {
        sends(board, stays, at, 300, kept->sndNxt.value());
        sends(board, goes, at, 300, ended->sndNxt.value());
    }
    check(board.stats().tcpOutOfOrderParked == 4 && board.freePackets() == freePackets - 4
            && lastSaid(board, stays, 0, {300, 900}) && lastSaid(board, goes, 0, {300, 900}),
          "precondition: two segments of each parked and reported, the table full");

    signals(board, goes, 0, tcp_flag::rst, 0);
    board.stack.tcp.release(ended);
    board.pass(10ms);
    check(ended->state == TcpState::closed && board.freePackets() == freePackets - 2,
          "one is reset: its two pool packets are back, the other's two still held");

    Peer  next{.port = 40002, .iss = 5000, .salt = 0x55};
    auto* d = opens(board, next);
    if(d != ended) {
        check(false, "precondition: the next connection has the slot of the one that ended");
        return;
    }
    auto const parked  = board.stats().tcpOutOfOrderParked;
    auto const dropped = board.stats().tcpOutOfOrderDropped;
    sends(board, next, 1800, 300, d->sndNxt.value());
    sends(board, next, 2400, 300, d->sndNxt.value());
    check(board.stats().tcpOutOfOrderParked == parked + 2
            && board.stats().tcpOutOfOrderDropped == dropped,
          "the next connection parks two segments of its own, in the entries the ended one had");

    sends(board, stays, 0, 300, kept->sndNxt.value());
    check(
      lastSaid(board, stays, 900, {}),
      "the other connection's hole is filled: its acknowledgement takes in the data it reported");
    check(readsExactly(*kept, stays, 900), "and its application reads all 900 octets in order");
}

constexpr std::array cases{
  Case{.ending = Ending::peerReset, .what = "the peer resets it", .weOpen = true},
  Case{.ending = Ending::peerReset, .what = "the peer resets it", .taken = false},
  Case{.ending = Ending::applicationAbort, .what = "the application aborts it", .weOpenNext = true},
  Case{.ending = Ending::retransmissions, .what = "its retransmissions run out"},
  Case{.ending = Ending::userTimeout, .what = "its user timeout runs out"},
  Case{.ending = Ending::addressLost, .what = "its address goes"},
  Case{.ending = Ending::keepalive, .what = "keepalive gives up on it"},
  Case{.ending = Ending::linkLost, .what = "the link goes"},
  Case{.ending = Ending::finWait2, .what = "FIN-WAIT-2 runs out"},
  Case{.ending = Ending::timeWait,
       .what   = "the peer's FIN in front of its data, TIME-WAIT served out"},
  Case{.ending = Ending::timeWaitGivesWay,
       .what   = "the peer's FIN in front of its data, TIME-WAIT gives way"},
  Case{.ending = Ending::timeWaitReopened,
       .what   = "the peer's FIN in front of its data, TIME-WAIT reopened"},
  Case{.ending = Ending::lastAck,
       .what   = "the peer's FIN in front of its data, then ours: LAST-ACK"},
};

}   // namespace

int main() {
    std::printf("what a connection parked out of order ends with it\n");
    forEachPeerShiftAndFamily([] {
        for(auto const& how : cases) {
            if(how.ending == Ending::retransmissions) {
                testAConnectionEnding<OneSlotNoUserTimeout>(how);
            } else if(how.ending == Ending::userTimeout) {
                testAConnectionEnding<OneSlotManyRetries>(how);
            } else {
                testAConnectionEnding<OneSlot>(how);
            }
        }
        testAnEndGivesUpItsOwnBlocksOnly();
    });

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

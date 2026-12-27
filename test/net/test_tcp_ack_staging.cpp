// Acknowledgements in the driver's staging ring (Tcp::takeOlderAcksPlace, TxStagingRing::supersede).
//
// A driver whose link takes a frame only now and then - a radio, against its chip's credit - lets the staging ring
// fill (TxStagingRing.hpp). An acknowledgement without data says where the connection stands, so of two in the ring the
// newer says all the older one does, and takes its place: a connection has one there. Not the ring's front, which the
// driver may be half way through; not across another segment of the connection; and what tells the peer of a loss - out
// of order, a duplicate, a hole filled, SACK blocks - keeps its own frame. That with a reserve (txStagingReserve). In
// front of every ring: into a full one no acknowledgement is built, and a SYN's answer it had no room for goes when
// there is room, not when the timer asks.
//
// The driver is the test: what the stack stages stays in the ring until leave().

#include "TcpTestHelpers.hpp"
#include "kvasir/Net/TxStagingRing.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <span>
#include <string>
#include <utility>
#include <vector>

using namespace Kvasir::Net;
using namespace KvasirTcpTest;
using namespace std::chrono_literals;

namespace {

int failures = 0;

void check(bool               ok,
           std::string const& what) {
    std::printf("  %-104s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

// A staging ring of six frames, `Reserve` of them kept from TCP's new data.
template<std::size_t Reserve>
struct Sizing : NetFuzz::FuzzSizing {
    static constexpr TcpSizing     tcp{.connections = 3,
                                       .listeners   = 2,
                                       .rxBytes     = 16384,
                                       .txBytes     = 1024,
                                       .oooBlocks   = 8};
    static constexpr PacketSizing  packets{.count = 16, .largeSlots = 1};
    static constexpr ServiceSizing services{.txStagingFrames = 6, .txStagingReserve = Reserve};
};

template<std::size_t Reserve>
struct Config {
    using Traits = ResolvedTraits<Sizing<Reserve>>;

    static constexpr MacAddress       mac      = "02:00:00:00:00:01"_mac;
    static constexpr std::string_view hostname = "staging";
    static constexpr StaticIpConfig   ipConfig{"192.0.2.50"_ip,
                                               "192.0.2.1"_gateway,
                                               "255.255.255.0"_subnet_mask};
};

constexpr std::uint16_t listening = 8080;
constexpr std::uint16_t ours      = 40000;   // the connection looked at
constexpr std::uint16_t others    = 40001;   // the one that crowds the ring
constexpr std::uint16_t late      = 40002;   // the one that opens beside them

// xorshift32, the same numbers everywhere.
struct Random {
    std::uint32_t state;

    std::uint32_t operator()(std::uint32_t below) {
        state ^= state << 13U;
        state ^= state >> 17U;
        state ^= state << 5U;
        return (state >> 8U) % below;
    }
};

template<std::size_t Reserve>
struct Board {
    using Traits = typename Config<Reserve>::Traits;
    using Stack  = NetStack<FuzzClock, Config<Reserve>>;

    Stack                 stack{NetFuzz::testKey(0x51a6 + keySalt)};
    TxStagingRing<Traits> ring{};
    bool                  refusing{false};   // the driver takes no frame, though its ring has room
    bool                  losing{false};     // it takes them, and stages none (FaultKind::txDrop)
    std::size_t           refused{0};        // frames offered and not taken
    std::vector<WireSegment> wire{};
    std::size_t              datagrams{0};   // left beside them

    // Every TCP frame the ring took, in that order; where its octets lie names it while it waits.
    struct Staged {
        std::byte const* octets;
        WireSegment      segment;
        bool             tellsOfALoss;
    };

    std::vector<Staged>      staged{};
    std::vector<std::size_t> left{};   // which of them have left, in the order they did
    bool toldOfALoss{false};           // what the stack is given answers so (testAnyOrderOfEvents)

    Board() {
        FuzzClock::reset();
        FuzzClock::advance(5s);
        stack.host.packetSink    = PacketSink<Traits>::template bind<&Board::stage>(*this);
        stack.host.ip            = Config<Reserve>::ipConfig.ownIp;
        stack.host.gateway       = Config<Reserve>::ipConfig.gateway;
        stack.host.subnet        = Config<Reserve>::ipConfig.subnetMask;
        stack.host.mac           = Config<Reserve>::mac;
        stack.host.v6LinkLocal   = linkLocalFromMac(stack.host.mac);
        stack.dhcpClient.enabled = false;
        stack.dhcpv6.enabled     = false;
        stack.host.stagesInto(ring);
        meet(stack);
        (void)stack.tcpListen(listening);
    }

    Board(Board const&)            = delete;
    Board& operator=(Board const&) = delete;

    bool stage(Packet<Traits>&& frame) {
        if(losing) { return true; }
        auto const octets  = frame.data();
        auto const segment = lastTcpSegment(std::vector<std::byte>(octets.begin(), octets.end()));
        bool const taken   = !refusing && ring.push(std::move(frame));
        refused += taken ? 0U : 1U;
        if(taken && segment) { staged.push_back({octets.data(), *segment, toldOfALoss}); }
        return taken;
    }

    // The oldest `count` frames go to the wire.
    void leave(std::size_t count = std::numeric_limits<std::size_t>::max()) {
        for(; count != 0 && !ring.empty(); --count) {
            auto const                   data = ring.front()->data();
            std::vector<std::byte> const copy(data.begin(), data.end());
            NetFuzz::requireWellFormed(std::span<std::byte const>{copy}, stack.host.mac);
            if(auto const segment = lastTcpSegment(copy)) {
                wire.push_back(*segment);
                auto const last
                  = std::ranges::find(staged.rbegin(), staged.rend(), data.data(), &Staged::octets);
                left.push_back(static_cast<std::size_t>(staged.rend() - last) - 1);
            } else {
                ++datagrams;
            }
            ring.pop();
        }
    }

    void pass() { stack.tcp.service(FuzzClock::now()); }

    [[nodiscard]] auto const& stats() const { return stack.host.stats; }

    // `size` octets from the peer at port `from`, the first of them `at` octets into its stream.
    void data(std::uint16_t from,
              std::uint32_t at,
              std::size_t   size,
              std::uint8_t  flags = tcp_flag::ack) {
        std::vector<std::byte> const payload(size, std::byte{0x62});
        auto const*                  c = findConn(stack, from, listening);
        if(c == nullptr) { return; }
        auto arriving
          = segment(from, listening, 1001 + at, c->sndNxt.value(), flags, 65535, payload);
        deliver(stack, arriving);
    }

    // The other connection's duplicate acknowledgements, until `frames` wait in the ring.
    void crowd(std::size_t frames) {
        for(int tries = 0; tries < 20 && ring.size() < frames; ++tries) { data(others, 2000, 10); }
        check(ring.size() == frames,
              "precondition: " + std::to_string(frames) + " frames in the ring");
    }

    // What has left for `port` since the last question.
    [[nodiscard]] std::vector<WireSegment> to(std::uint16_t port) {
        std::vector<WireSegment> found;
        for(auto const& one : std::exchange(wire, {})) {
            if(one.dport == port) { found.push_back(one); }
        }
        return found;
    }
};

// The ring's count of the frames that left, private: an explicit instantiation may name such a member all the same (C++
// [temp.spec.general]). It comes round after 2^32 frames, days at what these links carry.
using Ring = TxStagingRing<Board<2>::Traits>;

std::uint32_t& framesLeft(Ring& ring);

template<std::uint32_t Ring::* Count>
struct Reached {
    friend std::uint32_t& framesLeft(Ring& ring) { return ring.*Count; }
};

template struct Reached<&Ring::left_>;

// Two connections, the ring empty.
template<std::size_t Reserve = 2>
struct Crowded : Board<Reserve> {
    using Board<Reserve>::stack;
    using Board<Reserve>::ring;
    using Board<Reserve>::wire;
    using typename Board<Reserve>::Stack;

    decltype(findConn(std::declval<Stack&>(), ours, listening)) c{};

    // Two full segments (of the size a SYN that names none stands for: RFC 9293 section 3.7.1), acknowledged at once.
    std::uint32_t twoSegments{0};

    Crowded()
      : c{establish(stack,
                    listening,
                    ours)} {
        check(c != nullptr && establish(stack, listening, others) != nullptr,
              "precondition: two connections");
        if(c != nullptr) { twoSegments = 2U * c->mss; }
        this->pass();
        this->leave();
        wire.clear();
    }

    // `ahead` frames of the other connection, then one plain acknowledgement of ours.
    void withOneOfOurs(std::size_t ahead) {
        this->crowd(ahead);
        this->data(ours, 0, twoSegments);
        check(ring.size() == ahead + 1,
              "precondition: our acknowledgement is the ring's newest frame");
    }

    // An empty segment of the peer's at `seq`, which acknowledges up to `ack`.
    void fromPeer(std::uint32_t seq,
                  Seq           ack,
                  std::uint8_t  flags) {
        auto arriving = segment(ours, listening, seq, ack.value(), flags, 65535);
        deliver(stack, arriving);
    }

    // The application holds both connections: a closed one keeps its slot and its fields until it lets go.
    void accepted() {
        check(stack.tcp.accept(listening) != nullptr && stack.tcp.accept(listening) != nullptr,
              "precondition: both are accepted");
    }

    void finAgain() { fromPeer(1001, c->sndUna, tcp_flag::ack | tcp_flag::fin); }

    // Ours in `state`, by the peer's FIN; the ring is full, so its acknowledgement is owed.
    void owesTheFinsAnswer(TcpState state) {
        if(state == TcpState::lastAck) { this->data(ours, 0, 0, tcp_flag::ack | tcp_flag::fin); }
        c->close();
        this->pass();
        this->leave();
        if(state == TcpState::timeWait) { this->data(ours, 0, 0); }   // our FIN is acknowledged
        wire.clear();
        this->crowd(ring.capacity());
        finAgain();
        check(c->state == state, "precondition: the state looked at, the ring full");
    }

    // As long as anything goes; what of it was for ours.
    [[nodiscard]] std::vector<WireSegment> settled() {
        for(int i = 0; i < 6; ++i) {
            this->pass();
            this->leave();
        }
        return this->to(ours);
    }
};

// The states nothing is received in any more.
constexpr std::array closingStates{TcpState::timeWait, TcpState::closing, TcpState::lastAck};

[[nodiscard]] std::string_view nameOf(TcpState state) {
    if(state == TcpState::timeWait) { return "TIME-WAIT"; }
    return state == TcpState::closing ? "CLOSING" : "LAST-ACK";
}

[[nodiscard]] bool plainAckOnly(std::vector<WireSegment> const& frames) {
    return frames.size() == 1 && frames.front().flags == tcp_flag::ack;
}

// To whom each frame went, in the order they left.
[[nodiscard]] std::vector<std::uint16_t> portsOf(std::vector<WireSegment> const& frames) {
    std::vector<std::uint16_t> ports;
    ports.reserve(frames.size());
    for(auto const& one : frames) { ports.push_back(one.dport); }
    return ports;
}

void testTheNewerTakesTheOlderOnesPlace() {
    std::printf("an acknowledgement, an older one of its connection in the ring\n");
    Crowded<> on;
    on.withOneOfOurs(1);
    on.data(others, 2000, 10);
    std::size_t const free = on.stack.pool.available();
    for(std::uint32_t i = 1; i <= 3; ++i) { on.data(ours, i * on.twoSegments, on.twoSegments); }
    check(on.ring.size() == 3 && on.refused == 0 && on.stack.pool.available() == free,
          "three more: the ring holds what it held, and so does the packet pool ("
            + std::to_string(on.ring.size()) + " frames)");
    check(!on.c->ackDueAt.set(), "none is owed");
    on.leave();
    check(portsOf(on.wire) == std::vector<std::uint16_t>{others, ours, others},
          "it leaves where the first one stood, before what was staged since");
    auto const sent = on.to(ours);
    check(sent.size() == 1 && sent.front().ack == 1001 + 4 * on.twoSegments
            && sent.front().window == on.c->rx.freeSpace(),
          "and says what the last one said: its number, its window");
}

// The driver may be writing the front into its chip, or have sent the first part of it.
void testTheFrontIsLeftAlone() {
    std::printf("the older one is the ring's front\n");
    Crowded<> on;
    on.withOneOfOurs(0);
    std::byte const* const begun = on.ring.front()->data().data();
    std::vector<std::byte> before(on.ring.front()->data().begin(), on.ring.front()->data().end());
    on.data(ours, on.twoSegments, on.twoSegments);
    auto const now = on.ring.front()->data();
    check(on.ring.size() == 2 && now.data() == begun && std::ranges::equal(now, before),
          "it stays, in its packet, octet for octet; the newer one is behind it");
    on.data(ours, 2 * on.twoSegments, on.twoSegments);
    check(on.ring.size() == 2, "which the next one replaces");
    on.leave(1);
    on.data(ours, 3 * on.twoSegments, on.twoSegments);
    check(on.ring.size() == 2, "the front has left and that one is the front: left alone too");
    on.leave();
    auto const sent = on.to(ours);
    check(sent.size() == 3 && sent[0].ack == 1001 + on.twoSegments
            && sent[1].ack == 1001 + 3 * on.twoSegments && sent[2].ack == 1001 + 4 * on.twoSegments,
          "each on the wire once, none goes back");
}

void testTheOneThatLeftIsNotReplaced() {
    std::printf("the older one has left\n");
    Crowded<> on;
    on.withOneOfOurs(1);
    on.leave();
    on.crowd(3);
    on.data(ours, on.twoSegments, on.twoSegments);
    check(on.ring.size() == 4, "the next one has a frame of its own");
    on.leave();
    check(portsOf(on.wire)
            == std::vector<std::uint16_t>{others, ours, others, others, others, ours},
          "and nobody else's is lost");
}

// The link went or the chip was started again: the driver drops what is staged (TxStagingRing::clear), and the
// connections live on. A frame's number is never given out twice, dropped or sent.
void testOneTheDriverDroppedIsNotReplaced() {
    std::printf("the older one was dropped with the whole ring\n");
    Crowded<> on;
    on.withOneOfOurs(2);
    check(on.ring.clear() == 3 && on.ring.empty(), "precondition: three frames dropped");
    on.crowd(4);
    on.data(ours, on.twoSegments, on.twoSegments);
    check(on.ring.size() == 5, "the next one has a frame of its own");
    on.leave();
    check(portsOf(on.wire) == std::vector<std::uint16_t>{others, others, others, others, ours},
          "and nobody else's is lost");
    auto const sent = on.to(ours);
    check(sent.size() == 1 && sent.front().ack == 1001 + 2 * on.twoSegments,
          "it says what the dropped one said, and more");
}

void testWhatTellsOfALossKeepsItsFrame() {
    std::printf("what tells the peer of a loss, an older acknowledgement in the ring\n");
    Crowded<> on;
    on.withOneOfOurs(1);
    on.data(ours, on.twoSegments + 100, 100);
    check(on.ring.size() == 3, "out of order: the duplicate acknowledgement is a frame more");
    on.data(ours, on.twoSegments, 100);
    check(on.ring.size() == 4, "the hole filled: another");
    on.data(ours, on.twoSegments + 200, on.twoSegments);
    check(on.ring.size() == 5, "a plain one does not take the place of either");
    on.data(ours, 2 * on.twoSegments + 200, on.twoSegments);
    check(on.ring.size() == 5, "but of the plain one");
    on.leave();
    auto const sent = on.to(ours);
    check(sent.size() == 4 && sent[0].ack == 1001 + on.twoSegments
            && sent[1].ack == 1001 + on.twoSegments && sent[2].ack == 1001 + on.twoSegments + 200
            && sent[3].ack == 1001 + 3 * on.twoSegments + 200,
          "in their order, each with its own number");
}

// The peer offered SACK (RFC 2018 section 2) and a hole stands: each acknowledgement says what lies behind it, the
// window updates too.
void testOneWithSackBlocksKeepsItsFrame() {
    std::printf("window updates while a hole stands, the peer speaking SACK\n");
    Crowded<>                      on;
    std::array<std::byte, 2> const sackPermitted{std::byte{4}, std::byte{2}};
    auto syn = segmentWithOptions(late, listening, 1000, 0, tcp_flag::syn, 65535, sackPermitted);
    deliver(on.stack, syn);
    auto const* half = findHalfOpen(on.stack, late, listening);
    check(half != nullptr, "precondition: a third peer");
    if(half == nullptr) { return; }
    auto third = segment(late, listening, 1001, (half->iss + 1U).value(), tcp_flag::ack, 65535);
    deliver(on.stack, third);
    auto* const c = findConn(on.stack, late, listening);
    check(c != nullptr, "precondition: its connection");
    if(c == nullptr) { return; }
    on.leave();
    on.wire.clear();
    on.crowd(1);
    on.data(late, 0, on.twoSegments);
    on.data(late, on.twoSegments, on.twoSegments);
    on.data(late, 2 * on.twoSegments + 100, 100);
    check(on.ring.size() == 3, "precondition: a plain one, and the duplicate for the hole");
    std::vector<std::byte> read(on.twoSegments);
    for(std::size_t update = 1; update <= 2; ++update) {
        (void)c->receive(std::span<std::byte>{read});
        on.pass();
        check(on.ring.size() == 3 + update,
              "window update " + std::to_string(update) + ": a frame of its own ("
                + std::to_string(on.ring.size()) + " frames)");
    }
}

void testNothingAcrossAnotherSegmentOfTheConnection() {
    std::printf("a segment of the connection staged behind the older acknowledgement\n");
    Crowded<> on;
    on.withOneOfOurs(1);
    std::array<std::byte, 100> const reply{};
    check(on.c->send(std::span<std::byte const>{reply}) == reply.size(),
          "precondition: the application answers");
    on.pass();
    check(on.ring.size() == 3, "precondition: its data is staged");
    on.data(ours, on.twoSegments, on.twoSegments);
    check(on.ring.size() == 4, "the next acknowledgement goes behind it, not before");
    on.data(ours, 2 * on.twoSegments, on.twoSegments);
    check(on.ring.size() == 4, "and gives its place to the one after");
}

// However it was opened, a connection that has staged no acknowledgement yet takes nobody's place, whichever of the
// frames in the ring - its own acknowledgement the last of them - has the number its slot starts with.
void testANewConnectionTakesNoPlace() {
    std::printf("a connection's first acknowledgement, as the count of the frames comes round\n");
    enum class Opened { inAFreshSlot, inAUsedSlot, fromHere };

    for(auto const& [opened, name] :
        std::array<std::pair<Opened, std::string>, 3>{
          {{Opened::inAFreshSlot, "opened by the peer"},
           {Opened::inAUsedSlot, "opened by the peer, in a slot used before"},
           {Opened::fromHere, "opened from here"}}
    })
    {
        std::size_t lost   = 0;
        std::size_t unsaid = 0;
        for(std::uint32_t ahead = 0; ahead < Ring::capacity(); ++ahead) {
            Crowded<> on;
            auto      socket = on.stack.openUdp(5000, PortClass::service);
            if(opened == Opened::inAUsedSlot) {
                check(establish(on.stack, listening, late) != nullptr,
                      "precondition: the third slot is used");
                on.data(late, 0, 0, tcp_flag::ack | tcp_flag::rst);
                on.pass();
                on.leave();
            }
            // Its handshake's one frame leaves, then `ahead` more before the one with the number 0.
            framesLeft(on.ring) = 0U - ahead - 2U;
            auto* c             = findConn(on.stack, late, listening);
            check(c == nullptr, "precondition: not open yet");
            if(opened == Opened::fromHere) {
                c = on.stack.tcp.connect(inFamily(peerIp), late, FuzzClock::now());
            } else {
                auto syn = segment(late, listening, 1000, 0, tcp_flag::syn, 65535);
                deliver(on.stack, syn);
            }
            on.leave();
            on.wire.clear();
            on.datagrams = 0;
            for(std::size_t frames = 2; frames <= 4; frames += 2) {
                on.crowd(frames - 1);
                std::array<std::byte, 8> const octets{};
                check(ok(socket.sendTo(UdpEndpoint{inFamily(peerIp), 9},
                                       std::span<std::byte const>{octets})),
                      "precondition: a datagram waits");
            }
            if(opened == Opened::fromHere) {
                if(c == nullptr) { return; }
                auto answer = segment(late,
                                      c->localPort,
                                      1000,
                                      (c->iss + 1U).value(),
                                      tcp_flag::syn | tcp_flag::ack,
                                      65535);
                deliver(on.stack, answer);
            } else {
                auto const* half = findHalfOpen(on.stack, late, listening);
                check(half != nullptr, "precondition: half open");
                if(half == nullptr) { return; }
                auto third
                  = segment(late, listening, 1001, (half->iss + 1U).value(), tcp_flag::ack, 65535);
                deliver(on.stack, third);
                c = findConn(on.stack, late, listening);
            }
            check(c != nullptr && c->state == TcpState::established, "precondition: it is open");
            if(c == nullptr) { return; }
            std::vector<std::byte> const octets(on.twoSegments, std::byte{0x62});
            auto                         arriving
              = segment(late, c->localPort, 1001, c->sndNxt.value(), tcp_flag::ack, 65535, octets);
            deliver(on.stack, arriving);
            on.leave();
            lost += 2 - on.datagrams;
            lost
              += 2
               - static_cast<std::size_t>(std::ranges::count(on.wire, others, &WireSegment::dport));
            auto const own = on.to(late);
            unsaid += !own.empty() && own.back().ack == 1001 + on.twoSegments ? 0U : 1U;
        }
        check(lost == 0,
              name + ": every frame of the others leaves (" + std::to_string(lost) + " lost)");
        check(unsaid == 0, name + ": and its own (" + std::to_string(unsaid) + " lost)");
    }
}

// The ring's newest frame is not always the segment just sent.
void testOneThatWasNotStagedTakesNoPlace() {
    std::printf("an acknowledgement that did not come into the ring\n");
    {
        Crowded<> on;
        on.withOneOfOurs(1);
        on.crowd(3);
        on.losing = true;
        on.data(ours, on.twoSegments, on.twoSegments);
        on.losing = false;
        on.leave();
        check(portsOf(on.wire) == std::vector<std::uint16_t>{others, ours, others},
              "lost on the way: what was there stays, each in its place");
    }
    {
        Crowded<> on;
        on.withOneOfOurs(1);
        on.stack.arp.clear();
        on.stack.ndp.clear();
        on.data(ours, on.twoSegments, on.twoSegments);
        check(on.ring.size() == 3, "parked: the question for the peer's address is staged");
        meet(on.stack);
        on.data(ours, 2 * on.twoSegments, on.twoSegments);
        check(on.ring.size() == 4, "and the next acknowledgement does not take its place");
    }
}

// Numbered behind what was sent, so that the peer refuses it and answers (Tcp::sendKeepaliveProbe): in an
// acknowledgement's place, the peer would have refused the acknowledgement with it.
void testAKeepaliveProbeTakesNoPlace() {
    std::printf("a keepalive probe, an acknowledgement in the ring\n");
    Crowded<> on;
    on.withOneOfOurs(1);
    FuzzClock::advance(Board<2>::Traits::tcpKeepaliveIdle);
    on.pass();
    check(on.stats().tcpKeepaliveProbes == 2 && on.ring.size() == 4,
          "each connection's is a frame more (" + std::to_string(on.ring.size()) + " frames)");
    on.data(ours, on.twoSegments, on.twoSegments);
    check(on.ring.size() == 5, "and it gives its own to nobody");
}

void testAWindowUpdateTakesThePlace() {
    std::printf("a window update, an acknowledgement of its connection in the ring\n");
    Crowded<> on;
    on.withOneOfOurs(1);
    std::vector<std::byte> read(on.twoSegments);
    check(on.c->receive(std::span<std::byte>{read}).size() == on.twoSegments,
          "precondition: the application reads");
    on.pass();
    check(on.ring.size() == 2, "no frame more");
    on.leave();
    auto const sent = on.to(ours);
    check(sent.size() == 1 && sent.front().window == on.c->rx.freeSpace(),
          "the one that leaves carries the open window");
}

// The peer waits at a shut window for the update that opens it. What takes that one's place offers as much: the edge a
// window reaches to never goes back (RFC 9293 section 3.8.6).
void testAWindowThatReopensIsNotLost() {
    std::printf("the update that opens a shut window, more to acknowledge before it leaves\n");
    Crowded<>           on;
    std::uint32_t       at       = 0;
    std::uint32_t const capacity = Board<2>::Traits::tcpRxBytes;
    for(; at + on.twoSegments <= capacity; at += on.twoSegments) {
        on.data(ours, at, on.twoSegments);
        on.leave();
    }
    on.data(ours, at, capacity - at);
    at = capacity;
    FuzzClock::advance(50ms);
    on.pass();
    on.leave();
    auto const shut = on.to(ours);
    check(!shut.empty() && shut.back().window == 0, "precondition: the window is shut");
    on.crowd(1);
    std::vector<std::byte> read(capacity);
    (void)on.c->receive(std::span<std::byte>{read});
    on.pass();
    check(on.ring.size() == 2 && !on.c->ackDueAt.set(), "precondition: the update is staged");
    on.data(ours, at, on.twoSegments);
    check(on.ring.size() == 2, "data arrives, and its acknowledgement takes the update's place");
    on.leave();
    auto const sent = on.to(ours);
    check(sent.size() == 1 && sent.front().ack == 1001 + capacity + on.twoSegments
            && sent.front().window == capacity - on.twoSegments,
          "it offers all the update offered, up to the same edge");
}

void testAFinsAnswerSaysIt() {
    std::printf("a FIN, an acknowledgement in the ring\n");
    Crowded<> on;
    on.withOneOfOurs(1);
    on.data(ours, on.twoSegments, 100, tcp_flag::ack | tcp_flag::fin);
    on.leave();
    auto const sent = on.to(ours);
    check(!sent.empty() && sent.back().ack == 1001 + on.twoSegments + 101,
          "the last one acknowledges it");
}

// Any order of events: two peers' segments - in order, before their turn, again, one that fills the hole -, the
// application reading and answering, SYNs, frames refused, time, and the driver taking a few frames now and then. What
// a connection staged leaves in the order it was sent, all of it but plain acknowledgements a newer plain one took the
// place of, which says as much at least; what answered a segment that tells of a loss is none of either.
void testAnyOrderOfEvents() {
    std::printf("any order of events\n");
    std::size_t staged   = 0;
    std::size_t replaced = 0;
    std::size_t ofALoss  = 0;
    std::size_t wrong    = 0;
    std::size_t unsaid   = 0;
    for(std::uint32_t script = 1; script <= 40; ++script) {
        Crowded<> on;
        Random    random{script * 0x9e3779b9U};

        struct Peer {
            std::uint16_t port;
            std::uint32_t at{0};         // its stream so far
            bool          hole{false};   // 536 octets there missing, the 100 behind them given
        };

        std::array<Peer, 2> peers{
          {{ours}, {others}}
        };
        std::vector<std::byte> octets(2000);
        auto const             give = [&](Peer const& peer, std::uint32_t at, std::size_t size) {
            on.toldOfALoss = peer.hole || at != peer.at;
            on.refusing    = random(16) == 0;
            on.data(peer.port, at, size);
            on.toldOfALoss = on.refusing = false;
        };
        on.staged.clear();
        on.left.clear();
        for(int step = 0; step < 1500; ++step) {
            Peer& peer = peers[random(2)];
            auto* c    = findConn(on.stack, peer.port, listening);
            if(c == nullptr) { break; }
            switch(random(12)) {
            case 0:
            case 1:
            case 2:
            case 3:
                {
                    std::uint32_t const size
                      = peer.hole ? 536U : std::array{100U, 536U, on.twoSegments}[random(3)];
                    if(c->rx.freeSpace() < size + 200U) { break; }
                    give(peer, peer.at, size);
                    peer.at += size + (peer.hole ? 100U : 0U);
                    peer.hole = false;
                    break;
                }
            case 4:
                if(c->rx.freeSpace() < 1000U) { break; }
                give(peer, peer.at + 536U, 100);
                peer.hole = true;
                break;
            case 5: (void)c->receive(std::span{octets}.first(random(2000))); break;
            case 6: (void)c->send(std::span<std::byte const>{octets}.first(random(1024))); break;
            case 7:
            case 8: on.leave(random(4)); break;
            case 9: on.pass(); break;
            case 10:
                FuzzClock::advance(std::chrono::milliseconds{random(60)});
                on.pass();
                break;
            default:
                {
                    auto syn = segment(static_cast<std::uint16_t>(late + random(4)),
                                       listening,
                                       1000,
                                       0,
                                       tcp_flag::syn,
                                       65535);
                    deliver(on.stack, syn);
                    break;
                }
            }
        }
        for(int i = 0; i < 10; ++i) {
            on.leave();
            FuzzClock::advance(50ms);
            on.pass();
        }
        on.leave();
        auto const plain = [](auto const& one) {
            return one.segment.flags == tcp_flag::ack && one.segment.payloadSize == 0
                && !one.tellsOfALoss;
        };
        for(auto const& one : on.staged) { ofALoss += one.tellsOfALoss ? 1U : 0U; }
        staged += on.staged.size();
        for(std::uint16_t const port : {ours, others}) {
            std::size_t next = 0;   // the first staged one of this port not accounted for
            for(std::size_t const index : on.left) {
                auto const& gone = on.staged[index];
                if(gone.segment.dport != port) { continue; }
                if(index < next) { ++wrong; }
                for(; next < index; ++next) {
                    auto const& before = on.staged[next];
                    if(before.segment.dport != port) { continue; }
                    ++replaced;
                    bool const asMuch = seqGeq(Seq{gone.segment.ack}, Seq{before.segment.ack})
                                     && seqGeq(Seq{gone.segment.ack} + gone.segment.window,
                                               Seq{before.segment.ack} + before.segment.window);
                    if(!plain(before) || !plain(gone) || !asMuch) { ++wrong; }
                }
                next = index + 1;
            }
            for(; next < on.staged.size(); ++next) {
                wrong += on.staged[next].segment.dport == port ? 1U : 0U;
            }
            auto const* c = findConn(on.stack, port, listening);
            auto const  last
              = std::ranges::find(on.wire.rbegin(), on.wire.rend(), port, &WireSegment::dport);
            if(c == nullptr || last == on.wire.rend() || Seq{last->ack + peerShift} != c->rcvNxt) {
                ++unsaid;
            }
        }
    }
    check(wrong == 0,
          "each leaves in its turn, or a newer plain one in its place (" + std::to_string(staged)
            + " staged, " + std::to_string(replaced) + " replaced, " + std::to_string(wrong)
            + " wrong)");
    check(unsaid == 0, "the last frame of each connection acknowledges all it was given");
    check(replaced > 200 && ofALoss > 200,
          "precondition: enough of both (" + std::to_string(ofALoss) + " told of a loss)");
}

// A ring that drains as fast as the acknowledgements come: every second segment's goes, as RFC 5681 section 4.2 asks.
void testWithoutAReserveTheyQueue() {
    std::printf("no reserve: an acknowledgement, an older one of its connection in the ring\n");
    Crowded<0> on;
    on.withOneOfOurs(1);
    on.data(ours, on.twoSegments, on.twoSegments);
    check(on.ring.size() == 3, "a frame more");
}

template<std::size_t Reserve>
void testNothingIsBuiltForAFullRing() {
    std::printf("a full ring, %zu frames kept\n", Reserve);
    Crowded<Reserve> on;
    on.crowd(on.ring.capacity());
    on.data(ours, 0, on.twoSegments);
    for(int i = 0; i < 5; ++i) { on.pass(); }
    check(on.refused == 0 && on.c->ackDueAt.set(),
          "five passes: the acknowledgement is owed, and the driver is offered nothing ("
            + std::to_string(on.refused) + " refused)");
    on.leave(1);
    on.pass();
    check(on.ring.full() && !on.c->ackDueAt.set(), "one frame leaves: it takes the place");
    std::uint32_t const    updates = on.stats().tcpWindowUpdatesSent;
    std::vector<std::byte> read(on.twoSegments);
    (void)on.c->receive(std::span<std::byte>{read});
    for(int i = 0; i < 5; ++i) { on.pass(); }
    check(on.refused == 0 && on.stats().tcpWindowUpdatesSent == updates,
          "a window update: neither built nor counted");
    on.leave(1);
    on.pass();
    check(on.stats().tcpWindowUpdatesSent == updates + 1, "one frame leaves: it goes");
}

// The peer's FIN while the ring is full, in the three states nothing is received in any more: it ends the peer's stream
// (FIN-WAIT-2 to TIME-WAIT, FIN-WAIT-1 to CLOSING), or comes again (LAST-ACK). Its acknowledgement goes as a frame
// leaves: left to the peer's timer, the peer sent the FIN again a second later (RFC 9293 section 3.10.7.4, eighth
// step; RFC 6298 section 2).
template<std::size_t Reserve>
void testAClosingPeerIsAnsweredWhenThereIsRoom() {
    std::printf("a FIN while the ring is full, %zu frames kept\n", Reserve);
    for(TcpState const state : closingStates) {
        std::string const name{nameOf(state)};
        Crowded<Reserve>  on;
        if(on.c == nullptr) { return; }
        on.owesTheFinsAnswer(state);
        for(int i = 0; i < 5; ++i) { on.pass(); }
        check(on.c->state == state && on.refused == 0,
              name + ": nothing is offered to the full ring (" + std::to_string(on.refused)
                + " refused)");
        on.leave(1);
        on.pass();
        on.leave();
        auto const sent = on.to(ours);
        check(sent.size() == 1 && sent.front().flags == tcp_flag::ack && sent.front().ack == 1002,
              name + ": one frame leaves, and the acknowledgement goes in that pass ("
                + std::to_string(sent.size()) + " sent)");
        for(int i = 0; i < 5; ++i) { on.pass(); }
        on.leave();
        check(on.to(ours).empty(), name + ": once");
    }
}

// TIME-WAIT while that acknowledgement waits: a FIN that comes again starts the linger anew (RFC 9293 section
// 3.10.7.4, eighth step) and is answered with the first, by one; the linger ends when it ends, sent or not.
template<std::size_t Reserve>
void testTheLingerRunsWhileTheAnswerIsOwed() {
    std::printf("TIME-WAIT, its acknowledgement owed, %zu frames kept\n", Reserve);
    constexpr std::chrono::milliseconds linger = Board<Reserve>::Traits::tcpTimeWait;
    {
        Crowded<Reserve> on;
        if(on.c == nullptr) { return; }
        on.owesTheFinsAnswer(TcpState::timeWait);
        FuzzClock::advance(linger / 2);
        on.pass();
        on.finAgain();
        FuzzClock::advance(linger / 2 + 1ms);
        on.pass();
        check(on.c->state == TcpState::timeWait, "the FIN again starts the linger anew");
        check(plainAckOnly(on.settled()), "one acknowledgement for the two, once there is room");
        FuzzClock::advance(linger / 2);
        check(on.settled().empty() && on.c->state == TcpState::closed,
              "the linger ends, and nothing more is sent");
    }
    Crowded<Reserve> on;
    if(on.c == nullptr) { return; }
    on.accepted();
    on.owesTheFinsAnswer(TcpState::timeWait);
    FuzzClock::advance(linger + 1ms);
    on.pass();
    check(on.c->state == TcpState::closed, "the ring full all the time: the linger ends as well");
    check(on.settled().empty(), "nothing is sent for the one that has closed");
    on.stack.tcp.release(on.c);
    auto const* const next = establish(on.stack, listening, ours);
    check(next == on.c, "precondition: the next connection of that port, in the same slot");
    auto const sent = on.settled();
    check(sent.size() == 1 && sent.front().flags == (tcp_flag::syn | tcp_flag::ack),
          "it is sent its SYN-ACK, and no acknowledgement it does not owe");
}

// What can end the connection while that acknowledgement waits: it goes if the connection lives, and only then.
template<std::size_t Reserve>
void testWhatEndsAConnectionThatOwesAnAnswer() {
    std::printf("the end of a connection that owes an acknowledgement, %zu frames kept\n", Reserve);
    auto const ends = [](TcpState state, bool held) {
        std::string const name    = std::string{nameOf(state)} + (held ? ", held" : "");
        bool const        lingers = state == TcpState::timeWait;
        // RFC 1337 section 3, fix (F1): a reset does not end TIME-WAIT.
        {
            Crowded<Reserve> on;
            if(on.c == nullptr) { return; }
            if(held) { on.accepted(); }
            on.owesTheFinsAnswer(state);
            on.fromPeer(1002, on.c->sndUna, tcp_flag::rst | tcp_flag::ack);
            check(on.c->state == (lingers ? state : TcpState::closed),
                  name + ", a reset: " + (lingers ? "not taken" : "closed"));
            auto const sent = on.settled();
            check(lingers ? plainAckOnly(sent) : sent.empty(),
                  name + ", a reset: " + std::to_string(sent.size()) + " sent");
        }
        // No reset for the peer either: it has closed (RFC 9293 section 3.10.5).
        {
            Crowded<Reserve> on;
            if(on.c == nullptr) { return; }
            if(held) { on.accepted(); }
            on.owesTheFinsAnswer(state);
            on.c->abort();
            auto const sent = on.settled();
            check(lingers ? plainAckOnly(sent) : sent.empty(),
                  name + ", aborted: " + std::to_string(sent.size()) + " sent");
        }
        if(lingers) { return; }
        Crowded<Reserve> on;
        if(on.c == nullptr) { return; }
        if(held) { on.accepted(); }
        on.owesTheFinsAnswer(state);
        on.fromPeer(1002, on.c->sndNxt, tcp_flag::ack);
        bool const last = state == TcpState::lastAck;
        check(on.c->state == (last ? TcpState::closed : TcpState::timeWait),
              name + ", our FIN is acknowledged: " + (last ? "closed" : "TIME-WAIT"));
        auto const sent = on.settled();
        check(last ? sent.empty() : plainAckOnly(sent),
              name + ", our FIN is acknowledged: " + std::to_string(sent.size()) + " sent");
    };
    for(TcpState const state : closingStates) {
        ends(state, false);
        ends(state, true);
    }
    // A new connection of that port ends the linger (RFC 9293 section 3.10.7.4, RFC 6191).
    {
        Crowded<Reserve> on;
        if(on.c == nullptr) { return; }
        on.owesTheFinsAnswer(TcpState::timeWait);
        auto syn = segment(ours, listening, 5'000'000, 0, tcp_flag::syn, 65535);
        deliver(on.stack, syn);
        check(findHalfOpen(on.stack, ours, listening) != nullptr,
              "precondition: TIME-WAIT, a newer SYN of that port opens it anew");
        auto const sent = on.settled();
        check(sent.size() == 1 && sent.front().flags == (tcp_flag::syn | tcp_flag::ack),
              "the SYN is answered, and nothing goes for the connection it took the place of");
    }
    // Every slot taken, and let go by the application: another client is given that of the one that lingers.
    {
        Crowded<Reserve> on;
        if(on.c == nullptr) { return; }
        bool const full = establish(on.stack, listening, late) != nullptr;
        auto       syn  = segment(late + 1, listening, 1000, 0, tcp_flag::syn, 65535);
        deliver(on.stack, syn);
        (void)on.settled();
        auto const answered = NetFuzz::halfOpenAck(on.stack, late + 1);
        on.owesTheFinsAnswer(TcpState::timeWait);
        on.stack.tcp.release(on.c);
        auto third = segment(late + 1, listening, 1001, answered.value_or(0), tcp_flag::ack, 65535);
        deliver(on.stack, third);
        auto const* const next = findConn(on.stack, late + 1, listening);
        check(full && next == on.c && on.stats().tcpTimeWaitRecycled == 1,
              "precondition: every slot taken, another client is given the one that lingers");
        check(on.settled().empty(), "nothing is sent for the one that had it");
    }
    // The application closes while the acknowledgement of the peer's FIN waits: the FIN says it.
    Crowded<Reserve> on;
    if(on.c == nullptr) { return; }
    on.crowd(on.ring.capacity());
    on.data(ours, 0, 0, tcp_flag::ack | tcp_flag::fin);
    on.c->close();
    for(int i = 0; i < 3; ++i) { on.pass(); }
    auto const sent = on.settled();
    check(sent.size() == 1 && sent.front().flags == (tcp_flag::ack | tcp_flag::fin)
            && sent.front().ack == 1002,
          "CLOSE-WAIT, closed by the application: our FIN alone goes, and acknowledges the peer's");
}

// Any order of events in those states: the FIN again, an old octet again, our FIN acknowledged, the other
// connection's duplicates, frames that leave, frames refused, time. The peer's last segment is answered, none twice,
// nothing goes without one, and nothing for a connection that has closed.
template<std::size_t Reserve>
void testAnyOrderWhileAnAnswerIsOwed() {
    std::printf("any order of events, an acknowledgement owed at the end, %zu frames kept\n",
                Reserve);
    constexpr std::chrono::milliseconds linger = Board<Reserve>::Traits::tcpTimeWait;
    unsigned                            closed = 0;
    unsigned                            lives  = 0;
    unsigned                            silent = 0;
    unsigned                            many   = 0;
    unsigned                            idle   = 0;
    unsigned                            after  = 0;
    for(std::uint32_t script = 1; script <= 60; ++script) {
        Random           random{script * 0x9e3779b9U};
        Crowded<Reserve> on;
        if(on.c == nullptr) { return; }
        on.owesTheFinsAnswer(closingStates[script % closingStates.size()]);
        // Those staged for ours since `from`: plain acknowledgements, or all that acknowledge.
        auto const staged = [&](std::size_t from, bool plain) {
            return std::ranges::count_if(on.staged.begin() + static_cast<std::ptrdiff_t>(from),
                                         on.staged.end(),
                                         [&](auto const& one) {
                                             return one.segment.dport == ours
                                                 && (!plain || one.segment.flags == tcp_flag::ack);
                                         });
        };
        std::size_t const began    = on.staged.size();
        std::size_t       last     = began;   // staged as the peer's last segment came
        std::size_t       ended    = 0;       // staged as the connection closed
        std::ptrdiff_t    arrivals = 1;
        auto const        came     = [&] {
            last = on.staged.size();
            ++arrivals;
        };
        for(int step = 0; step < 60 && on.c->state != TcpState::closed; ++step) {
            switch(random(12)) {
            case 0:
                came();
                on.finAgain();
                break;
            case 1:
                {
                    came();
                    std::array const octet{std::byte{0x61}};
                    auto             again = segment(ours,
                                                     listening,
                                                     1000,
                                                     on.c->sndUna.value(),
                                                     tcp_flag::ack,
                                                     65535,
                                                     octet);
                    deliver(on.stack, again);
                    break;
                }
            case 2: on.leave(1); break;
            case 3: on.leave(); break;
            case 4:
            case 5: on.data(others, 2000, 10); break;
            case 6: on.refusing = random(3) == 0; break;
            case 7:
                if(random(8) == 0) { on.fromPeer(1002, on.c->sndNxt, tcp_flag::ack); }
                break;
            case 8:
                FuzzClock::advance(linger / 8);
                on.pass();
                break;
            default:
                FuzzClock::advance(1ms);
                on.pass();
                break;
            }
            ended = on.staged.size();
        }
        bool const alive = on.c->state != TcpState::closed;
        on.refusing      = false;
        (void)on.settled();
        ++(alive ? lives : closed);
        silent += alive && staged(last, false) == 0 ? 1U : 0U;
        after += !alive && staged(ended, false) != 0 ? 1U : 0U;
        many += staged(began, true) > arrivals ? 1U : 0U;
        std::size_t const quiet = on.staged.size();
        for(int i = 0; i < 20; ++i) {
            FuzzClock::advance(1ms);
            on.pass();
            on.leave();
        }
        idle += staged(quiet, true) != 0 ? 1U : 0U;
    }
    check(closed >= 5 && lives >= 5,
          "precondition: enough of both (" + std::to_string(closed) + " closed on the way, "
            + std::to_string(lives) + " did not)");
    check(silent == 0, "the peer's last segment is answered (" + std::to_string(silent) + " not)");
    check(many == 0, "no more acknowledgements than segments (" + std::to_string(many) + ")");
    check(idle == 0, "none without a segment (" + std::to_string(idle) + ")");
    check(after == 0, "none for a connection that has closed (" + std::to_string(after) + ")");
}

template<std::size_t Reserve>
void testASynIsAnsweredWhenThereIsRoom() {
    std::printf("a SYN while the ring is full, %zu frames kept\n", Reserve);
    Crowded<Reserve> on;
    on.crowd(on.ring.capacity());
    auto syn = segment(late, listening, 1000, 0, tcp_flag::syn, 65535);
    deliver(on.stack, syn);
    for(int i = 0; i < 5; ++i) { on.pass(); }
    check(on.stats().tcpSynAckDropped == 0 && on.refused == 0,
          "its answer is owed, not dropped, and not offered to the full ring ("
            + std::to_string(on.refused) + " refused)");
    on.leave(1);
    on.pass();
    on.pass();
    on.leave();
    auto const sent = on.to(late);
    check(sent.size() == 1 && sent.front().flags == (tcp_flag::syn | tcp_flag::ack),
          "one frame leaves: the SYN-ACK goes in that pass, once");
    auto const* half = findHalfOpen(on.stack, late, listening);
    check(half != nullptr && half->retries == 0, "and it is no retransmission");
}

// Several at once: as frames leave, in the order the SYNs came. The first one's place in the backlog is free again when
// the third comes, so that the places say another order; and the fourth is read when a frame has just left, for which
// two wait.
template<std::size_t Reserve>
void testOwedAnswersGoInTheOrderOfTheSyns() {
    std::printf("SYNs while the ring is full, %zu frames kept\n", Reserve);
    Crowded<Reserve> on;
    on.crowd(on.ring.capacity());
    auto const open = [&](std::uint16_t from) {
        FuzzClock::advance(20ms);
        auto syn = segment(from, listening, 1000, 0, tcp_flag::syn, 65535);
        deliver(on.stack, syn);
    };
    constexpr std::uint16_t second = late + 1;
    open(late);
    open(second);
    auto reset = segment(late, listening, 1001, 0, tcp_flag::rst, 0);
    deliver(on.stack, reset);
    check(findHalfOpen(on.stack, late, listening) == nullptr,
          "precondition: the first place of the backlog is free");
    open(second + 1);
    on.pass();
    on.leave(1);
    open(second + 2);
    on.pass();
    check(on.ring.full(), "one frame left: one of them goes");
    on.leave(2);
    on.pass();
    on.leave();
    std::vector<std::uint16_t> answered;
    for(auto const& one : on.wire) {
        if((one.flags & tcp_flag::syn) != 0) { answered.push_back(one.dport); }
    }
    check(answered == std::vector<std::uint16_t>{second, second + 1, second + 2},
          "two more: the other two; in the order they came, each once");
    check(on.refused == 0 && on.stats().tcpSynAckDropped == 0, "none was refused");
}

// A ring that stays full past the handshake's first second: the timer counts no try for what could not leave - its
// time starts as the SYN-ACK goes, and so does the round trip.
template<std::size_t Reserve>
void testTheHandshakesTimeStartsAsItsAnswerLeaves() {
    std::printf("a ring full for 1.5 s, %zu frames kept\n", Reserve);
    Crowded<Reserve> on;
    on.crowd(on.ring.capacity());
    auto const wait = [&](int tenths) {
        for(int i = 0; i < tenths; ++i) {
            FuzzClock::advance(100ms);
            on.pass();
        }
    };
    auto syn = segment(late, listening, 1000, 0, tcp_flag::syn, 65535);
    deliver(on.stack, syn);
    wait(15);
    auto const* half = findHalfOpen(on.stack, late, listening);
    check(half != nullptr && half->retries == 0
            && half->rto == Millis32{Board<Reserve>::Traits::tcpRtoStart},
          "a SYN's answer: no try counted, the time not doubled");
    on.leave();
    on.pass();
    on.leave();
    check(on.to(late).size() == 1, "  it goes with the first room");
    wait(9);
    on.leave();
    check(on.to(late).empty(), "  and not again within its second");
    on.crowd(on.ring.capacity());
    wait(20);
    check(half != nullptr && half->retries == 0,
          "due again while the ring is full: no try counted either");
    on.leave();
    on.pass();
    on.leave();
    check(half != nullptr && half->retries == 1 && on.to(late).size() == 1,
          "  one goes with the first room");
}

void testTheRoundTripIsTimedFromWhatLeft() {
    std::printf("the handshake's round trip\n");
    for(bool const repeated : {false, true}) {
        Crowded<> on;
        auto      syn = segment(late, listening, 1000, 0, tcp_flag::syn, 65535);
        if(repeated) {
            auto first = segment(late, listening, 1000, 0, tcp_flag::syn, 65535);
            deliver(on.stack, first);
        }
        on.crowd(on.ring.capacity());
        deliver(on.stack, syn);
        FuzzClock::advance(300ms);
        on.leave();
        on.pass();
        on.leave();
        auto const* half = findHalfOpen(on.stack, late, listening);
        check(half != nullptr && on.to(late).size() == (repeated ? 2U : 1U),
              "precondition: every answer has left");
        if(half == nullptr) { continue; }
        FuzzClock::advance(20ms);
        auto ack = segment(late, listening, 1001, (half->iss + 1U).value(), tcp_flag::ack, 65535);
        deliver(on.stack, ack);
        auto const* c = findConn(on.stack, late, listening);
        check(c != nullptr && c->rtt.valid() == !repeated
                && (repeated || c->rtt.smoothed() == 20ms),
              repeated ? "a second answer, owed at first: no sample, the ACK may be to either"
                       : "the wait in front of the full ring is not in it");
    }
}

// The ring has room and the driver takes nothing all the same: no frame that leaves will change that, so the SYN-ACK is
// the timer's, as before, and not tried on every pass.
void testAnswersRefusedForAnotherReasonWaitForTheTimer() {
    std::printf("a SYN whose answer is refused though the ring has room\n");
    Crowded<> on;
    on.refusing = true;
    auto syn    = segment(late, listening, 1000, 0, tcp_flag::syn, 65535);
    deliver(on.stack, syn);
    for(int i = 0; i < 5; ++i) { on.pass(); }
    check(on.stats().tcpSynAckDropped == 1
            && UcLogShim::taken("tcp: SYN-ACK could not be sent") == 1,
          "refused, counted and said once in five passes");
    on.refusing = false;
    FuzzClock::advance(Board<2>::Traits::tcpRtoStart);
    on.pass();
    on.leave();
    check(on.to(late).size() == 1, "the timer sends it");
}

void testOnlyTheOneSentIsCounted() {
    std::printf("tcp_delayed_acks_sent\n");
    Crowded<> on;
    on.data(ours, 0, 100);
    FuzzClock::advance(50ms);
    on.refusing = true;
    for(int i = 0; i < 3; ++i) { on.pass(); }
    check(on.refused == 3 && on.stats().tcpDelayedAcksSent == 0,
          "come due and refused three times: none was sent ("
            + std::to_string(on.stats().tcpDelayedAcksSent) + " counted)");
    on.refusing = false;
    on.pass();
    check(on.ring.size() == 1 && on.stats().tcpDelayedAcksSent == 1, "taken: one");
}

// Ours behind a window the peer shut: what it sent is acknowledged, and `waiting` octets are queued behind it.
template<std::size_t Reserve>
struct Shut : Crowded<Reserve> {
    using Traits = typename Board<Reserve>::Traits;
    using Crowded<Reserve>::c;
    using Crowded<Reserve>::ring;
    using Crowded<Reserve>::stack;

    static constexpr std::size_t waiting = 500;   // one segment

    Shut() {
        this->accepted();
        std::vector<std::byte> const octets(100 + waiting, std::byte{0x75});
        check(c->send(std::span{octets}.first(100)) == 100, "precondition: some are sent");
        this->pass();
        this->leave();
        says(c->sndNxt, 0);
        check(c->send(std::span{octets}.first(waiting)) == waiting, "precondition: more wait");
        this->pass();
        check(ring.empty() && c->sndWnd == 0 && c->sndNxt == c->sndUna && c->rtoRunning,
              "precondition: nothing is in flight, and the timer is the window probes'");
        this->wire.clear();
    }

    // The peer acknowledges up to `ack` and offers `window`.
    void says(Seq           ack,
              std::uint16_t window) {
        auto arriving = segment(ours, listening, 1001, ack.value(), tcp_flag::ack, window);
        deliver(stack, arriving);
    }

    // The window opens; the ring has no room for new data (all of it taken, but for the reserve).
    void opensWithoutRoom() {
        this->crowd(ring.capacity() - Reserve);
        says(c->sndUna, 65535);
        this->pass();
        check(ring.size() == ring.capacity() - Reserve, "precondition: the data found no room");
    }

    void passFor(std::chrono::milliseconds time) {
        for(auto const end = FuzzClock::now() + time; FuzzClock::now() < end;) {
            FuzzClock::advance(10ms);
            this->pass();
        }
    }

    // No timeout is counted, and none has cut the window to a segment.
    [[nodiscard]] bool nothingLost() const {
        return stack.host.stats.tcpRetransmitTimeouts == 0 && c->retries == 0 && !c->rtoRecovery
            && c->cwnd > 2U * c->mss;
    }

    // The timer has all its time from now on.
    void isTimedFromNow() const {
        check(c->rtoRunning && c->rtoDeadline == FuzzClock::now() + c->rto,
              "the retransmission timer starts as it leaves");
    }

    // The ring empties: all that waits goes, once and in order.
    void goesWhenThereIsRoom() {
        this->leave();
        this->wire.clear();
        Seq const first = c->sndUna;
        this->pass();
        this->leave();
        auto const  sent   = this->to(ours);
        std::size_t octets = 0;
        bool        next   = !sent.empty();
        for(auto const& one : sent) {
            next = next && one.seq == (first + static_cast<std::uint32_t>(octets)).value();
            octets += one.payloadSize;
        }
        check(next && octets == waiting && c->rtoRunning, "with room again all of it goes, once");
        says(c->sndNxt, 65535);
        check(c->tx.size() == 0 && !c->rtoRunning, "acknowledged: the timer is off");
    }
};

// RFC 6298 section 5: the retransmission timer runs for what is in flight. Behind a shut window it is the persist timer
// (RFC 9293 section 3.8.6.1); once the window is open nothing is in flight until the data has left, and a ring that has
// no room for it is no loss.
template<std::size_t Reserve>
void testAWindowOpensAndTheRingHasNoRoom() {
    std::printf("a shut window opens, the ring has no room for the data (%zu kept)\n", Reserve);
    Shut<Reserve> on;
    on.opensWithoutRoom();
    on.passFor(4 * Shut<Reserve>::Traits::tcpRtoMin);
    check(on.ring.size() == on.ring.capacity() - Reserve,
          "the data keeps out of the frames kept from it");
    check(on.nothingLost(), "no timeout is counted: nothing was in flight");
    on.goesWhenThereIsRoom();
}

// Room comes late, but before a timeout is over: the data still has all of one.
void testDataThatLeavesLateHasAWholeTimeout() {
    std::printf("a shut window opens, the data leaves after three quarters of a timeout\n");
    Shut<2>        on;
    constexpr auto timeout = Shut<2>::Traits::tcpRtoMin;
    on.opensWithoutRoom();
    on.passFor(timeout * 3 / 4);
    on.leave();
    on.pass();
    on.isTimedFromNow();
    on.leave();
    on.wire.clear();
    on.passFor(timeout / 2);
    on.leave();
    check(on.to(ours).empty() && on.nothingLost(),
          "nothing is sent twice, and no timeout is counted");
}

// The octet of a window probe that the peer had no room for is not in flight either: it goes with the data.
void testAProbesOctetIsNoLoss() {
    std::printf("a shut window opens after probes, the ring has no room for the data\n");
    Shut<2> on;
    on.passFor(1s);
    on.leave();
    check(on.stats().tcpZeroWindowProbes != 0 && on.c->sndMax == on.c->sndUna + 1U,
          "precondition: an octet went as a probe");
    on.says(on.c->sndUna, 0);
    on.opensWithoutRoom();
    on.passFor(4 * Shut<2>::Traits::tcpRtoMin);
    check(on.ring.size() == on.ring.capacity() - 2 && on.nothingLost(),
          "no timeout is counted for it");
    on.goesWhenThereIsRoom();
}

// Every other thing that waits behind the window goes as well, without that timer.
void testWhatElseWaitsBehindTheWindowGoes() {
    std::printf(
      "a shut window opens without room: the FIN behind the data, and what a path-MTU report took "
      "back\n");
    {
        Shut<2> on;
        on.c->close();
        on.opensWithoutRoom();
        on.passFor(4 * Shut<2>::Traits::tcpRtoMin);
        on.leave();
        on.wire.clear();
        on.pass();
        on.leave();
        auto const sent = on.to(ours);
        check(!sent.empty() && (sent.back().flags & tcp_flag::fin) != 0,
              "the FIN goes behind the data");
        on.says(on.c->sndNxt, 65535);
        check(on.c->state == TcpState::finWait2, "and both are acknowledged");
    }
    {
        // As Tcp::onPathMtu leaves it: SND.NXT back at SND.UNA, SND.MAX where it was.
        Shut<2> on;
        on.says(on.c->sndUna, 65535);
        on.pass();
        on.leave();
        check(on.c->sndNxt - on.c->sndUna == Shut<2>::waiting,
              "precondition: all of it is in flight");
        on.says(on.c->sndUna, 0);
        on.says(on.c->sndUna, 65535);
        check(on.c->rtoRunning, "shut and opened again with octets in flight: the timer stays on");
        on.c->sndMax = on.c->sndNxt;
        on.c->sndNxt = on.c->sndUna;
        on.says(on.c->sndUna, 0);
        on.opensWithoutRoom();
        check(on.c->rtoRunning, "and for octets a path-MTU report took back");
        on.passFor(100ms);
        on.goesWhenThereIsRoom();
    }
    {
        Shut<2> on;
        on.stack.arp.clear();
        on.stack.ndp.clear();
        on.says(on.c->sndUna, 65535);
        on.pass();
        on.leave();
        check(on.to(ours).empty() && on.c->waitsForNeighbour && on.c->rtoRunning,
              "data that waits for the peer's address has left: the timer runs");
        meet(on.stack);
        on.stack.serviceSlow(FuzzClock::now());
        on.leave();
        std::size_t octets = 0;
        for(auto const& one : on.to(ours)) { octets += one.payloadSize; }
        check(octets == Shut<2>::waiting,
              "and goes with the address, once (" + std::to_string(octets) + " octets)");
    }
}

// A timeout finds data and the FIN behind it in flight. The data goes again and is acknowledged; for the FIN the ring
// had no room, and it stays full until the timer runs out for the FIN alone.
template<std::size_t Reserve>
struct FinOfARepair : Crowded<Reserve> {
    using Traits = typename Board<Reserve>::Traits;
    using Crowded<Reserve>::c;

    FinOfARepair() {
        this->accepted();
        std::vector<std::byte> const octets(100, std::byte{0x75});
        check(c->send(std::span{octets}) == octets.size(), "precondition: some are sent");
        c->close();
        this->pass();
        this->leave();
        check(c->finSent && c->sndNxt == c->finSeq + 1U,
              "precondition: the FIN is out behind them");
        this->crowd(this->ring.capacity() - 1);
        FuzzClock::advance(c->rto);
        this->pass();
        check(this->ring.full() && c->rtoRecovery,
              "precondition: the data goes again, the FIN finds no room");
        this->fromPeer(1001, c->finSeq, tcp_flag::ack);
        check(c->tx.size() == 0 && c->sndUna == c->finSeq,
              "precondition: the data is acknowledged");
        FuzzClock::advance(c->rto);
    }

    // How many FINs of ours leave with this pass.
    [[nodiscard]] std::ptrdiff_t finsOfAPass() {
        this->wire.clear();
        this->pass();
        this->leave();
        return std::ranges::count_if(this->to(ours), [](auto const& one) {
            return (one.flags & tcp_flag::fin) != 0;
        });
    }
};

// The timer sends it, and the repair does not send it once more behind that; if the driver has no room for the timer's
// either, it goes with the first pass that has.
template<std::size_t Reserve>
void testTheFinOfARepairGoesOnce() {
    std::printf(
      "the ring has no room for the FIN of a repair until its timer runs out (%zu kept)\n",
      Reserve);
    for(bool const roomForTheTimers : {true, false}) {
        FinOfARepair<Reserve> on;
        if(!roomForTheTimers) {
            on.pass();
            check(on.ring.full() && on.c->retries == 1,
                  "precondition: nor for the one the timer sends");
        }
        on.leave();
        std::ptrdiff_t const first  = on.finsOfAPass();
        std::ptrdiff_t       behind = 0;
        for(int passes = 0; passes < 5; ++passes) { behind += on.finsOfAPass(); }
        check(first == 1 && behind == 0,
              std::string{roomForTheTimers ? "sent by the timer" : "sent as soon as there is room"}
                + ", the FIN goes once");
        on.fromPeer(1001, on.c->finSeq + 1U, tcp_flag::ack);
        check(on.c->state == TcpState::finWait2, "and is acknowledged");
    }
}

// Lost on the way, it goes again as each timeout runs out, and the connection is given up at the timeout behind the
// last retransmission: noted as sent it is, not as arrived.
template<std::size_t Reserve>
void testTheFinOfARepairIsLostOnTheWay() {
    std::printf("the FIN of a repair the timer sent is lost, and every one behind it (%zu kept)\n",
                Reserve);
    using Traits = typename FinOfARepair<Reserve>::Traits;
    FinOfARepair<Reserve> on;
    on.leave();
    check(on.finsOfAPass() == 1 && on.c->retries == 1, "precondition: the timer sent it");
    constexpr auto step   = 1ms;
    auto           due    = FuzzClock::now() + on.c->rto;
    auto           next   = on.c->rto;
    bool           inTime = true;
    for(unsigned timeouts = 1; timeouts < Traits::tcpMaxRetries; ++timeouts) {
        while(FuzzClock::now() + step < due) {
            FuzzClock::advance(step);
            (void)on.finsOfAPass();
        }
        FuzzClock::advance(step);
        inTime = inTime && on.finsOfAPass() == 1;
        next   = std::min<decltype(next)>(next * 2U, Traits::tcpRtoMax);
        due += next;
    }
    check(inTime && on.c->retries == Traits::tcpMaxRetries,
          "it goes again with every timeout, not later");
    while(FuzzClock::now() + step < due) {
        FuzzClock::advance(step);
        on.pass();
        on.leave();
    }
    check(on.c->state == TcpState::finWait1, "the last of them has all its time");
    FuzzClock::advance(step);
    on.pass();
    check(on.c->state == TcpState::closed && on.c->closeReason == TcpCloseReason::retransmitLimit,
          "then the connection is given up");
}

// The timer sent the FIN and it was lost; the ring is full as the timer runs out again. The one it refuses goes with
// the first room and does not wait for the timeout after that, which has doubled.
template<std::size_t Reserve>
void testTheFinOfARepairRefusedLaterGoesWithTheFirstRoom() {
    std::printf("the FIN of a repair is lost, the next finds the ring full (%zu kept)\n", Reserve);
    FinOfARepair<Reserve> on;
    on.leave();
    check(on.finsOfAPass() == 1, "precondition: the timer sent it");
    on.crowd(on.ring.capacity());
    FuzzClock::advance(on.c->rto);
    on.pass();
    check(on.ring.full() && on.c->retries == 2, "precondition: the next one finds no room");
    on.leave();
    std::ptrdiff_t const first  = on.finsOfAPass();
    std::ptrdiff_t       behind = 0;
    for(int passes = 0; passes < 5; ++passes) { behind += on.finsOfAPass(); }
    check(first == 1 && behind == 0, "it goes with the first room, once");
}

// The ring has room for the FIN as its timer runs out, and it is refused all the same: the pool has no packet, or the
// driver takes none. It is not owed as one a full ring refused is (stillOwed), nor noted as sent: the repair stands in
// front of it and sends it with the next pass that can, not a timeout later, which has doubled.
template<std::size_t Reserve>
void testTheFinOfARepairRefusedWithRoomGoesWithTheNextPass() {
    std::printf("the FIN of a repair is refused though the ring has room (%zu kept)\n", Reserve);
    for(bool const noPacket : {true, false}) {
        FinOfARepair<Reserve> on;
        on.leave();
        std::vector<Packet<typename FinOfARepair<Reserve>::Traits>> held;
        if(noPacket) {
            while(auto packet = on.stack.pool.allocate(64)) { held.push_back(std::move(packet)); }
        }
        on.refusing                   = !noPacket;
        std::uint32_t const exhausted = on.stats().packetPoolExhausted;
        std::size_t const   refused   = on.refused;
        check(on.finsOfAPass() == 0 && on.c->retries == 1 && !on.c->controlOwed
                && (noPacket ? on.stats().packetPoolExhausted != exhausted : on.refused != refused),
              std::string{"precondition: "}
                + (noPacket ? "no packet for the one the timer sends"
                            : "the driver does not take the one the timer sends"));
        held.clear();
        on.refusing                 = false;
        std::ptrdiff_t const first  = on.finsOfAPass();
        std::ptrdiff_t       behind = 0;
        for(int passes = 0; passes < 5; ++passes) { behind += on.finsOfAPass(); }
        check(first == 1 && behind == 0 && on.c->retries == 1, "it goes with the next pass, once");
        on.fromPeer(1001, on.c->finSeq + 1U, tcp_flag::ack);
        check(on.c->state == TcpState::finWait2, "and is acknowledged");
    }
}

// A FIN is owed, and the ring has room again as acknowledgements come between two passes: the last of them ends the
// repair of the octets before it and leaves the FIN as what is missing (a partial acknowledgement, RFC 6582
// section 3.2, step 3), so the recovery sends it. It is not owed any more.
template<std::size_t Reserve>
void testARecoverySendsTheOwedFin() {
    std::printf("a FIN is owed, and a recovery sends it between two passes (%zu kept)\n", Reserve);
    Crowded<Reserve> on;
    on.accepted();
    on.c->setNodelay(true);
    constexpr std::size_t        segments = 4;
    std::vector<std::byte> const octets(200, std::byte{0x76});
    for(std::size_t i = 0; i < segments; ++i) {
        check(on.c->send(std::span{octets}) == octets.size(), "precondition: a segment is sent");
        on.pass();
        on.leave();
    }
    check(on.to(ours).size() == segments && on.c->sndNxt - on.c->sndUna == segments * octets.size(),
          "precondition: four are in flight");
    on.crowd(on.ring.capacity());
    on.c->close();
    on.pass();
    check(on.ring.full() && on.c->finSent && on.c->controlOwed,
          "precondition: the FIN finds no room and is owed");
    on.leave();
    on.wire.clear();
    for(int again = 0; again < 3; ++again) { on.fromPeer(1001, on.c->sndUna, tcp_flag::ack); }
    check(on.c->fastRecovery && seqGt(on.c->recover, on.c->finSeq),
          "precondition: a segment is lost, the FIN counts among what was in flight");
    on.fromPeer(1001, on.c->finSeq, tcp_flag::ack);
    on.leave();
    auto const fins = [&] {   // since it was last asked (Board::to)
        return std::ranges::count_if(on.to(ours), [](auto const& one) {
            return (one.flags & tcp_flag::fin) != 0;
        });
    };
    check(fins() == 1, "the recovery sends it");
    for(int passes = 0; passes < 5; ++passes) {
        on.pass();
        on.leave();
    }
    check(fins() == 0, "and no pass sends it again");
}

// What a connection has to deliver as its link goes away.
enum class Leaves : std::uint8_t { behindAnOpenedWindow, forTheRing, inFlight };

// A link that is away and comes back - a station that lost its access point and finds the same network again keeps its
// connections, and the stack is not served meanwhile - or a ring that stands still while it is. Data that waits for the
// ring ends no connection, however long: nobody has failed to answer it. (In flight, the user timeout counts.)
template<std::size_t Reserve>
void testALinkThatWasAwayEndsNoConnection() {
    std::printf("the link is away with data to deliver (%zu kept)\n", Reserve);

    struct Away {
        Leaves               what;
        std::chrono::seconds time;
        bool                 served;
    };

    constexpr std::array cases{
      Away{Leaves::behindAnOpenedWindow,  30s, false},
      Away{Leaves::behindAnOpenedWindow,  60s, false},
      Away{Leaves::behindAnOpenedWindow,  90s, false},
      Away{Leaves::behindAnOpenedWindow, 130s, false},
      Away{Leaves::behindAnOpenedWindow,  30s,  true},
      Away{          Leaves::forTheRing,  30s, false},
      Away{          Leaves::forTheRing,  60s, false},
      Away{          Leaves::forTheRing,  90s, false},
      Away{          Leaves::forTheRing, 130s, false},
      Away{          Leaves::forTheRing,  30s,  true},
      Away{            Leaves::inFlight,  30s, false},
      Away{            Leaves::inFlight,  60s, false},
      Away{            Leaves::inFlight,  90s, false},
      Away{            Leaves::inFlight,  30s,  true},
    };
    for(auto const& away : cases) {
        Shut<Reserve>     on;
        std::string const name
          = std::to_string(away.time.count()) + " s" + (away.served ? ", the stack served" : "")
          + (away.what == Leaves::inFlight     ? ", in flight"
             : away.what == Leaves::forTheRing ? ", waiting for the ring"
                                               : ", behind a window that opened");
        if(away.what == Leaves::behindAnOpenedWindow) {
            on.opensWithoutRoom();
        } else {
            on.says(on.c->sndUna, 65535);
            on.pass();
            on.leave();
            if(away.what == Leaves::forTheRing) {
                on.says(on.c->sndNxt, 65535);
                on.crowd(on.ring.capacity() - Reserve);
                std::vector<std::byte> const octets(Shut<Reserve>::waiting, std::byte{0x75});
                (void)on.c->send(std::span{octets});
                on.pass();
            }
        }
        on.wire.clear();
        if(away.served) {
            on.passFor(away.time);
        } else {
            FuzzClock::advance(away.time);
        }
        // The link is back: the driver takes what waits, and the peer answers what it is sent.
        for(int trips = 0; trips < 10 && on.c->tx.size() != 0; ++trips) {
            on.leave();
            on.pass();
            on.leave();
            FuzzClock::advance(10ms);
            if(on.c->state == TcpState::established) { on.says(on.c->sndNxt, 65535); }
        }
        check(on.c->state == TcpState::established && on.c->tx.size() == 0,
              name + ": it lives, and all is delivered");
        if(away.what != Leaves::inFlight) {
            check(on.nothingLost(), name + ": no timeout is counted");
        }
    }
}

// A driver that takes nothing any more, and a peer that is silent: the keepalive gives the connection up. Nothing is in
// flight, so neither the retransmission timer nor the user timeout does.
template<std::size_t Reserve>
void testADriverThatTakesNothingEndsByTheKeepalive() {
    std::printf("a shut window opens, the ring never has room, the peer is silent (%zu kept)\n",
                Reserve);
    using Traits = typename Shut<Reserve>::Traits;
    Shut<Reserve> on;
    on.opensWithoutRoom();
    constexpr auto schedule
      = Traits::tcpKeepaliveIdle + Traits::tcpKeepaliveProbes * Traits::tcpKeepaliveInterval;
    on.passFor(schedule - 1s);
    check(on.c->state == TcpState::established, "it lives as long as the keepalive asks");
    on.passFor(2s);
    check(on.c->state == TcpState::closed && on.c->closeReason == TcpCloseReason::keepalive
            && on.stack.host.stats.tcpRetransmitTimeouts == 0,
          "the keepalive ends it, and no timeout is counted");
}

}   // namespace

int main() {
    forEachPeerShiftAndFamily([] {
        testTheNewerTakesTheOlderOnesPlace();
        testTheFrontIsLeftAlone();
        testTheOneThatLeftIsNotReplaced();
        testOneTheDriverDroppedIsNotReplaced();
        testWhatTellsOfALossKeepsItsFrame();
        testOneWithSackBlocksKeepsItsFrame();
        testNothingAcrossAnotherSegmentOfTheConnection();
        testANewConnectionTakesNoPlace();
        testOneThatWasNotStagedTakesNoPlace();
        testAKeepaliveProbeTakesNoPlace();
        testAWindowUpdateTakesThePlace();
        testAWindowThatReopensIsNotLost();
        testAFinsAnswerSaysIt();
        testAnyOrderOfEvents();
        testWithoutAReserveTheyQueue();
        testNothingIsBuiltForAFullRing<0>();
        testNothingIsBuiltForAFullRing<2>();
        testAClosingPeerIsAnsweredWhenThereIsRoom<0>();
        testAClosingPeerIsAnsweredWhenThereIsRoom<2>();
        testTheLingerRunsWhileTheAnswerIsOwed<0>();
        testTheLingerRunsWhileTheAnswerIsOwed<2>();
        testWhatEndsAConnectionThatOwesAnAnswer<0>();
        testWhatEndsAConnectionThatOwesAnAnswer<2>();
        testAnyOrderWhileAnAnswerIsOwed<0>();
        testAnyOrderWhileAnAnswerIsOwed<2>();
        testASynIsAnsweredWhenThereIsRoom<0>();
        testASynIsAnsweredWhenThereIsRoom<2>();
        testOwedAnswersGoInTheOrderOfTheSyns<0>();
        testOwedAnswersGoInTheOrderOfTheSyns<2>();
        testTheHandshakesTimeStartsAsItsAnswerLeaves<0>();
        testTheHandshakesTimeStartsAsItsAnswerLeaves<2>();
        testTheRoundTripIsTimedFromWhatLeft();
        testAnswersRefusedForAnotherReasonWaitForTheTimer();
        testOnlyTheOneSentIsCounted();
        testAWindowOpensAndTheRingHasNoRoom<0>();
        testAWindowOpensAndTheRingHasNoRoom<2>();
        testDataThatLeavesLateHasAWholeTimeout();
        testAProbesOctetIsNoLoss();
        testWhatElseWaitsBehindTheWindowGoes();
        testTheFinOfARepairGoesOnce<0>();
        testTheFinOfARepairGoesOnce<2>();
        testTheFinOfARepairIsLostOnTheWay<0>();
        testTheFinOfARepairIsLostOnTheWay<2>();
        testTheFinOfARepairRefusedLaterGoesWithTheFirstRoom<0>();
        testTheFinOfARepairRefusedLaterGoesWithTheFirstRoom<2>();
        testTheFinOfARepairRefusedWithRoomGoesWithTheNextPass<0>();
        testTheFinOfARepairRefusedWithRoomGoesWithTheNextPass<2>();
        testARecoverySendsTheOwedFin<0>();
        testARecoverySendsTheOwedFin<2>();
        testALinkThatWasAwayEndsNoConnection<0>();
        testALinkThatWasAwayEndsNoConnection<2>();
        testADriverThatTakesNothingEndsByTheKeepalive<0>();
        testADriverThatTakesNothingEndsByTheKeepalive<2>();
    });
    std::printf(failures != 0 ? "\nFAILED: %d check(s)\n" : "\nall checks passed\n", failures);
    return failures == 0 ? 0 : 1;
}

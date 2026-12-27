// A connection its application lets go of with octets unread is reset, and so is one that gets octets after it - once
// the peer has what it was still to be told.
//
// RFC 9293 section 3.6.1 (SHLD-3; RFC 1122 section 4.2.2.13): "If such a host issues a CLOSE call while received data is
// still pending in the TCP connection, or if new data is received after CLOSE is called, its TCP implementation SHOULD
// send a RST to show that data was lost". The call is Tcp::release - the handle gone, nobody left to read. close() with
// the handle held is the half-close of the same section: the application reads on, for as long as the peer sends.
//
// A server that answers before it has read all of a request - 431 to a header that is too long, 413 to a body - and lets
// go has its answer on the way then, and at a reset a peer may throw that away (section 3.10.7.4). So with part of an
// answer not acknowledged the FIN goes behind it, what the peer sends meanwhile is acknowledged and not kept, the window
// closing on it as before a reader that has stopped (TcpConnection::queueReceived), and the reset follows once the FIN is
// acknowledged. With nothing on the way the next service pass sends it. What is no data draws none: a FIN alone, an
// acknowledgement, octets that came before. Nor does letting go once both sides have sent their FIN (section 3.10.5).
//
// The queue goes back in the call that lets go: its packets (tcpRxKeepPacketBytes) and its blocks of the arena. The slot
// is free with the reset.
//
// A peer that sends on does not decide how long such a connection lives: with the handle gone nothing of it starts
// tcpFinWait2 or tcpUserTimeout afresh.
//
// The peer is the test (TcpLossBoard.hpp), its segments up to 1200 octets, handed in as a driver does: in a packet of
// the pool the stack may keep.

#include "TcpLossBoard.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <optional>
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

// A receive queue of 8192 octets, segments of 512 and more kept in their packets, the rest copied into blocks of an
// arena that never runs short: the window is the queue's own room.
struct Kept : NetFuzz::FuzzSizing {
    static constexpr TcpSizing    tcp{.connections                = 4,
                                      .listeners                  = 2,
                                      .rxBytes                    = 8192,
                                      .txBytes                    = 4096,
                                      .rxKeepPacketBytes          = 512,
                                      .rxChunks                   = 5,
                                      .oooBlocks                  = 4,
                                      .arenaBlocks                = 48,
                                      .arenaBlockBytes            = 512,
                                      .arenaReservedBlocksPerConn = 1,
                                      .arenaReservingConnections  = 2,
                                      .arenaFloorBlocks           = 0};
    static constexpr PacketSizing packets{.count = 32, .largeSlots = 2};
};

// The same with a ring a connection owns, and everything copied into it.
struct Copied : NetFuzz::FuzzSizing {
    static constexpr TcpSizing    tcp{.connections       = 4,
                                      .listeners         = 2,
                                      .rxBytes           = 8192,
                                      .txBytes           = 4096,
                                      .rxKeepPacketBytes = 0,
                                      .oooBlocks         = 4};
    static constexpr PacketSizing packets{.count = 32, .largeSlots = 2};
};

// Everything copied into an arena too small for the queue: the blocks are the room, not the octets.
struct Scarce : NetFuzz::FuzzSizing {
    static constexpr TcpSizing    tcp{.connections                = 4,
                                      .listeners                  = 2,
                                      .rxBytes                    = 8192,
                                      .txBytes                    = 4096,
                                      .rxKeepPacketBytes          = 0,
                                      .rxChunks                   = 5,
                                      .oooBlocks                  = 4,
                                      .arenaBlocks                = 14,
                                      .arenaBlockBytes            = 512,
                                      .arenaReservedBlocksPerConn = 1,
                                      .arenaReservingConnections  = 2,
                                      .arenaFloorBlocks           = 0};
    static constexpr PacketSizing packets{.count = 32, .largeSlots = 2};
};

constexpr std::uint32_t queue = 8192;
constexpr std::uint32_t unread
  = 3 * 1200 + 200;   // three segments kept in their packets, one copied
constexpr std::size_t answer = 180;

template<typename Sizing>
struct Server : LossBoard<Sizing> {
    using Base = LossBoard<Sizing>;
    using Conn = std::remove_reference_t<decltype(*std::declval<Base&>().accepted())>;

    std::size_t idlePackets;
    std::size_t idleBlocks;
    Conn*       connection;

    // What the peer says beside its octets: its window, and up to where it acknowledges (none: all that was sent).
    std::uint16_t                peerWindow{65535};
    std::optional<std::uint32_t> acknowledges{};

    // The connection taken by the application, the peer's first segments received and not read.
    explicit Server(bool request = true)
      : idlePackets{packets()}
      , idleBlocks{blocks()}
      , connection{this->accepted()} {
        this->keepFrames = true;
        if(this->stack.tcp.accept(listening) != connection) { connection = nullptr; }
        if(connection == nullptr || !request) { return; }
        for(std::uint32_t at = 0; at < 3600; at += 1200) { arrives(at, 1200); }
        arrives(3600, 200);
        this->sent.clear();
    }

    [[nodiscard]] std::size_t packets() const { return this->stack.pool.available(); }

    [[nodiscard]] std::size_t blocks() const {
        std::size_t held = 0;
        for(auto const& each : this->stack.tcp.conns) { held += each.rx.blocksHeld(); }
        return held;
    }

    // Everything of the receive queue back: every packet of the pool, every block a receive ring held.
    [[nodiscard]] bool idle() const { return packets() == idlePackets && blocks() == idleBlocks; }

    [[nodiscard]] std::string left() const {
        return std::to_string(idlePackets - packets()) + " packets and " + std::to_string(blocks())
             + " blocks held";
    }

    // `size` octets of the peer's stream from `at` on, in a packet of the pool; `flags` beside ACK.
    void arrives(std::uint32_t at,
                 std::size_t   size,
                 std::uint8_t  flags = 0) {
        std::vector<std::byte> const payload(size, std::byte{0x62});
        auto         octets = segment(peerPort,
                                      listening,
                                      1001 + at,
                                      acknowledges.value_or(connection->sndNxt.value()),
                                      static_cast<std::uint8_t>(tcp_flag::ack | flags),
                                      peerWindow,
                                      payload);
        IpAddr const src    = inFamily(peerIp);
        IpAddr const dst    = inFamily(ourIp);
        storeBigEndian<std::uint16_t>(octets,
                                      16,
                                      l4ChecksumIp(src,
                                                   dst,
                                                   std::to_underlying(IpProto::tcp),
                                                   std::span<std::byte const>{octets}));
        auto packet = this->stack.pool.allocate(octets.size());
        std::ranges::copy(octets, packet.data().begin());
        this->stack.tcp.onSegment(L4In{src, dst, std::to_underlying(IpProto::tcp), packet.data()},
                                  FuzzClock::now(),
                                  &packet);
        packet = {};
        this->stack.tcp.service(FuzzClock::now());
        this->peerNext = std::max(this->peerNext, at + static_cast<std::uint32_t>(size));
    }

    // The time passes in steps of 100 ms; the peer's address stays known.
    void passes(std::chrono::milliseconds time) {
        for(auto left = time; left.count() > 0; left -= 100ms) {
            this->neighbors.answer(this->stack);
            FuzzClock::advance(100ms);
            this->stack.serviceFast(FuzzClock::now());
            this->stack.serviceSlow(FuzzClock::now());
        }
    }

    // How long the connection lives beside a peer that `does` something every 20 s; `limit` if it outlives that.
    template<typename Does>
    [[nodiscard]] std::chrono::seconds lives(Does&&               does,
                                             std::chrono::seconds limit = 400s) {
        for(auto lived = 0s; lived < limit; lived += 1s) {
            if(connection->state == TcpState::closed) { return lived; }
            if(lived.count() % 20 == 19) { does(); }
            passes(1s);
        }
        return limit;
    }

    // Everything that waits is read.
    void read() {
        std::array<std::byte, 2048> into{};
        while(!connection->receive(std::span{into}).empty()) {}
    }

    // What a server does with a request it has done with: the answer, and the handle gone.
    void answers() {
        std::array<std::byte, answer> const text{};
        (void)connection->send(std::span<std::byte const>{text});
        this->stack.tcp.release(connection);
    }

    // The same, and what the peer sends from here on left it before the answer came.
    void refuse() {
        acknowledges = connection->sndNxt.value();
        answers();
    }

    // The peer has all that was sent.
    void takes() {
        acknowledges.reset();
        arrives(this->peerNext, 0);
    }

    // The segment the stack sent last - none: an empty one, whose numbers fit no check.
    [[nodiscard]] WireSegment last() const {
        for(auto frame = this->frames.rbegin(); frame != this->frames.rend(); ++frame) {
            if(auto const wire = lastTcpSegment(*frame)) { return *wire; }
        }
        return {};
    }

    // Reset for what nobody read: the peer told once, its octets up to `ack` acknowledged, the connection over and
    // counted.
    [[nodiscard]] bool reset(std::uint32_t ack) const {
        auto const wire = last();
        return flagged(tcp_flag::rst) == 1 && (wire.flags & tcp_flag::rst) != 0
            && wire.ack - 1001U == ack && connection->state == TcpState::closed
            && this->stats().tcpUnreadResets == 1;
    }

    // What the stack last said: every octet up to `ack` of the peer's stream taken, and room to `edge`.
    [[nodiscard]] bool said(std::uint32_t ack,
                            std::uint32_t edge) const {
        auto const wire = last();
        return wire.ack - 1001U == ack && ack + wire.window == edge;
    }

    [[nodiscard]] bool orderly() const {
        return flagged(tcp_flag::rst) == 0 && this->stats().tcpUnreadResets == 0;
    }

    [[nodiscard]] std::size_t octetsSent() const {
        std::size_t octets = 0;
        for(auto const& each : this->sent) { octets += each.payload; }
        return octets;
    }

    [[nodiscard]] std::size_t flagged(std::uint8_t flag) const {
        return static_cast<std::size_t>(std::ranges::count_if(this->sent, [&](Sent const& each) {
            return (each.flags & flag) != 0;
        }));
    }
};

// Let go with octets unread and nothing on the way, wherever the connection stands while the peer may still take a reset.
template<typename Sizing>
void testLetGoUnread() {
    bool const keeps = Sizing::tcp.rxKeepPacketBytes != 0;
    auto const run   = [&](char const* where, TcpState expected, std::uint32_t ack, auto&& before) {
        Server<Sizing> board;
        if(board.connection == nullptr) {
            check(false, "precondition: a connection");
            return;
        }
        before(board);
        check(board.connection->state == expected && board.connection->available() == unread
                && board.packets() == board.idlePackets - (keeps ? 3U : 0U),
              std::string{"precondition: "} + where + ", 3800 octets unread, " + board.left());
        board.stack.tcp.release(board.connection);
        check(board.idle(), "let go: in the same call the queue is given back, " + board.left());
        board.run(5ms);
        check(board.reset(ack), "a reset in the next pass");
        check(board.connection->pristine && !board.connection->used, "the slot is free");
    };
    run("ESTABLISHED", TcpState::established, unread, [](auto&) {});
    run("CLOSE-WAIT", TcpState::closeWait, unread + 1, [](auto& board) {
        board.arrives(unread, 0, tcp_flag::fin);
    });
    run("FIN-WAIT-1", TcpState::finWait1, unread, [](auto& board) {
        board.connection->close();
        board.run(5ms);
    });
    run("FIN-WAIT-2", TcpState::finWait2, unread, [](auto& board) {
        board.connection->close();
        board.run(5ms);
        board.arrives(unread, 0);
    });
}

// The 431: the request's first octets unread, the answer, the handle gone. `closes`: the peer closes before it has the
// answer.
template<typename Sizing>
void testTheAnswerGoesFirst(bool closes) {
    Server<Sizing> board;
    auto*          connection = board.connection;
    bool const     keeps      = Sizing::tcp.rxKeepPacketBytes != 0;
    check(connection != nullptr && connection->available() == unread
            && board.packets() == board.idlePackets - (keeps ? 3U : 0U),
          "precondition: 3800 octets unread, " + board.left());
    if(connection == nullptr) { return; }

    board.refuse();
    check(board.idle(), "let go: in the same call the queue is given back, " + board.left());

    board.run(5ms);
    check(board.octetsSent() == answer && board.flagged(tcp_flag::fin) == 1 && board.orderly(),
          "the whole answer leaves, one FIN behind it, no reset");
    check(board.said(unread, queue), "the window is what the unread octets left of it");

    // The peer had more under way, and sends it before it has read the answer.
    auto const taken
      = [&] { return board.stats().tcpRxSegmentsKept + board.stats().tcpRxSegmentsCopied; };
    auto const before = taken();
    board.arrives(unread, 1200);
    board.run(250ms);
    check(board.said(unread + 1200, queue), "what still arrives is acknowledged, the edge stays");
    check(board.idle(), "and is not kept, " + board.left());
    board.arrives(unread + 1200, 100);
    board.run(250ms);
    check(board.said(unread + 1300, queue) && board.idle(),
          "a small segment the same, " + board.left());

    check(taken() == before, "nor counted as kept or copied");

    // A hole: what lies behind it waits in the out-of-order cache, reported, until the hole is filled.
    board.arrives(unread + 1400, 1200);
    check(board.last().ack - 1001U == unread + 1300 && board.sent.back().blocks.size() == 1,
          "a segment ahead of a hole is reported as before");
    board.arrives(unread + 1300, 100);
    board.run(250ms);
    check(board.said(unread + 2600, queue) && board.idle(),
          "the hole filled, both are acknowledged and none is kept, " + board.left());

    if(!closes) {
        // Its answer, and not yet the FIN behind it.
        board.acknowledges = connection->sndNxt.value() - 1U;
        board.arrives(unread + 2600, 0);
        board.run(5ms);
        check(connection->state == TcpState::finWait1 && board.orderly(),
              "the answer acknowledged, the FIN not: no reset yet");
        board.takes();
        check(board.reset(unread + 2600), "the FIN acknowledged: a reset");
        board.run(5ms);
        check(connection->pristine && !connection->used && board.idle(), "and the slot is free");
        return;
    }
    board.arrives(unread + 2600, 0, tcp_flag::fin);
    board.acknowledges.reset();
    board.arrives(unread + 2601, 0);
    board.run(5ms);
    check(connection->state == TcpState::timeWait && board.last().ack - 1001U == unread + 2601
            && board.orderly(),
          "the peer's FIN ends it in order: TIME-WAIT, no reset");
    check(board.idle(), "nothing held through TIME-WAIT, " + board.left());
    board.run(Server<Sizing>::Traits::tcpTimeWait + 10ms);
    check(connection->state == TcpState::closed && connection->available() == 0,
          "and the slot is free after it");
}

// A peer that sends on whatever it is told: the window closes on it and stays closed.
template<typename Sizing>
void testTheWindowClosesAsBefore() {
    Server<Sizing> board;
    if(board.connection == nullptr) {
        check(false, "precondition: a connection");
        return;
    }
    board.refuse();
    board.run(5ms);
    std::uint32_t at = unread;
    for(; at + 1200 <= queue; at += 1200) { board.arrives(at, 1200); }
    board.arrives(at, queue - at);
    board.run(250ms);
    check(board.said(queue, queue), "the queue's 8192 octets taken in all, the window shut");
    board.arrives(queue, 1200);
    board.run(3s);
    check(board.said(queue, queue),
          "what comes past it is not taken, and no window update invites more");
    check(board.idle(), "nothing kept, " + board.left());
}

// The peer had closed already: LAST-ACK.
template<typename Sizing>
void testLetGoInCloseWait() {
    Server<Sizing> board;
    if(board.connection == nullptr) {
        check(false, "precondition: a connection");
        return;
    }
    board.arrives(unread, 0, tcp_flag::fin);
    check(board.connection->state == TcpState::closeWait && board.connection->available() == unread,
          "precondition: the peer has closed, its octets unread");
    board.refuse();
    check(board.idle(), "let go: the queue is given back, " + board.left());
    board.run(5ms);
    check(board.connection->state == TcpState::lastAck && board.octetsSent() == answer
            && board.flagged(tcp_flag::fin) == 1 && board.orderly(),
          "the whole answer leaves, a FIN behind it, no reset");
}

// All read, and octets come while the answer is on the way: the same.
template<typename Sizing>
void testOctetsBeforeTheAnswerIsTaken() {
    auto const run = [&](std::string const& what, std::uint16_t offers, auto&& sends) {
        Server<Sizing> board;
        if(board.connection == nullptr) {
            check(false, "precondition: a connection");
            return;
        }
        board.read();
        board.peerWindow = offers;
        board.arrives(unread, 0);
        board.refuse();
        board.run(5ms);
        sends(board);
        board.run(5ms);
        check(board.orderly() && board.idle(),
              what + ": no reset yet, nothing kept, " + board.left());
        board.peerWindow = 65535;
        board.arrives(board.peerNext, 0);
        board.run(5ms);
        check(board.octetsSent() == answer && board.flagged(tcp_flag::fin) == 1 && board.orderly(),
              "  the whole answer, a FIN behind it");
        auto const all = board.peerNext;
        board.takes();
        check(board.reset(all), "  both acknowledged: a reset");
        board.run(5ms);
        check(board.connection->pristine && !board.connection->used, "  the slot is free");
    };
    auto const octet = [](auto& board) { board.arrives(unread, 1); };
    run("one octet, the answer on the wire", 65535, octet);
    run("one octet, the answer waiting for the peer's window", 0, octet);
    run("a segment, the same", 0, [](auto& board) { board.arrives(unread, 1200); });
    // The peer reads to our FIN and closes: with the acknowledgement of it.
    Server<Sizing> board;
    if(board.connection == nullptr) { return; }
    board.refuse();
    board.run(5ms);
    board.acknowledges.reset();
    board.arrives(unread, 0, tcp_flag::fin);
    board.run(5ms);
    check(board.connection->state == TcpState::timeWait && board.orderly(),
          "a FIN with the acknowledgement of ours: in order, no reset");
}

// How soon its slot is free, beside a client that says nothing more.
template<typename Sizing>
void testASilentClientWithAnAnswerPendingLeavesItsSlot() {
    using Board     = Server<Sizing>;
    auto const free = [](Board const& board) {
        return board.connection->state == TcpState::closed && !board.connection->used;
    };
    {
        Board board;
        if(board.connection == nullptr) { return; }
        board.refuse();
        board.run(5ms);
        board.takes();
        check(free(board),
              "octets unread, it takes the answer: the slot free with its acknowledgement");
    }
    {
        Board board;
        if(board.connection == nullptr) { return; }
        board.read();
        board.answers();
        board.run(5ms);
        board.takes();
        auto const lived = board.lives([] {});
        check(free(board)
                && lived
                     <= std::chrono::ceil<std::chrono::seconds>(Board::Traits::tcpFinWait2) + 1s,
              "all read, it takes the answer: free after " + std::to_string(lived.count())
                + " s, or once a new connection needs it");
    }
    {
        Board board;
        if(board.connection == nullptr) { return; }
        board.refuse();
        board.run(5ms);
        auto const lived = board.lives([] {});
        check(free(board)
                && lived
                     <= std::chrono::ceil<std::chrono::seconds>(Board::Traits::tcpUserTimeout) + 1s,
              "octets unread, it never takes the answer: free after "
                + std::to_string(lived.count()) + " s");
    }
}

// Everything read: the answer leaves whole, a FIN behind it. What the peer then sends that is no new octet changes
// nothing of that.
template<typename Sizing>
void testLetGoRead() {
    Server<Sizing> board;
    if(board.connection == nullptr) {
        check(false, "precondition: a connection");
        return;
    }
    board.read();
    board.answers();
    board.run(5ms);
    check(board.octetsSent() == answer && board.flagged(tcp_flag::fin) == 1 && board.orderly(),
          "all read, let go: the whole answer, one FIN behind it, no reset");
    board.arrives(3600, 200);
    board.arrives(unread - 1, 0);
    board.run(250ms);
    check(board.connection->state == TcpState::finWait2 && board.orderly(),
          "octets that came before, an acknowledgement a number behind: no reset");
    board.arrives(unread, 0, tcp_flag::fin);
    board.run(5ms);
    check(board.connection->state == TcpState::timeWait && board.orderly()
            && board.last().ack - 1001U == unread + 1 && board.octetsSent() == answer,
          "a FIN alone is no data: TIME-WAIT, no reset, nothing sent twice");
    board.arrives(unread, 1);
    board.run(Server<Sizing>::Traits::tcpTimeWait + 10ms);
    check(board.connection->state == TcpState::closed && board.orderly() && board.idle(),
          "nor does TIME-WAIT send one, and the slot is free after it, " + board.left());
}

// Octets the peer sends after the handle has gone.
template<typename Sizing>
void testOctetsAfterIt() {
    auto const run = [&](std::string const& what, std::uint32_t ack, auto&& before, auto&& sends) {
        Server<Sizing> board;
        if(board.connection == nullptr) {
            check(false, "precondition: a connection");
            return;
        }
        board.read();
        before(board);
        board.answers();
        board.run(5ms);
        check(board.orderly(), "precondition: all read, let go in order");
        sends(board);
        check(board.reset(ack) && board.idle(), what + ": a reset, " + board.left());
        board.run(5ms);
        check(board.connection->pristine && !board.connection->used, "  the slot is free");
    };
    auto const nothing = [](auto&) {};
    auto const octets  = [](auto& board) { board.arrives(unread, 1200); };
    run("a segment, our FIN acknowledged with it", unread, nothing, octets);
    run("one octet", unread, nothing, [](auto& board) { board.arrives(unread, 1); });
    run("octets with a FIN", unread, nothing, [](auto& board) {
        board.arrives(unread, 100, tcp_flag::fin);
    });
    run("a segment sent again with an octet more", unread, nothing, [](auto& board) {
        board.arrives(3600, 201);
    });
    run("octets behind a hole", unread, nothing, [](auto& board) {
        board.arrives(unread + 100, 10);
    });
    run(
      "the hole before octets that were parked",
      unread,
      [](auto& board) { board.arrives(unread + 100, 100); },
      [](auto& board) { board.arrives(unread, 100); });
}

// The room can be short of something else than octets: of blocks in the arena. Letting go gives those back, and the
// window does not open for it; what it had promised is taken.
template<typename Sizing>
void testTheEdgeStays(char const*   what,
                      std::uint32_t segments) {
    Server<Sizing> board{false};
    if(board.connection == nullptr) {
        check(false, "precondition: a connection");
        return;
    }
    for(std::uint32_t i = 0; i < segments; ++i) { board.arrives(i * 1200, 1200); }
    board.run(250ms);
    auto const          wire    = board.last();
    std::uint32_t const taken   = wire.ack - 1001U;
    std::uint32_t const edge    = taken + wire.window;
    std::size_t const   room    = board.connection->rx.freeSpace();
    auto const          updates = board.stats().tcpWindowUpdatesSent;
    check(taken == segments * 1200 && taken + room < queue && edge > taken,
          std::string{"precondition: "} + what + ", " + std::to_string(taken)
            + " octets unread, room for " + std::to_string(room) + ", promised "
            + std::to_string(wire.window));
    board.refuse();
    board.run(5ms);
    board.arrives(taken, 0);
    board.run(3s);
    check(board.said(taken, edge) && board.stats().tcpWindowUpdatesSent == updates,
          "let go: the window's edge stays, no window update");
    for(std::uint32_t at = taken; at < edge; at += 1200) {
        board.arrives(at, std::min(1200U, edge - at));
    }
    board.run(3s);
    check(board.said(edge, edge), "the peer's octets up to it are taken, and the window is shut");
    check(board.idle() && board.stats().tcpWindowUpdatesSent == updates,
          "nothing kept, no window update, " + board.left());
}

// Another connection has taken every block since. What is not kept needs none: a segment within the window is taken
// whole, and is no sign that the arena is short.
void testTheArenaOfOthersDoesNotMatter() {
    Server<Scarce> board;
    // (An open that stays in its handshake: a connection like any other to the arena.)
    auto* const other = board.stack.tcp.connect(inFamily(peerIp), 9000, FuzzClock::now());
    if(board.connection == nullptr || other == nullptr) {
        check(false, "precondition: two connections");
        return;
    }
    board.refuse();
    board.run(5ms);
    board.arrives(unread, 0);
    std::vector<std::byte> const theirs(queue);
    while(other->rx.push_back(theirs) != 0) {}
    std::size_t const room     = board.connection->rx.freeSpace();
    std::size_t const promised = board.connection->rcvAdv - board.connection->rcvNxt;
    auto const lack   = [&] { return board.stats().tcpRxShortAccept + board.stats().tcpRxNoChunk; };
    auto const before = lack();
    check(room < 1200 && promised >= 1200,
          "precondition: another connection holds the arena, room for " + std::to_string(room)
            + ", promised " + std::to_string(promised));
    board.arrives(unread, 1200);
    check(board.connection->rcvNxt.value() - peerShift == 1001 + unread + 1200 && lack() == before,
          "a segment within the window is taken whole, no lack of room counted");
}

// Into a window that is shut: the octet of a zero-window probe (section 3.8.6.1) is new data like any other. Shut here
// by the arena: the peer has filled the window, and what the application then reads another connection takes, before a
// segment of ours has offered it again.
void testAProbeIntoAShutWindow() {
    Server<Scarce> board;
    // (An open that stays in its handshake: a connection like any other to the arena.)
    auto* const other = board.stack.tcp.connect(inFamily(peerIp), 9000, FuzzClock::now());
    if(board.connection == nullptr || other == nullptr) {
        check(false, "precondition: two connections");
        return;
    }
    // Up to where our segments acknowledge the peer's stream, and up to where they have offered it.
    std::uint32_t taken    = 0;
    std::uint32_t edge     = 0;
    auto const    followed = [&] {
        for(auto const& frame : board.frames) {
            auto const wire = lastTcpSegment(frame);
            if(!wire || wire->dport != peerPort) { continue; }
            taken = std::max(taken, wire->ack - 1001U);
            edge  = std::max(edge, wire->ack - 1001U + wire->window);
        }
    };
    for(followed(); taken != edge && board.connection->available() != 0;) {
        auto const before = taken;
        board.arrives(taken, std::min<std::size_t>(edge - taken, 1200));
        followed();
        // No block for it, the other connection's share: the application reads one free.
        if(std::array<std::byte, 512> into{}; taken == before) {
            (void)board.connection->receive(std::span{into});
        }
    }
    board.read();
    std::vector<std::byte> const theirs(queue);
    while(other->rx.push_back(theirs) != 0) {}
    board.answers();
    board.run(5ms);
    followed();
    check(taken == edge && board.orderly(),
          "precondition: another connection holds the arena, the window is shut");
    board.arrives(taken, 1);
    check(board.reset(taken), "an octet into the shut window: a reset");
}

// Both FINs are out before the handle goes: there is nothing left to reset (section 3.10.5), and the answer is
// delivered.
template<typename Sizing>
void testLetGoInLastAck(std::size_t says) {
    Server<Sizing> board;
    if(board.connection == nullptr) {
        check(false, "precondition: a connection");
        return;
    }
    board.arrives(unread, 0, tcp_flag::fin);
    std::array<std::byte, answer> const text{};
    (void)board.connection->send(std::span<std::byte const>{text}.first(says));
    board.connection->close();
    board.run(5ms);
    check(board.connection->state == TcpState::lastAck && board.connection->available() == unread,
          "precondition: LAST-ACK, 3800 octets unread");
    board.stack.tcp.release(board.connection);
    check(board.idle(), "let go: the queue is given back, " + board.left());
    board.run(5ms);
    check(board.connection->state == TcpState::lastAck && board.octetsSent() == says
            && board.flagged(tcp_flag::fin) == 1 && board.orderly(),
          "the whole answer, one FIN behind it, no reset");
}

// The application asked for a reset itself: one, and not counted as this.
template<typename Sizing>
void testAnAbortIsNotThis() {
    Server<Sizing> board;
    if(board.connection == nullptr) {
        check(false, "precondition: a connection");
        return;
    }
    board.connection->abort();
    board.stack.tcp.release(board.connection);
    board.run(5ms);
    check(board.flagged(tcp_flag::rst) == 1 && board.stats().tcpUnreadResets == 0
            && board.connection->state == TcpState::closed,
          "aborted and let go: one reset, not counted for unread octets");
}

// close() alone gives nothing back: whoever holds the handle may read on, what arrives after it, too.
template<typename Sizing>
void testAHandleReadsOnAfterClose() {
    Server<Sizing> board;
    if(board.connection == nullptr) {
        check(false, "precondition: a connection");
        return;
    }
    board.connection->close();
    board.run(5ms);
    board.arrives(unread, 1200);
    std::vector<std::byte> into(queue);
    std::size_t            octets = 0;
    for(int reads = 0; reads < 20; ++reads) {
        auto const got = board.connection->receive(std::span{into});
        octets += static_cast<std::size_t>(std::ranges::count(got, std::byte{0x62}));
    }
    check(octets == unread + 1200 && board.orderly(),
          "closed, the handle held: all 5000 octets are read, no reset");
    // (FIN-WAIT keeps the receive ring's reservation, a block: TcpConnection::finishReservations.)
    check(board.packets() == board.idlePackets && board.blocks() <= board.idleBlocks + 1,
          "and with the last of them the queue is empty, " + board.left());
    board.stack.tcp.release(board.connection);
    board.run(5ms);
    check(board.orderly() && board.flagged(tcp_flag::fin) == 1, "let go then: no reset either");
}

// A view taken before the handle went, put away after it: it takes nothing off the count the window is made of.
template<typename Sizing>
void testAViewThatComesTooLate() {
    Server<Sizing> board;
    if(board.connection == nullptr) {
        check(false, "precondition: a connection");
        return;
    }
    {
        auto const late = board.connection->receiveView();
        board.refuse();
    }
    board.run(5ms);
    check(board.idle() && board.said(unread, queue),
          "a view put away after the handle changes nothing, " + board.left());
}

// Reset before the application let go: the slot is free at once, and its queue empty for the next connection.
void testAClosedSlotStartsAfresh() {
    Server<Scarce> board;
    if(board.connection == nullptr) {
        check(false, "precondition: a connection");
        return;
    }
    board.arrives(unread, 0, tcp_flag::rst);
    check(board.connection->state == TcpState::closed && board.connection->available() == unread,
          "precondition: reset by the peer, the octets unread still there");
    board.stack.tcp.release(board.connection);
    board.run(5ms);
    check(board.connection->rx.empty() && board.idle() && board.orderly(),
          "let go: the slot's queue is empty, all of its room free, no reset");
}

// How a connection nobody reads ends beside a peer that does not close: by its own limit, and the peer is told.
template<typename Sizing>
void testNoPeerHoldsItInFinWait2() {
    using Board          = Server<Sizing>;
    constexpr auto limit = std::chrono::ceil<std::chrono::seconds>(Board::Traits::tcpFinWait2) + 1s;
    std::printf(" FIN-WAIT-2\n");
    auto const ends = [&](std::string const& what, auto&& does) {
        Board board;
        if(board.connection == nullptr) {
            check(false, "precondition: a connection");
            return;
        }
        board.read();
        board.answers();
        board.run(5ms);
        board.arrives(unread, 0);
        check(board.connection->state == TcpState::finWait2, "precondition: FIN-WAIT-2");
        auto const before = board.stats().tcpFinWait2Timeouts;
        auto const lived  = board.lives([&] { does(board); });
        check(lived <= limit && board.stats().tcpFinWait2Timeouts == before + 1
                && board.flagged(tcp_flag::rst) == 1 && board.idle(),
              what + ": gone after " + std::to_string(lived.count()) + " s, the peer told");
    };
    ends("a silent peer", [](Board&) {});
    ends("a zero-window probe without an octet, a number behind",
         [](Board& board) { board.arrives(unread - 1, 0); });
    ends("the last octet again", [](Board& board) { board.arrives(unread - 1, 1); });
    ends("an acknowledgement", [](Board& board) { board.arrives(unread, 0); });
}

// Let go of in FIN-WAIT-2, after a segment of the peer's: what is left of the wait that segment began.
template<typename Sizing>
void testLetGoInFinWait2() {
    Server<Sizing> board;
    if(board.connection == nullptr) {
        check(false, "precondition: a connection");
        return;
    }
    board.connection->close();
    board.run(5ms);
    std::uint32_t at = unread;
    board.arrives(at, 0);
    board.passes(50s);
    board.arrives(at++, 1);
    board.read();
    board.passes(10s);
    check(board.connection->state == TcpState::finWait2,
          "precondition: FIN-WAIT-2, the handle held");
    board.stack.tcp.release(board.connection);
    auto const lived = board.lives([&] { board.arrives(at - 1, 1); });
    check(lived >= 49s && lived <= 51s && board.flagged(tcp_flag::rst) == 1,
          "let go of 10 s after a segment of the peer's: gone after "
            + std::to_string(lived.count()) + " s more");
}

// The half-close: held and read, it stays for as long as the peer sends.
template<typename Sizing>
void testAHandleThatReadsKeepsIt() {
    Server<Sizing> board;
    if(board.connection == nullptr) {
        check(false, "precondition: a connection");
        return;
    }
    board.connection->close();
    board.run(5ms);
    std::uint32_t          at = unread;
    std::vector<std::byte> into(queue);
    auto const             lived = board.lives([&] {
        (void)board.connection->receive(std::span{into});
        board.arrives(at++, 1);
    });
    check(lived == 400s && board.connection->state == TcpState::finWait2,
          "held and read, the peer sending: still there after " + std::to_string(lived.count())
            + " s");
    auto const silent = board.lives([] {});
    check(silent <= 61s, "and gone after " + std::to_string(silent.count()) + " s of silence");
}

// The answer does not leave: the peer keeps its window shut (tcpUserTimeout), and sends on.
template<typename Sizing>
void testNoPeerHoldsTheAnswer() {
    using Board = Server<Sizing>;
    constexpr auto limit
      = std::chrono::ceil<std::chrono::seconds>(Board::Traits::tcpUserTimeout) + 1s;
    std::printf(" the answer not taken\n");
    // `ended`: the counter of what ends it.
    auto const run = [&](std::string const& what, bool held, auto&& ended, auto&& does) {
        Board board;
        if(board.connection == nullptr) {
            check(false, "precondition: a connection");
            return;
        }
        std::uint32_t at = unread;
        board.read();
        board.peerWindow = 0;
        board.arrives(at, 0);
        board.acknowledges = board.connection->sndNxt.value();
        if(held) {
            std::array<std::byte, answer> const text{};
            (void)board.connection->send(std::span<std::byte const>{text});
        } else {
            board.answers();
        }
        auto const        before = ended(board.stats());
        auto const        lived  = board.lives([&] { does(board, at); });
        std::string const after  = std::to_string(lived.count()) + " s";
        if(held) {
            check(lived == 400s, what + ": still there after " + after);
            return;
        }
        check(lived <= limit && ended(board.stats()) == before + 1
                && board.flagged(tcp_flag::rst) == 1 && board.idle(),
              what + ": gone after " + after + ", the peer told");
    };
    auto const octet = [](Board& board, std::uint32_t& at) { board.arrives(at++, 1); };
    // Nothing in flight, nothing heard: the keepalive finds the peer gone before the user timeout does.
    auto const silence = [](auto const& stats) { return stats.tcpKeepaliveGiveups; };
    auto const timeout = [](auto const& stats) { return stats.tcpUserTimeouts; };
    run("a shut window, a silent peer", false, silence, [](Board&, std::uint32_t&) {});
    run("a shut window, the same octet again", false, timeout, [](Board& board, std::uint32_t& at) {
        board.arrives(at - 1, 1);
    });
    run("a shut window, an octet each time", false, timeout, octet);
    run("held, a shut window, an octet each time", true, timeout, octet);
}

template<typename Sizing>
void all(char const* what) {
    std::printf("%s\n", what);
    testLetGoUnread<Sizing>();
    testTheAnswerGoesFirst<Sizing>(false);
    testTheAnswerGoesFirst<Sizing>(true);
    testTheWindowClosesAsBefore<Sizing>();
    testLetGoInCloseWait<Sizing>();
    testOctetsBeforeTheAnswerIsTaken<Sizing>();
    testASilentClientWithAnAnswerPendingLeavesItsSlot<Sizing>();
    testLetGoRead<Sizing>();
    testOctetsAfterIt<Sizing>();
    testLetGoInLastAck<Sizing>(answer);
    testLetGoInLastAck<Sizing>(0);
    testAnAbortIsNotThis<Sizing>();
    testAHandleReadsOnAfterClose<Sizing>();
    testAViewThatComesTooLate<Sizing>();
    testNoPeerHoldsItInFinWait2<Sizing>();
    testLetGoInFinWait2<Sizing>();
    testAHandleThatReadsKeepsIt<Sizing>();
    testNoPeerHoldsTheAnswer<Sizing>();
}

}   // namespace

int main() {
    std::printf("TCP resets a connection let go with octets unread, or sent more after it\n");
    forEachPeerShiftAndFamily([] {
        all<Kept>("segments kept in their packets, a shared arena");
        all<Copied>("segments copied into a ring of the connection's own");
        std::printf("an arena too small for the queue\n");
        testTheEdgeStays<Scarce>("the arena short", 3);
        testTheArenaOfOthersDoesNotMatter();
        testAProbeIntoAShutWindow();
        testAClosedSlotStartsAfresh();
    });

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

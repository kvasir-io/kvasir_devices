// How long room offered again on a shared link receive ring counts (Tcp::offeredAgain), and which connections use what
// they are offered (Tcp::noteOctets).
//
// A link that keeps what arrives in a ring of a few frames (TcpSizing::linkRxBytes) has its connections offered parts
// of it; one that used up its part and is offered room again counts as receiving until its octets come, for the round
// trip's timeout of RFC 6298 (2.3), SRTT + 4 * RTTVAR - at least tcpDelayedAck, at most tcpReceivingFor, and
// tcpReceivingFor with no round trip measured. After one measurement R, SRTT is R and RTTVAR R / 2 (2.2): the timeout
// is 3 R. No tcpDelayedAck at least on a ring of two segments: what is left does not take the peer's next segment, so
// none is in flight, and it waits for no acknowledgement of ours. The peer is the test (TcpLossBoard.hpp), its
// segments 1460 octets; the clock does not move while they come.
//
// A connection whose offers stand for longer than that and tcpDelayedAck sends small messages, or a segment now and
// then: it has no part of the ring and is offered a segment with every acknowledgement, until a segment's worth of its
// octets follows an offer at once.
//
// And a connection whose acknowledgement waits for its next turn gets it at once when the receivers no longer take
// turns (Tcp::heldForNoTurn): the turn does not come. Refused by the driver, it is tried once a pass from then on.
//
// And the ring is counted in frames (Tcp::ringSegment): one holds a full segment of 1448 octets where the peer sends
// timestamps and of 1460 where it does not. A connection offered less than a segment holds no part (Tcp::offeredAgain);
// one whose peer has stopped beside room for a segment is told (Tcp::quietWithARest). And a turn whose room is gone
// before it was told is not told (Tcp::withdrawTurn).

#include "TcpLossBoard.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <optional>
#include <span>
#include <string>
#include <tuple>
#include <utility>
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

// The time the line takes to fill a ring of two frames (TcpSizing::linkRxFills), longer than any pass here: the ring is
// read in time. And a 10BASE-T1S MAC-PHY's, whose two take 2.5 ms.
constexpr std::chrono::microseconds readInTime{1s};
constexpr std::chrono::microseconds t1sFills{2458};

// One connection on a link whose receive ring holds two of the stack's full segments, its queue roomier than that.
struct OnALinkRing : NetFuzz::FuzzSizing {
    static constexpr TcpSizing tcp{.connections = 2,
                                   .listeners   = 2,
                                   .rxBytes     = 8192,
                                   .txBytes     = 1024,
                                   .oooBlocks   = 4,
                                   .linkRxBytes = 4096,
                                   .linkRxFills = readInTime};
};

// The same with a ring that holds less than two of them: a part of one segment, and turns for two connections.
struct OnASmallRing : NetFuzz::FuzzSizing {
    static constexpr TcpSizing tcp{.connections = 2,
                                   .listeners   = 2,
                                   .rxBytes     = 8192,
                                   .txBytes     = 1024,
                                   .oooBlocks   = 4,
                                   .linkRxBytes = 2800,
                                   .linkRxFills = readInTime};
};

// Four frames: a part of two segments beside a second connection, on a ring whose segments are acknowledged two at a
// time. Alone, or on a ring of fewer than three frames, more is offered before a part of two is used up.
struct OnARingOfFour : NetFuzz::FuzzSizing {
    static constexpr TcpSizing tcp{.connections = 2,
                                   .listeners   = 2,
                                   .rxBytes     = 8192,
                                   .txBytes     = 1024,
                                   .oooBlocks   = 4,
                                   .linkRxBytes = 4 * 1448};
};

// Two frames, as TcpSizing::linkRxBytes counts them: the receive buffer of a 10BASE-T1S MAC-PHY.
struct OnTwoFrames : NetFuzz::FuzzSizing {
    static constexpr TcpSizing tcp{.connections = 2,
                                   .listeners   = 2,
                                   .rxBytes     = 8192,
                                   .txBytes     = 1024,
                                   .oooBlocks   = 4,
                                   .linkRxBytes = 2 * 1448,
                                   .linkRxFills = readInTime};
};

// The same with a staging ring that can be told to refuse the frames, as a driver's full one does.
struct OnASmallRingRefusing : OnASmallRing {
    static constexpr bool faultInjection = true;
};

// The small ring over an arena of four blocks, all of them reserved: a block a ring for each of the two connections.
struct OnASmallRingOverAnArena : NetFuzz::FuzzSizing {
    static constexpr TcpSizing tcp{.connections                = 2,
                                   .listeners                  = 2,
                                   .rxBytes                    = 4096,
                                   .txBytes                    = 1024,
                                   .oooBlocks                  = 4,
                                   .arenaBlocks                = 4,
                                   .arenaBlockBytes            = 1024,
                                   .arenaReservedBlocksPerConn = 1,
                                   .arenaReservingConnections  = 2,
                                   .arenaFloorBlocks           = 0,
                                   .linkRxBytes                = 2800,
                                   .linkRxFills                = readInTime};
};

// And with room for three: no longer the ring of two, and a part of one segment beside a second connection.
struct OnARingOfThree : NetFuzz::FuzzSizing {
    static constexpr TcpSizing tcp{.connections = 2,
                                   .listeners   = 2,
                                   .rxBytes     = 8192,
                                   .txBytes     = 1024,
                                   .oooBlocks   = 4,
                                   .linkRxBytes = 4400};
};

// Two connections and an arena the first has most of, by its reservation of six blocks a ring: the second's queue,
// empty, has the room of the other two, less than a segment.
struct OnALinkRingAndAnArena : NetFuzz::FuzzSizing {
    static constexpr TcpSizing tcp{.connections                = 2,
                                   .listeners                  = 2,
                                   .rxBytes                    = 4096,
                                   .txBytes                    = 3072,
                                   .oooBlocks                  = 4,
                                   .arenaBlocks                = 14,
                                   .arenaBlockBytes            = 512,
                                   .arenaReservedBlocksPerConn = 6,
                                   .arenaReservingConnections  = 1,
                                   .linkRxBytes                = 4096,
                                   .linkRxFills                = readInTime};
};

// The same behind a ring of three frames.
struct OnThreeFramesAndAnArena : OnALinkRingAndAnArena {
    static constexpr TcpSizing tcp = [] {
        auto sizing        = OnALinkRingAndAnArena::tcp;
        sizing.linkRxBytes = 4400;
        return sizing;
    }();
};

// Two connections and an arena whose blocks are all theirs, one a ring: an empty receive queue has the room of a block,
// 1024 octets, less than a segment, and gets no more of it. Behind a ring of two frames, and behind a link that keeps
// none.
struct OnABlockEach : NetFuzz::FuzzSizing {
    static constexpr TcpSizing tcp{.connections                = 2,
                                   .listeners                  = 2,
                                   .rxBytes                    = 8192,
                                   .txBytes                    = 2048,
                                   .oooBlocks                  = 4,
                                   .arenaBlocks                = 4,
                                   .arenaBlockBytes            = 1024,
                                   .arenaReservedBlocksPerConn = 1,
                                   .arenaReservingConnections  = 2,
                                   .arenaFloorBlocks           = 0,
                                   .linkRxBytes                = 2 * 1448,
                                   .linkRxFills                = readInTime};
};

struct OnABlockEachAndNoRing : OnABlockEach {
    static constexpr TcpSizing tcp = [] {
        auto sizing        = OnABlockEach::tcp;
        sizing.linkRxBytes = 0;
        return sizing;
    }();
};

// The same with blocks of 2048 octets: room for a segment, not for two.
struct OnALargerBlockEachAndNoRing : OnABlockEachAndNoRing {
    static constexpr TcpSizing tcp = [] {
        auto sizing            = OnABlockEachAndNoRing::tcp;
        sizing.arenaBlockBytes = 2048;
        return sizing;
    }();
};

using Traits = LossBoard<OnALinkRing>::Traits;

// The peer's segments: full ones of an Ethernet link, so that two of them use the part up.
constexpr std::uint16_t peerSegment = 1460;

// A second connection, from the next port of the peer's, `stamped` with timestamps; more of them each from its own.
template<typename Board>
[[nodiscard]] auto* acceptAnother(Board&        board,
                                  bool          stamped = false,
                                  std::uint16_t another = peerPort + 1) {
    std::vector<std::byte> offer{std::byte{2},
                                 std::byte{4},
                                 std::byte{peerSegment >> 8},
                                 std::byte{peerSegment & 0xff}};
    std::vector<std::byte> none;
    if(stamped) {
        board.stamp(offer);
        board.stamp(none);
    }
    auto syn = segmentWithOptions(another, listening, 1000, 0, tcp_flag::syn, 65535, offer);
    deliver(board.stack, syn);
    if(auto const next = NetFuzz::halfOpenAck(board.stack, another)) {
        auto third
          = segmentWithOptions(another, listening, 1001, *next, tcp_flag::ack, 65535, none);
        deliver(board.stack, third);
    }
    return findConn(board.stack, another, listening);
}

// A board whose connection has the round trip `measured` (none: no measurement), then `count` segments of the peer's
// of `size` octets, into an offer of `offered` octets in the handshake's place (0: that), `beside` a second connection
// that counts as receiving; how long after them the first does. Its application reads what comes: one that leaves its
// queue full is offered nothing (testOneOfferedLessThanASegmentHoldsNoPart). Nothing when there is no connection.
template<typename Sizing>
[[nodiscard]] std::optional<std::chrono::milliseconds> countsFor(std::optional<Millis32> measured,
                                                                 std::size_t             count,
                                                                 std::size_t size    = peerSegment,
                                                                 std::size_t offered = 0,
                                                                 bool        beside  = false) {
    LossBoard<Sizing> board;
    auto*             c = board.accepted(true, false, peerSegment);
    if(c == nullptr) { return std::nullopt; }
    if(beside) {
        auto* second = acceptAnother(board);
        if(second == nullptr) { return std::nullopt; }
        second->receivingUntil = FuzzClock::now() + 1h;
    }
    c->rtt.reset();
    if(measured) { c->rtt.sample(*measured); }
    if(offered != 0) { c->rcvAdv = c->rcvNxt + static_cast<std::uint32_t>(offered); }
    std::uint32_t const    una = c->sndUna.value();
    std::vector<std::byte> payload(size);
    std::vector<std::byte> read(size);
    for(std::size_t index = 0; index < count; ++index) {
        auto arriving = segment(peerPort,
                                listening,
                                1001 + static_cast<std::uint32_t>(index * size),
                                una,
                                tcp_flag::ack,
                                65535,
                                payload);
        deliver(board.stack, arriving);
        (void)c->receive(std::span<std::byte>{read});
        board.stack.tcp.service(FuzzClock::now());
    }
    if(!c->receivingUntil.set()) { return std::chrono::milliseconds{-1}; }
    return std::chrono::duration_cast<std::chrono::milliseconds>(c->receivingUntil.at()
                                                                 - FuzzClock::now());
}

// `shortest`: what a round trip of 5 ms counts for, tcpDelayedAck on a ring of more than two
// frames. `beside`: countsFor.
template<typename Sizing>
void testTheOfferCountsForTheRoundTripsTimeout(char const*               part,
                                               char const*               shortestIs,
                                               std::chrono::milliseconds shortest,
                                               bool                      beside) {
    std::printf("room offered again counts for the round trip's timeout: %s\n", part);
    // How many segments of the peer's use the part up: then the acknowledgement offers room again, and with a round
    // trip of 20 ms it counts for 60 ms, not for tcpReceivingFor as octets that came do.
    std::size_t used = 0;
    for(std::size_t count = 1; count <= 20 && used == 0; ++count) {
        auto const after = countsFor<Sizing>(Millis32{20}, count, peerSegment, 0, beside);
        if(after && *after != Traits::tcpReceivingFor) { used = count; }
    }
    if(used == 0) {
        check(false,
              "precondition: the peer's segments use up the part, and room is offered again");
        return;
    }

    struct Case {
        std::string               what;
        std::optional<Millis32>   measured;
        std::chrono::milliseconds expected;
    };

    static constexpr std::chrono::milliseconds tripled{60};
    std::vector<Case> const                    cases{
      {                      "a round trip of 20 ms: 3 R",  Millis32{20},                 tripled},
      {std::string{"a round trip of 5 ms: "} + shortestIs,   Millis32{5},                shortest},
      { "a round trip of 200 ms: tcpReceivingFor at most", Millis32{200}, Traits::tcpReceivingFor},
      {         "no round trip measured: tcpReceivingFor",  std::nullopt, Traits::tcpReceivingFor},
    };
    for(Case const& one : cases) {
        auto const after = countsFor<Sizing>(one.measured, used, peerSegment, 0, beside);
        check(after && *after == one.expected,
              one.what + " (" + std::to_string(after ? after->count() : -2) + " ms after "
                + std::to_string(used) + " segments)");
    }
}

// Less than a segment is left of what was offered, not nothing. The handshake's offer of two segments, 2920 octets, and
// two segments of 1000: a third does not fit, so none is in flight, and the offer counts as one of which nothing is
// left. Two of 200: more of them fit, and the claim is still the opening's.
void testALeftOverCountsByThePeersSegments() {
    std::printf("some of the offer is left\n");
    auto const none = countsFor<OnASmallRing>(Millis32{5}, 2, 1000);
    check(none && *none == 15ms,
          "a part of one segment, 920 octets of the offer left after segments of 1000, a round "
          "trip of 5 ms: 3 R ("
            + std::to_string(none ? none->count() : -2) + " ms)");
    auto const more = countsFor<OnASmallRing>(Millis32{5}, 2, 200);
    check(more && *more == Traits::tcpReceivingFor,
          "2520 octets left after segments of 200: no offer, and no segment's worth yet ("
            + std::to_string(more ? more->count() : -2) + " ms)");
    // Less than a full segment is left, and the next of the peer's fits it all the same.
    auto const fits = countsFor<OnASmallRing>(Millis32{5}, 6, 200, 2600);
    check(fits && *fits == Traits::tcpReceivingFor,
          "1400 of 2600 octets left after six segments of 200: no offer, the next one fits ("
            + std::to_string(fits ? fits->count() : -2) + " ms)");
}

// The first of two connections on the small ring sends messages of 100 octets, one every 50 ms.
void testOneThatLetsItsOffersStandHasNoPart() {
    std::printf("a connection that lets its offers stand\n");
    LossBoard<OnASmallRing> board;
    auto*                   c = board.accepted(true, false, peerSegment);
    if(c == nullptr) {
        check(false, "precondition: a connection");
        return;
    }
    c->rtt.reset();
    c->rtt.sample(Millis32{5});
    std::uint32_t sent    = 0;
    auto const    arrives = [&](std::size_t octets) {
        std::vector<std::byte> const payload(octets);
        auto                         arriving = segment(peerPort,
                                                        listening,
                                                        1001 + sent,
                                                        c->sndNxt.value(),
                                                        tcp_flag::ack,
                                                        65535,
                                                        payload);
        sent += static_cast<std::uint32_t>(octets);
        deliver(board.stack, arriving);
        std::array<std::byte, 2048> taken{};
        while(!c->receive(std::span<std::byte>{taken}).empty()) {}
        board.stack.tcp.service(FuzzClock::now());
    };
    auto const later = [&](std::chrono::milliseconds by) {
        FuzzClock::advance(by);
        board.stack.tcp.service(FuzzClock::now());
    };
    for(int message = 0; message < 10; ++message) {
        arrives(100);
        later(50ms);
    }
    check(c->ringTurn.idle(), "ten messages of 100 octets, one every 50 ms: it has no part");
    check(seqGt(c->rcvAdv, c->rcvNxt + 1459U), "and is offered a full segment all the same");
    arrives(peerSegment);
    check(c->ringTurn.idle(), "a full segment 50 ms after the offer: now and then");
    arrives(peerSegment);
    check(!c->ringTurn.idle(), "the next one at once: it uses its offers and has a part");
    later(Traits::tcpReceivingFor + 100ms);
    check(!c->ringTurn.idle(),
          "nothing for tcpReceivingFor and 100 ms: once, as one does that waits for its "
          "retransmission timer");
    arrives(peerSegment);
    check(!c->ringTurn.idle() && c->receivingUntil.set()
            && !c->receivingUntil.reached(FuzzClock::now()),
          "its segment after that: it has a part");
    later(Traits::tcpReceivingFor + 100ms);
    check(c->ringTurn.idle(), "nothing again: it has none");
}

// Beside an upload on a ring of two frames, one that sends small messages has a part of one segment, and a message
// leaves room in it for the next. The acknowledgement of a message is no new offer to it: it waits for none. With the
// age of its offer counted anew by each, one that sent 500 octets every 15 ms kept half the ring from the upload for
// good.
void testTheAcknowledgementOfAMessageIsNoOffer() {
    std::printf("messages that follow each other faster than an offer has to stand\n");
    for(auto const& [octets, every] :
        {
          std::pair{std::size_t{100},  3ms},
          std::pair{std::size_t{500}, 15ms}
    })
    {
        LossBoard<OnTwoFrames> board;
        auto* const            c      = board.accepted(true, false, peerSegment);
        auto* const            upload = acceptAnother(board);
        if(c == nullptr || upload == nullptr) {
            check(false, "precondition: two connections");
            return;
        }
        c->rtt.reset();
        c->rtt.sample(Millis32{5});
        std::array<std::uint32_t, 2> sent{};
        auto const sends = [&](std::size_t which, auto& connection, std::size_t size) {
            if(connection.rcvAdv - connection.rcvNxt < size) { return; }
            std::vector<std::byte> const payload(size);
            auto arriving = segment(static_cast<std::uint16_t>(peerPort + which),
                                    listening,
                                    1001 + sent[which],
                                    connection.sndNxt.value(),
                                    tcp_flag::ack,
                                    65535,
                                    payload);
            sent[which] += static_cast<std::uint32_t>(size);
            deliver(board.stack, arriving);
            std::array<std::byte, 2048> taken{};
            while(!connection.receive(std::span<std::byte>{taken}).empty()) {}
        };
        for(auto at = 0ms; at < 600ms; at += 1ms) {
            if(at % every == 0ms) { sends(0, *c, octets); }
            if(at % 3ms == 0ms) { sends(1, *upload, peerSegment); }
            board.stack.tcp.service(FuzzClock::now());
            FuzzClock::advance(1ms);
        }
        check(c->ringTurn.idle() && !upload->ringTurn.idle(),
              std::to_string(octets) + " octets every " + std::to_string(every.count())
                + " ms: no part (" + std::to_string(sent[0]) + " octets), the upload has one ("
                + std::to_string(sent[1]) + ")");
    }
}

// Alone on a ring of two frames, a pass that takes longer than what is left of its offer counts for: counted when the
// pass began, its next segment comes in the same pass after that has run out. Counted again with it, it had half the
// ring, and the window update that would offer the rest waits for two segments: a device whose passes took a few
// milliseconds offered a lone upload one segment at a time, 3.05 instead of 5.6 Mbit/s.
void testASlowPassCountsALoneOneOnce() {
    std::printf("a pass longer than its offer counts for\n");
    LossBoard<OnALinkRing> board;
    auto*                  c = board.accepted(true, false, peerSegment);
    if(c == nullptr) {
        check(false, "precondition: a connection");
        return;
    }
    c->rtt.reset();
    c->rtt.sample(Millis32{5});
    std::uint32_t sent    = 0;
    auto const    arrives = [&] {
        std::vector<std::byte> const payload(peerSegment);
        auto                         arriving = segment(peerPort,
                                                        listening,
                                                        1001 + sent,
                                                        c->sndNxt.value(),
                                                        tcp_flag::ack,
                                                        65535,
                                                        payload);
        sent += peerSegment;
        deliver(board.stack, arriving);
        std::array<std::byte, 2048> taken{};
        while(!c->receive(std::span<std::byte>{taken}).empty()) {}
    };
    arrives();
    board.stack.tcp.service(FuzzClock::now());
    FuzzClock::advance(20ms);   // 3 R are 15 ms
    arrives();
    board.stack.tcp.service(FuzzClock::now());
    check(c->rcvAdv - c->rcvNxt >= 2 * peerSegment,
          "alone, it is offered two segments (" + std::to_string(c->rcvAdv - c->rcvNxt) + ")");
}

// Four connections on a ring of two frames: turns among three of them.
struct OnARingForFour : NetFuzz::FuzzSizing {
    static constexpr TcpSizing tcp{.connections = 4,
                                   .listeners   = 2,
                                   .rxBytes     = 8192,
                                   .txBytes     = 1024,
                                   .oooBlocks   = 4,
                                   .linkRxBytes = 2 * 1448,
                                   .linkRxFills = readInTime};
};

// Passes of 6 ms, twice what an offer counts for after a handshake of 1 ms. A turn each for the first two leaves at the
// end of a pass, and the next one has read the ring before either can have answered: they are receivers yet, and the
// third has a turn like them. An offer looked a pass older than it was, both its stamp and its judge being the start of
// a pass, and the third, counted alone, was offered the whole ring beside the two segments on the wire.
void testAnOfferIsNotJudgedBeforeTheRingWasRead() {
    std::printf("passes longer than the round trip\n");
    LossBoard<OnARingForFour>                     board;
    std::array<decltype(acceptAnother(board)), 3> all{board.accepted(true, false, peerSegment),
                                                      acceptAnother(board),
                                                      acceptAnother(board, false, peerPort + 2)};
    if(std::ranges::contains(all, nullptr)) {
        check(false, "precondition: three connections");
        return;
    }
    for(auto* const each : all) {
        each->rtt.reset();
        each->rtt.sample(Millis32{1});
        each->rcvAdv = each->rcvNxt;   // waits for a turn
        each->receivingUntil.clear();
    }
    auto const offered = [&] {
        std::array<std::uint32_t, 3> octets{};
        std::ranges::transform(all, octets.begin(), [](auto const* each) {
            return each->rcvAdv - each->rcvNxt;
        });
        return octets;
    };
    auto const pass = [&] {
        FuzzClock::advance(6ms);
        board.stack.tcp.service(FuzzClock::now());
        return offered();
    };
    check(pass() == std::array<std::uint32_t, 3>{peerSegment, peerSegment, 0},
          "the first two are offered a segment each");
    check(pass() == std::array<std::uint32_t, 3>{peerSegment, peerSegment, peerSegment},
          "a pass on so is the third, no more (" + std::to_string(offered()[2]) + " octets)");
}

// The last pass offered each of two uploads a segment; the first sends no more octets after that, the second has used
// its own up. In every state that takes none (canReceive), and with its slot free, the first is no receiver, however
// young its offer: the second is offered the whole ring at once. It counted for one pass more, and an acknowledgement
// waited for a turn that did not come. One that has only closed its own side receives still, and so does another that
// took the slot before the next pass, whatever the one before had let stand.
void testOneThatReceivesNoMoreIsNoReceiver() {
    std::printf("an offer to one that receives no more\n");
    auto const offeredBeside = [](auto const& ending) -> std::uint32_t {
        LossBoard<OnARingForFour> board;
        auto* const               first  = board.accepted(true, false, peerSegment);
        auto* const               second = acceptAnother(board);
        if(first == nullptr || second == nullptr) { return 0; }
        for(auto* const each : {first, second}) {
            each->rtt.reset();
            each->rtt.sample(Millis32{1});
            each->rcvAdv = each->rcvNxt;   // waits for an offer
            each->receivingUntil.clear();
        }
        FuzzClock::advance(6ms);
        board.stack.tcp.service(FuzzClock::now());
        if(first->rcvAdv - first->rcvNxt != peerSegment
           || second->rcvAdv - second->rcvNxt != peerSegment)
        {
            return 0;
        }
        ending(board, *first);
        second->rcvAdv = second->rcvNxt;
        FuzzClock::advance(6ms);
        board.stack.tcp.service(FuzzClock::now());
        return second->rcvAdv - second->rcvNxt;
    };
    auto const verdict = [](char const* what, std::uint32_t segments, std::uint32_t offered) {
        check(offered == segments * peerSegment,
              std::string{"beside one "} + what + ": " + std::to_string(segments)
                + " of two segments (" + std::to_string(offered) + " octets)");
    };
    auto const sends = [](auto& board, auto const& connection, std::uint8_t flags) {
        std::vector<std::byte> const none;
        auto                         frame = segmentWithOptions(peerPort,
                                                                listening,
                                                                1001,
                                                                connection.sndNxt.value(),
                                                                flags,
                                                                65535,
                                                                none);
        deliver(board.stack, frame);
    };

    struct Case {
        char const*   what;
        TcpState      state;
        std::uint32_t segments;
    };

    for(auto const& each :
        {
          Case{"in ESTABLISHED", TcpState::established, 1},
          Case{ "in FIN-WAIT-1",    TcpState::finWait1, 1},
          Case{ "in FIN-WAIT-2",    TcpState::finWait2, 1},
          Case{ "in CLOSE-WAIT",   TcpState::closeWait, 2},
          Case{    "in CLOSING",     TcpState::closing, 2},
          Case{   "in LAST-ACK",     TcpState::lastAck, 2},
          Case{  "in TIME-WAIT",    TcpState::timeWait, 2}
    })
    {
        verdict(each.what, each.segments, offeredBeside([&](auto&, auto& connection) {
                    connection.state = each.state;
                }));
    }
    verdict("whose peer sent its FIN", 2, offeredBeside([&](auto& board, auto& connection) {
                sends(board, connection, tcp_flag::ack | tcp_flag::fin);
                check(connection.state == TcpState::closeWait, "precondition: the FIN was taken");
            }));
    verdict("whose peer reset it", 2, offeredBeside([&](auto& board, auto& connection) {
                sends(board, connection, tcp_flag::ack | tcp_flag::rst);
                check(connection.state == TcpState::closed, "precondition: the reset was taken");
            }));
    verdict("in the slot of one that let its offers stand",
            1,
            offeredBeside([&](auto& board, auto& connection) {
                connection.ringTurn.stood = 2;
                sends(board, connection, tcp_flag::ack | tcp_flag::rst);
                check(acceptAnother(board, false, peerPort + 2) == &connection,
                      "precondition: another took the slot");
            }));
}

// It has sent messages of 100 octets, has 500 left of its offer, and three others take turns on the ring of two frames.
// Its sender may wait with a full segment now, which does not fit those 500, and nothing it sends would tell: once its
// offer has stood it is told of a segment beside the turns.
void testOneWithARestIsToldBesideTurns() {
    std::printf("a rest of 500 octets beside three that take turns\n");
    LossBoard<OnARingForFour> board;
    auto* const               c = board.accepted(true, false, peerSegment);
    for(std::uint16_t port = peerPort + 1; port <= peerPort + 3; ++port) {
        auto* const other = acceptAnother(board, false, port);
        if(c == nullptr || other == nullptr) {
            check(false, "precondition: four connections");
            return;
        }
        other->receivingUntil = FuzzClock::now() + 1h;
        other->rcvAdv         = other->rcvNxt;   // waits for a turn
    }
    c->rtt.reset();
    c->rtt.sample(Millis32{5});
    std::vector<std::byte> const payload(100);
    auto                         arriving
      = segment(peerPort, listening, 1001, c->sndNxt.value(), tcp_flag::ack, 65535, payload);
    deliver(board.stack, arriving);
    std::array<std::byte, 100> taken{};
    (void)c->receive(std::span<std::byte>{taken});
    c->rcvAdv                = c->rcvNxt + 500U;
    std::uint32_t const edge = c->rcvAdv.value();
    board.stack.tcp.service(FuzzClock::now());
    check(c->rcvAdv.value() == edge && c->rcvAdv - c->rcvNxt == 500,
          "its messages fit the 500 octets left: no turn is spent on it");
    std::chrono::milliseconds waited{0};
    while(c->rcvAdv.value() == edge && waited < 1s) {
        FuzzClock::advance(10ms);
        waited += 10ms;
        board.stack.tcp.service(FuzzClock::now());
    }
    check(c->rcvAdv - c->rcvNxt >= peerSegment && waited <= Traits::tcpDelayedAck + 20ms,
          "it is told of a segment (" + std::to_string(c->rcvAdv - c->rcvNxt) + " octets after "
            + std::to_string(waited.count()) + " ms)");
}

struct OnSixFrames : NetFuzz::FuzzSizing {
    static constexpr TcpSizing tcp{.connections = 7,
                                   .listeners   = 2,
                                   .rxBytes     = 16384,
                                   .txBytes     = 1024,
                                   .oooBlocks   = 4,
                                   .linkRxBytes = 6 * 1448};
};

// All of its connections wait for a turn, more than the ring has frames. A turn is a full segment: a peer of smaller
// ones fills two frames with it, 1228 octets and 232, and a ring that holds frames is promised no more of them than it
// has. Counted as one, the turns of a pass filled eight frames of a ring of six.
template<typename Sizing>
void testATurnHoldsTheFramesItsPeerFills(std::size_t frames) {
    for(std::size_t const octets : {std::size_t{1228}, std::size_t{peerSegment}}) {
        LossBoard<Sizing>                                                   board;
        std::array<decltype(acceptAnother(board)), Sizing::tcp.connections> all{};
        for(std::size_t i = 0; i < all.size(); ++i) {
            auto const port = static_cast<std::uint16_t>(peerPort + i);
            all[i]          = i == 0 ? board.accepted(true, false, peerSegment)
                                     : acceptAnother(board, false, port);
            if(all[i] == nullptr) {
                check(false, "precondition: all connections");
                return;
            }
            std::vector<std::byte> const payload(octets);
            auto                         arriving = segment(port,
                                                            listening,
                                                            1001,
                                                            all[i]->sndNxt.value(),
                                                            tcp_flag::ack,
                                                            65535,
                                                            payload);
            deliver(board.stack, arriving);
            std::array<std::byte, 2048> taken{};
            (void)all[i]->receive(std::span<std::byte>{taken});
        }
        for(auto* const each : all) {
            each->receivingUntil = FuzzClock::now() + 1h;
            each->rcvAdv         = each->rcvNxt;   // waits for a turn
        }
        board.stack.tcp.service(FuzzClock::now());
        auto const turns  = static_cast<std::size_t>(std::ranges::count_if(all, [](auto* each) {
            return each->rcvAdv - each->rcvNxt >= peerSegment;
        }));
        auto const filled = turns * ((peerSegment + octets - 1) / octets);
        auto const usable = frames - std::min<std::size_t>(2, frames - 2);
        check(filled == usable,
              std::to_string(frames) + " frames, segments of " + std::to_string(octets) + ": "
                + std::to_string(turns) + " turns, which fill " + std::to_string(filled) + " ("
                + std::to_string(usable) + ")");
    }
}

// It has 2796 octets left of an offer of two segments, and six others take turns on the ring of six frames, two of them
// kept. Of full segments those hold two frames: two turns fit. Of messages of 100 octets they would fill 28, and no
// turn fitted for as long as it sent: one does beside the rest of an offer, whatever that is.
void testARestLeavesRoomForATurn() {
    std::printf("what a rest of two segments holds of six frames\n");
    constexpr std::array<std::pair<std::size_t, int>, 2> rests{
      {{100, 1}, {peerSegment, 2}}
    };
    for(auto const& [octets, turns] : rests) {
        LossBoard<OnSixFrames>                        board;
        auto* const                                   c = board.accepted(true, false, peerSegment);
        std::array<decltype(acceptAnother(board)), 6> others{};
        for(std::size_t i = 0; i < others.size(); ++i) {
            others[i] = acceptAnother(board, false, static_cast<std::uint16_t>(peerPort + 1 + i));
            if(c == nullptr || others[i] == nullptr) {
                check(false, "precondition: seven connections");
                return;
            }
            others[i]->receivingUntil = FuzzClock::now() + 1h;
            others[i]->rcvAdv         = others[i]->rcvNxt;   // waits for a turn
        }
        std::vector<std::byte> const payload(octets);
        auto                         arriving
          = segment(peerPort, listening, 1001, c->sndNxt.value(), tcp_flag::ack, 65535, payload);
        deliver(board.stack, arriving);
        std::array<std::byte, 2048> taken{};
        (void)c->receive(std::span<std::byte>{taken});
        c->rcvAdv = c->rcvNxt + 2U * peerSegment;
        board.stack.tcp.service(FuzzClock::now());
        auto const given = std::ranges::count_if(others, [](auto const* other) {
            return other->rcvAdv - other->rcvNxt >= peerSegment;
        });
        check(given == turns,
              "it sends " + std::to_string(octets) + " octets at a time: " + std::to_string(given)
                + " of the others have a turn");
    }
}

// A queue left unread with 1352 octets of room, less than a segment, that has no part: an acknowledgement right after
// its last offer keeps them back, one tcpReceivingFor later offers them.
void testTheRestOfAnUnreadQueueIsOfferedLater() {
    std::printf("an unread queue with room for less than a segment\n");
    for(auto const& [after, offered] :
        {
          std::pair{                          0ms,            0U},
          std::pair{Traits::tcpReceivingFor + 1ms, 8192U - 6840U}
    })
    {
        LossBoard<OnALinkRing> board;
        auto* const            c = board.accepted(true, false, peerSegment);
        if(c == nullptr) {
            check(false, "precondition: a connection");
            return;
        }
        std::vector<std::byte> const unread(6840);
        (void)c->rx.push_back(std::span<std::byte const>{unread});
        c->rcvAdv             = c->rcvNxt;
        c->lastAdvWnd         = 0;
        c->ringTurn.offeredAt = FuzzClock::now();
        c->receivingUntil.clear();
        FuzzClock::advance(after);
        board.stack.tcp.service(FuzzClock::now());
        auto probe
          = segment(peerPort, listening, 1000, c->sndNxt.value(), tcp_flag::ack, 65535, {});
        deliver(board.stack, probe);
        board.stack.tcp.service(FuzzClock::now());
        check(c->rcvAdv - c->rcvNxt == offered,
              "a probe " + std::to_string(after.count()) + " ms after its last offer is offered "
                + std::to_string(c->rcvAdv - c->rcvNxt) + " octets (" + std::to_string(offered)
                + ")");
    }
}

struct OnFiveFrames : NetFuzz::FuzzSizing {
    static constexpr TcpSizing tcp{.connections = 5,
                                   .listeners   = 2,
                                   .rxBytes     = 8192,
                                   .txBytes     = 1024,
                                   .oooBlocks   = 4,
                                   .linkRxBytes = 5 * 1448};
};

// Those that let their offers stand sent a full segment each just now: the other has the ring less a frame for each,
// two at least (ringForReceivers), and all but one once nothing has come for tcpReceivingFor. What is kept free is a
// frame, not the 1460 octets a segment without timestamps carries: counted by those, one such message left one receiver
// 6 frames of a ring of eight instead of 7, and 8 of a ring of ten instead of 9. Five frames here: of four, two
// messages leave the two that are never taken away, counted either way. Four messages leave those two of five; it takes
// seven on a ring of eight and nine on a ring of ten.
void testAMessageIsKeptFreeForAWhile(std::size_t senders,
                                     std::size_t left) {
    std::printf("a ring of five frames beside %zu that send now and then\n", senders);
    LossBoard<OnFiveFrames>                     board;
    auto* const                                 other = board.accepted(true, false, peerSegment);
    std::vector<decltype(acceptAnother(board))> quiet;
    quiet.reserve(senders);
    for(std::size_t i = 0; i < senders; ++i) {
        quiet.push_back(acceptAnother(board, false, static_cast<std::uint16_t>(peerPort + 1 + i)));
    }
    if(other == nullptr || std::ranges::contains(quiet, nullptr)) {
        check(false, "precondition: the connections");
        return;
    }
    for(auto* const one : quiet) {
        one->ringTurn.stood   = 2;
        one->ringTurn.largest = peerSegment;
        one->receivingUntil   = FuzzClock::now() + Traits::tcpReceivingFor;
    }
    auto const offered = [&] {
        other->receivingUntil = FuzzClock::now() + 1h;
        other->rcvAdv         = other->rcvNxt;
        other->lastAdvWnd     = 0;
        board.stack.tcp.service(FuzzClock::now());
        return static_cast<std::size_t>(other->rcvAdv - other->rcvNxt);
    };
    std::size_t const beside = offered();
    FuzzClock::advance(Traits::tcpReceivingFor + 1ms);
    std::size_t const alone = offered();
    check(std::ranges::all_of(quiet, [](auto const* one) { return one->ringTurn.idle(); })
            && beside == left * peerSegment && alone == std::size_t{4} * peerSegment,
          std::to_string(left) + " frames for the other, four after tcpReceivingFor ("
            + std::to_string(beside) + ", then " + std::to_string(alone) + " octets offered)");
}

// Connections that let their offers stand, acknowledged for a message each, and one of them again when the others have
// been quiet for longer than tcpReceivingFor: together they are offered no more than the ring's frames, each a segment.
template<typename Sizing>
void testQuietOnesShareTheRing() {
    constexpr std::size_t ringFrames = Sizing::tcp.linkRxBytes / 1448;
    std::printf("connections that let their offers stand on a ring of %zu frames\n", ringFrames);
    for(std::size_t const count : {std::size_t{1}, std::size_t{2}, ringFrames}) {
        LossBoard<Sizing>                           board;
        std::vector<decltype(acceptAnother(board))> quiet;
        for(std::size_t i = 0; i < count; ++i) {
            quiet.push_back(
              acceptAnother(board, false, static_cast<std::uint16_t>(peerPort + 1 + i)));
            if(quiet.back() == nullptr) {
                check(false, "precondition: a connection");
                return;
            }
            quiet.back()->ringTurn.stood = 2;
            quiet.back()->rcvAdv         = quiet.back()->rcvNxt + peerSegment;
        }
        auto const sends = [&](auto* c) {
            std::vector<std::byte> const message(100);
            auto                         arriving = segment(c->remotePort,
                                                            listening,
                                                            c->rcvNxt.value(),
                                                            c->sndNxt.value(),
                                                            tcp_flag::ack,
                                                            65535,
                                                            message);
            deliver(board.stack, arriving);
            std::array<std::byte, 1024> taken{};
            (void)c->receive(taken);
        };
        auto const offered = [&](std::string const& after) {
            FuzzClock::advance(Traits::tcpDelayedAck + 1ms);
            board.stack.tcp.service(FuzzClock::now());
            std::size_t frames = 0;
            std::size_t least  = 0xffff;
            for(auto const* const c : quiet) {
                std::size_t const octets = c->rcvAdv - c->rcvNxt;
                least                    = std::min(least, octets);
                frames += (octets + peerSegment - 1) / peerSegment;
            }
            check(frames <= ringFrames && least >= peerSegment - 100,
                  std::to_string(count) + " of them, " + after + ": " + std::to_string(frames)
                    + " frames, " + std::to_string(least) + " octets at least");
        };
        std::ranges::for_each(quiet, sends);
        offered("a message each");
        FuzzClock::advance(Traits::tcpReceivingFor + 1ms);
        board.stack.tcp.service(FuzzClock::now());
        sends(quiet.front());
        offered("then one again");
    }
}

// A part of one segment, all of it used up, on a ring of three: the floor stands there too.
void testALargerRingKeepsTheFloor() {
    std::printf("a part of one segment on a ring of three\n");
    auto const after = countsFor<OnARingOfThree>(Millis32{5}, 1, peerSegment, peerSegment, true);
    check(after && *after == Traits::tcpDelayedAck,
          "all that was offered has come, a round trip of 5 ms: tcpDelayedAck at least ("
            + std::to_string(after ? after->count() : -2) + " ms)");
}

// Two connections that receive on the small ring take turns, and the first has used up what its handshake offered, two
// segments: they are not acknowledged at once, the next turn's window update would take that along. The second keeps
// a turn's segment, and beside that the ring has no room for another.
template<typename Sizing>
struct HeldForATurn {
    using Board = LossBoard<Sizing>;
    using Conn  = decltype(std::declval<Board&>().accepted());

    Board         board{};
    Conn          first{board.accepted(true, false, peerSegment)};
    Conn          second{acceptAnother(board)};
    std::uint32_t sentByFirst{0};
    bool          held{false};

    HeldForATurn() {
        if(first == nullptr || second == nullptr) { return; }
        second->rcvAdv = second->rcvNxt + peerSegment;
        board.stack.tcp.service(FuzzClock::now());
        fromFirst();
        fromFirst();
        held = first->ackDueAt.set() && first->rcvAdv == first->rcvNxt;
    }

    void fromFirst() {
        std::vector<std::byte> const payload(peerSegment);
        auto                         arriving = segment(peerPort,
                                                        listening,
                                                        1001 + sentByFirst,
                                                        first->sndNxt.value(),
                                                        tcp_flag::ack,
                                                        65535,
                                                        payload);
        sentByFirst += peerSegment;
        deliver(board.stack, arriving);
    }

    // The acknowledgements a service pass sends.
    std::size_t bareAfterAPass() {
        board.sent.clear();
        board.stack.tcp.service(FuzzClock::now());
        std::size_t bare = 0;
        for(auto const& one : board.sent) { bare += one.payload == 0 ? 1U : 0U; }
        return bare;
    }
};

// Then the second counts no more, the first is offered the part of a lone receiver, and no turn comes: the
// acknowledgement goes with the next service pass.
void testAnAcknowledgementHeldForATurnThatDoesNotCome() {
    std::printf("an acknowledgement held for a turn that does not come\n");
    HeldForATurn<OnASmallRing> on;
    check(on.held, "precondition: two connections, the part used up and the acknowledgement held");
    if(!on.held) { return; }
    check(on.bareAfterAPass() == 0 && on.first->ackDueAt.set(),
          "while they take turns the acknowledgement waits for the next one");
    on.second->receivingUntil.clear();
    check(on.bareAfterAPass() == 1 && !on.first->ackDueAt.set(),
          "the other no longer receives: the acknowledgement goes with the next pass, not after "
          "tcpDelayedAck");
    // The application reads nothing: less than a segment of room at the end, and nothing owed.
    for(int count = 0; count < 3; ++count) {
        on.fromFirst();
        (void)on.bareAfterAPass();
    }
    check(on.first->rx.freeSpace() < peerSegment && !on.first->ackDueAt.set()
            && on.bareAfterAPass() == 0,
          "no room for a segment more and nothing owed: no acknowledgement");
}

// A connection that used up its offer waits for the next one, also when its queue is empty and the arena has no
// segment's room for it: it sends as soon as it may, and counts as a receiver (Tcp::hasPart) - the other is offered
// its even part of the ring, one segment, and not both. With octets the application left unread in it, what the room
// waits for is the application, for as long as that takes: it does not count.
void testAnEmptyQueueShortOfRoomCounts() {
    std::printf("a connection that waits for the arena's room\n");
    LossBoard<OnALinkRingAndAnArena> board;
    auto*                            other   = board.accepted(true, false, peerSegment);
    auto*                            waiting = acceptAnother(board);
    if(other == nullptr || waiting == nullptr) {
        check(false, "precondition: two connections");
        return;
    }
    // Both have used up what they were offered, and nothing came for longer than tcpReceivingFor.
    auto const offeredToTheOther = [&] {
        for(auto* connection : {other, waiting}) {
            connection->rcvAdv     = connection->rcvNxt;
            connection->lastAdvWnd = 0;
            connection->receivingUntil.clear();
        }
        board.stack.tcp.service(FuzzClock::now());
        return static_cast<std::size_t>(other->rcvAdv - other->rcvNxt);
    };
    check(waiting->rx.empty() && waiting->rx.freeSpace() < peerSegment
            && other->rx.freeSpace() >= std::size_t{2} * peerSegment,
          "precondition: an empty queue without a segment's room, the other's with room for two ("
            + std::to_string(waiting->rx.freeSpace()) + " and "
            + std::to_string(other->rx.freeSpace()) + " octets)");
    std::size_t const beside = offeredToTheOther();
    check(beside == peerSegment,
          "it counts: the other is offered one of the ring's two segments ("
            + std::to_string(beside) + " octets)");
    std::vector<std::byte> const unread(100);
    (void)waiting->rx.push_back(std::span<std::byte const>{unread});
    std::size_t const alone = offeredToTheOther();
    check(alone == std::size_t{2} * peerSegment,
          "control: with octets unread it does not, the other is offered both ("
            + std::to_string(alone) + " octets)");
}

// Room was offered to it again while it waited for a turn, its window shut. Then another connection's ring took the
// arena's blocks, and its application had left octets unread: it counts for as long as that offer does and no longer,
// what it waits for is its application (Tcp::countReceivers).
void testAnOfferWhoseRoomIsGoneRunsOut() {
    std::printf("an offer whose room another connection took\n");
    LossBoard<OnThreeFramesAndAnArena> board;
    auto*                              other   = board.accepted(true, false, peerSegment);
    auto*                              waiting = acceptAnother(board);
    if(other == nullptr || waiting == nullptr) {
        check(false, "precondition: two connections");
        return;
    }
    for(auto* one : {other, waiting}) {
        one->ringTurn         = {};
        one->ringTurn.largest = peerSegment;   // neither has a first flight on its way
    }
    // All the room it has: a rest would be told, and an offer of less than a segment does not count (offeredAgain).
    std::vector<std::byte> const unread(waiting->rx.freeSpace());
    (void)waiting->rx.push_back(std::span<std::byte const>{unread});
    check(waiting->rx.freeSpace() == 0 && other->rx.freeSpace() >= std::size_t{2} * peerSegment,
          "precondition: octets unread and no room, the other's with room for two");
    waiting->rcvAdv              = waiting->rcvNxt;
    waiting->lastAdvWnd          = 0;
    waiting->ringTurn.offeredAt  = FuzzClock::now();
    waiting->receivingUntil      = FuzzClock::now() + 60ms;
    auto const offeredToTheOther = [&] {
        other->rcvAdv     = other->rcvNxt;
        other->lastAdvWnd = 0;
        board.stack.tcp.service(FuzzClock::now());
        return static_cast<std::size_t>(other->rcvAdv - other->rcvNxt);
    };
    std::size_t const beside = offeredToTheOther();
    check(beside == peerSegment,
          "its offer counts: the other is offered one segment (" + std::to_string(beside)
            + " octets)");
    // The first pass after that has not read yet what may have come for it, the second has (countReceivers).
    FuzzClock::advance(61ms);
    board.stack.tcp.service(FuzzClock::now());
    FuzzClock::advance(1ms);
    std::size_t const alone = offeredToTheOther();
    check(!waiting->ringTurn.counted && alone >= std::size_t{2} * peerSegment,
          "it has run out: the other is offered two (" + std::to_string(alone) + " octets)");
}

// The driver refuses it: it is owed from then on and due (Tcp::stillOwed), and the timer tries it, once a pass - not
// the rule for the held one after the timer, a second time in the same pass and counted as a window update.
void testARefusedOneIsTriedOnceAPass() {
    std::printf("an acknowledgement held for a turn that does not come, refused by the driver\n");
    HeldForATurn<OnASmallRingRefusing> on;
    check(on.held, "precondition: two connections, the part used up and the acknowledgement held");
    if(!on.held) { return; }
    on.second->receivingUntil.clear();
    auto& injector = FaultInjectorT<true>::instance();
    injector.arm(FaultKind::stageOverflow, 100);
    for(int pass = 1; pass <= 3; ++pass) {
        std::uint32_t const refused = on.board.stats().tcpSegmentsRefused;
        std::uint32_t const updates = on.board.stats().tcpWindowUpdatesSent;
        std::size_t const   bare    = on.bareAfterAPass();
        check(bare == 0 && on.board.stats().tcpSegmentsRefused - refused == 1
                && on.board.stats().tcpWindowUpdatesSent - updates == (pass == 1 ? 1U : 0U)
                && on.first->ackDueAt.set(),
              "pass " + std::to_string(pass) + ": tried once and still owed ("
                + std::to_string(on.board.stats().tcpSegmentsRefused - refused) + " refused, "
                + std::to_string(on.board.stats().tcpWindowUpdatesSent - updates)
                + " counted as window updates)");
    }
    injector.disarm();
    check(on.bareAfterAPass() == 1 && !on.first->ackDueAt.set(),
          "the driver takes frames again: it goes with the next pass, once");
}

// A lone connection whose `offered` octets of room take one full segment of the peer's, after `answer` octets of its
// own: how many acknowledgements each of the next two service passes sends. Nothing when there is no connection.
template<typename Sizing>
[[nodiscard]] std::optional<std::array<std::size_t,
                                       2>>
acknowledgedByPass(std::size_t offered,
                   std::size_t answer) {
    LossBoard<Sizing> board;
    auto*             c = board.accepted(true, false, peerSegment);
    if(c == nullptr) { return std::nullopt; }
    std::vector<std::byte> const said(answer);
    if(answer != 0 && c->send(std::span<std::byte const>{said}) != answer) { return std::nullopt; }
    board.stack.tcp.service(FuzzClock::now());
    c->rcvAdv = c->rcvNxt + static_cast<std::uint32_t>(offered);
    std::vector<std::byte> const payload(peerSegment);
    auto                         arriving
      = segment(peerPort, listening, 1001, c->sndNxt.value(), tcp_flag::ack, 65535, payload);
    board.sent.clear();
    deliver(board.stack, arriving);
    if(!board.sent.empty() || !c->ackDueAt.set()) { return std::nullopt; }
    std::array<std::size_t, 2> passes{};
    for(auto& bare : passes) {
        board.sent.clear();
        board.stack.tcp.service(FuzzClock::now());
        for(auto const& one : board.sent) { bare += one.payload == 0 ? 1U : 0U; }
    }
    return passes;
}

// What the held one is not: an acknowledgement the peer does not wait for, with room left for a full segment (SHLD-18,
// it is delayed), and one held for the application's answer, which goes with that or after the application's turn.
void testOnlyTheOneHeldForATurnGoes() {
    std::printf("an acknowledgement held for something else\n");
    auto const roomLeft = acknowledgedByPass<OnARingOfThree>(std::size_t{2} * peerSegment, 0);
    check(roomLeft && *roomLeft == std::array<std::size_t, 2>{0, 0},
          "one segment of two offered has come: its acknowledgement is delayed");
    auto const answers = acknowledgedByPass<OnARingOfThree>(peerSegment, 10);
    check(answers && *answers == std::array<std::size_t, 2>{0, 1},
          "the part is used up on a connection that answers: it waits for the application's turn");
}

// Who receives beside the connection under test: nobody, one that answers too, or one that only takes, an upload.
enum class Company : std::uint8_t { nobody, answers, takes };

// What a pair of the peer's full segments draws on a ring of `Sizing`: acknowledgements without octets as they come,
// and in each of the two service passes behind them; whether octets of ours left in the second.
struct Drawn {
    std::size_t                atOnce{};
    std::array<std::size_t, 2> bare{};
    bool                       answered{};

    friend bool operator==(Drawn const&,
                           Drawn const&) = default;
};

template<typename Sizing = OnARingOfFour>
struct Pairs {
    LossBoard<Sizing>          board;
    decltype(board.accepted()) c     = board.accepted(true, false, peerSegment);
    decltype(board.accepted()) other = nullptr;
    std::vector<std::byte>     read  = std::vector<std::byte>(std::size_t{2} * peerSegment);
    static constexpr std::array<std::byte, 1000> octets{};

    explicit Pairs(Company beside = Company::answers) {
        if(beside == Company::nobody) { return; }
        other = acceptAnother(board);
        if(other == nullptr) { return; }
        other->receivingUntil = FuzzClock::now() + 1h;
        if(beside == Company::answers) { says(other); }
    }

    // Octets of ours, before the pair, and the peer's acknowledgement: a greeting, or the answer to what came before.
    // A pass counts who answers before it sends, so the next one is the first to know of it.
    void says(decltype(board.accepted()) one) {
        (void)one->send(std::span{octets}.first(10));
        board.stack.tcp.service(FuzzClock::now());
        FuzzClock::advance(1ms);
        auto heard = segment(one->remotePort,
                             listening,
                             asPeerCounts(one->rcvNxt),
                             one->sndNxt.value(),
                             tcp_flag::ack,
                             65535,
                             {});
        deliver(board.stack, heard);
        board.stack.tcp.service(FuzzClock::now());
    }

    void says() { says(c); }

    void comes(std::size_t size) { comes(size, c); }

    void comes(std::size_t                size,
               decltype(board.accepted()) one) {
        if(one == nullptr) { return; }
        std::vector<std::byte> const payload(size);
        auto                         arriving = segment(one->remotePort,
                                                        listening,
                                                        asPeerCounts(one->rcvNxt),
                                                        one->sndNxt.value(),
                                                        tcp_flag::ack,
                                                        65535,
                                                        payload);
        deliver(board.stack, arriving);
    }

    [[nodiscard]] std::size_t bareSince() {
        auto const bare
          = std::ranges::count_if(board.sent, [](auto const& one) { return one.payload == 0; });
        board.sent.clear();
        return static_cast<std::size_t>(bare);
    }

    // The pair into an offer of `offered` octets, the clock standing still. The application has its turn between the
    // two passes: it reads and sends `answer` octets; `more` of the peer's come behind that, or `then` happens.
    [[nodiscard]] Drawn drawn(
      std::size_t                  offered,
      std::size_t                  answer = 0,
      std::size_t                  more   = 0,
      std::function<void()> const& then   = [] {}) {
        Drawn result;
        c->rcvAdv = c->rcvNxt + static_cast<std::uint32_t>(offered);
        board.sent.clear();
        comes(peerSegment);
        comes(peerSegment);
        result.atOnce = bareSince();
        board.stack.tcp.service(FuzzClock::now());
        result.bare[0] = bareSince();
        (void)c->receive(std::span<std::byte>{read});
        if(answer != 0) { (void)c->send(std::span{octets}.first(answer)); }
        if(more != 0) { comes(more); }
        then();
        board.stack.tcp.service(FuzzClock::now());
        result.answered
          = std::ranges::any_of(board.sent, [](auto const& one) { return one.payload != 0; });
        result.bare[1] = bareSince();
        return result;
    }
};

// "At least every second full-sized segment" is acknowledged (RFC 9293 section 3.8.6.3, SHLD-19), as it comes - but for
// the one that uses up the part of a connection that answers, beside others that receive and all answer: the answer
// takes its acknowledgement along, in the pass behind the application's turn, or it goes then without one, and the
// next pair's does not wait again.
void testThePartsSecondSegmentWaitsForTheAnswer() {
    std::printf("two full segments use up a part of two\n");
    constexpr std::size_t two  = std::size_t{2} * peerSegment;
    auto const            told = [](Drawn const& drawn) {
        return " (" + std::to_string(drawn.atOnce) + " as they came, "
             + std::to_string(drawn.bare[0]) + " and " + std::to_string(drawn.bare[1])
             + " in the passes)";
    };
    Drawn const atOnce{.atOnce = 1};
    Drawn const withTheAnswer{.answered = true};
    Drawn const afterTheTurn{
      .bare = {0, 1}
    };
    {
        Pairs<> echo;
        if(echo.c == nullptr) {
            check(false, "precondition: a connection");
            return;
        }
        echo.says();
        for(int pair = 1; pair <= 3; ++pair) {
            Drawn const drawn = echo.drawn(two, 1000);
            check(drawn == withTheAnswer,
                  "pair " + std::to_string(pair)
                    + ", the application answers: no acknowledgement of its own" + told(drawn));
        }
    }
    {
        Pairs<> request;
        request.says();
        Drawn const first = request.drawn(two);
        check(first == afterTheTurn,
              "no answer yet: it goes behind the application's turn" + told(first));
        Drawn const second = request.drawn(two);
        check(second == atOnce, "the next pair of the same request: at once" + told(second));
        Drawn const last = request.drawn(two, 1000);
        check(last.atOnce == 1, "and the last" + told(last));
        Drawn const next = request.drawn(two);
        check(next == afterTheTurn, "answered, the next request's first waits again" + told(next));
    }
    {
        Pairs<> small;
        small.says();
        Drawn const drawn = small.drawn(two + 100, 0, 10);
        check(drawn == afterTheTurn, "small ones into the rest do not put it off" + told(drawn));
    }
    {
        Pairs<> roomy;
        roomy.says();
        Drawn const drawn = roomy.drawn(two + peerSegment, 1000);
        check(drawn.atOnce == 1,
              "room for a third is left: at once, whoever answers" + told(drawn));
    }
    {
        Pairs<> alone{Company::nobody};
        alone.says();
        Drawn const drawn = alone.drawn(two, 1000);
        check(drawn.atOnce == 1, "nobody else receives: at once, whoever answers" + told(drawn));
    }
    {
        Pairs<OnTwoFrames> all;
        all.says();
        Drawn const drawn = all.drawn(two, 1000);
        check(drawn.atOnce == 1,
              "a ring of two frames, offered whole before another came: at once" + told(drawn));
    }
    {
        Pairs<>     upload;
        Drawn const drawn = upload.drawn(two);
        check(drawn == atOnce, "nothing was ever sent on it: at once" + told(drawn));
    }
    {
        Pairs<> echo{Company::takes};
        echo.says();
        Drawn const drawn = echo.drawn(two, 1000);
        check(drawn.atOnce == 1, "beside one that only takes: at once" + told(drawn));
    }
    {
        Pairs<> echo;
        FuzzClock::advance(Traits::tcpDelayedAck + 1ms);
        echo.says();
        Drawn const drawn = echo.drawn(two, 1000);
        check(drawn.atOnce == 1,
              "beside one that answered longer ago than an acknowledgement may wait: at once"
                + told(drawn));
    }
    {
        Pairs<> echo;
        echo.says();
        Drawn const drawn
          = echo.drawn(two, 0, 0, [] { FuzzClock::advance(Traits::tcpDelayedAck + 1ms); });
        check(drawn == afterTheTurn,
              "the other falls silent while it waits: it goes in the same pass" + told(drawn));
    }
    {
        Pairs<OnSixFrames> echo;
        echo.says();
        auto* const upload = acceptAnother(echo.board, false, peerPort + 2);
        echo.comes(peerSegment, upload);
        Drawn const drawn = echo.drawn(two, 1000);
        check(upload != nullptr && drawn.atOnce == 1,
              "beside an upload that began since the pass counted: at once" + told(drawn));
    }
    {
        Pairs<OnSixFrames> echo;
        echo.says();
        bool        joined = false;
        Drawn const drawn  = echo.drawn(two, 0, 0, [&] {
            auto* const upload = acceptAnother(echo.board, false, peerPort + 2);
            joined             = upload != nullptr;
            if(joined) { upload->receivingUntil = FuzzClock::now() + 1h; }
        });
        check(joined && drawn.atOnce == 0 && drawn.bare[0] == 0 && drawn.bare[1] >= 1
                && echo.c->ackAfterPasses == 0,
              "an upload joins while it waits: it goes in the same pass" + told(drawn));
        Drawn const next = echo.drawn(two, 1000);
        check(next.atOnce == 1, "and the next pair's at once" + told(next));
    }
}

// Full segments that `kinds` of peers move in 40 passes over a ring of two frames, each peer sending all it was offered
// before the pass and its application reading at once; true: a peer with timestamps, its segments 1448 octets, false:
// one without, 1460. Their octets come `late` after the pass. Nothing when a connection is missing.
[[nodiscard]] std::vector<std::size_t> movedOnTwoFrames(std::vector<bool> const&  kinds,
                                                        std::chrono::milliseconds late = 0ms) {
    LossBoard<OnTwoFrames> board;
    using Conn = decltype(board.accepted());

    struct Sender {
        Conn        conn{};
        bool        stamped{};
        std::size_t segments{0};
    };

    std::vector<Sender> senders;
    senders.reserve(kinds.size());
    for(bool const stamped : kinds) {
        senders.push_back({.conn    = senders.empty() ? board.accepted(true, stamped, peerSegment)
                                                      : acceptAnother(board, stamped),
                           .stamped = stamped});
        if(senders.back().conn == nullptr) { return {}; }
    }
    std::vector<std::byte> read(8192);
    for(int pass = 0; pass < 40; ++pass) {
        FuzzClock::advance(late);
        for(std::size_t i = 0; i < senders.size(); ++i) {
            Sender&                      sender = senders[i];
            std::vector<std::byte> const payload(sender.stamped ? peerSegment - 12U : peerSegment);
            auto const                   size = static_cast<std::uint32_t>(payload.size());
            Seq const                    edge = sender.conn->rcvAdv;
            while(seqGeq(edge, sender.conn->rcvNxt + size)) {
                std::vector<std::byte> options;
                if(sender.stamped) { board.stamp(options); }
                auto arriving = segmentWithOptions(static_cast<std::uint16_t>(peerPort + i),
                                                   listening,
                                                   asPeerCounts(sender.conn->rcvNxt),
                                                   sender.conn->sndNxt.value(),
                                                   tcp_flag::ack,
                                                   65535,
                                                   options,
                                                   payload);
                deliver(board.stack, arriving);
                ++sender.segments;
                (void)sender.conn->receive(std::span<std::byte>{read});
            }
        }
        FuzzClock::advance(10ms);
        board.stack.tcp.service(FuzzClock::now());
    }
    std::vector<std::size_t> moved;
    moved.reserve(senders.size());
    for(Sender const& sender : senders) { moved.push_back(sender.segments); }
    return moved;
}

// A frame of the ring holds a full segment, of 1448 octets beside the peer's timestamps or of 1460 without them: two
// frames are two segments for one peer, one each for two, whichever they are. Measured in octets, 2896 of them held
// one segment of 1460: an upload without timestamps had half the ring, two of them a turn at a time, and one beside an
// upload with timestamps none at all.
void testAFrameHoldsAFullSegmentOfAnyPeer() {
    std::printf("a ring of two frames, peers with and without timestamps\n");
    std::size_t const passes = 40;
    for(auto const& [kinds, each, what] :
        {
          std::tuple{        std::vector<bool>{true}, 2 * passes,      "one with timestamps"},
          std::tuple{       std::vector<bool>{false}, 2 * passes,              "one without"},
          std::tuple{  std::vector<bool>{true, true},     passes,            "two with them"},
          std::tuple{std::vector<bool>{false, false},     passes,              "two without"},
          std::tuple{ std::vector<bool>{true, false},     passes, "one with and one without"}
    })
    {
        auto const  moved = movedOnTwoFrames(kinds);
        std::string said;
        for(std::size_t const one : moved) { said += " " + std::to_string(one); }
        check(moved.size() == kinds.size()
                && std::ranges::all_of(moved, [&](std::size_t one) { return one >= each; }),
              std::string{what} + ": both frames used in every pass (" + std::to_string(each)
                + " segments or more:" + said + ")");
    }
}

// Its octets come after what the pass counted it for has run out: it is one receiver all the same, and the whole ring
// is its part.
void testOneIsCountedOnceAPass() {
    std::printf("octets that come later than the round trip's timeout\n");
    for(bool const stamped : {true, false}) {
        auto const moved = movedOnTwoFrames({stamped}, Traits::tcpReceivingFor + 1ms);
        check(moved.size() == 1 && moved.front() >= 80,
              std::string{stamped ? "with" : "without"}
                + " timestamps: both frames used in every pass (80 segments or more: "
                + std::to_string(moved.empty() ? 0 : moved.front()) + ")");
    }
}

template<std::size_t Frames,
         std::size_t Connections,
         bool        TurnsWhenFull = true,
         bool        ReadInTime    = true>
struct OnFrames : NetFuzz::FuzzSizing {
    static constexpr TcpSizing tcp{.connections         = Connections,
                                   .listeners           = 2,
                                   .rxBytes             = 16384,
                                   .txBytes             = 1024,
                                   .oooBlocks           = 4,
                                   .linkRxBytes         = Frames * 1448,
                                   .linkRxTurnsWhenFull = TurnsWhenFull,
                                   .linkRxFills         = ReadInTime ? readInTime : t1sFills};
};

// Uploads that send all they are offered, one pass of the stack after the other.
template<typename Sizing>
struct Uploads {
    LossBoard<Sizing>                           board;
    std::vector<decltype(acceptAnother(board))> all;
    std::vector<std::size_t>                    moved;
    std::vector<std::byte>                      payload = std::vector<std::byte>(peerSegment);
    std::vector<std::byte>                      read    = std::vector<std::byte>(peerSegment);

    explicit Uploads(std::size_t count) : moved(count) {
        for(std::size_t i = 0; i < count; ++i) {
            all.push_back(
              acceptAnother(board, false, static_cast<std::uint16_t>(peerPort + 1 + i)));
        }
    }

    [[nodiscard]] bool open() const { return !std::ranges::contains(all, nullptr); }

    // Upload `i` sends what it was offered.
    void send(std::size_t i) {
        auto* const c    = all[i];
        Seq const   edge = c->rcvAdv;
        while(seqGeq(edge, c->rcvNxt + peerSegment)) {
            auto      arriving = segment(c->remotePort,
                                         listening,
                                         asPeerCounts(c->rcvNxt),
                                         c->sndNxt.value(),
                                         tcp_flag::ack,
                                         65535,
                                         payload);
            Seq const before   = c->rcvNxt;
            board.stack.tcp.noteFrame();   // as NetStack
            deliver(board.stack, arriving);
            (void)c->receive(std::span<std::byte>{read});
            if(c->rcvNxt == before) {
                check(false, "precondition: a segment inside the offer is taken");
                return;
            }
            ++moved[i];
        }
    }

    // The first `count` send, the others are silent.
    void pass(std::size_t               count,
              std::chrono::milliseconds time = 10ms) {
        for(std::size_t i = 0; i < count; ++i) { send(i); }
        FuzzClock::advance(time);
        board.stack.tcp.service(FuzzClock::now());
    }

    [[nodiscard]] std::size_t promisedTo(std::size_t count) const {
        std::size_t frames = 0;
        for(auto const* const c : std::span{all}.first(count)) {
            frames += (c->rcvAdv - c->rcvNxt + peerSegment - 1U) / peerSegment;
        }
        return frames;
    }
};

// An offer given in a pass of 20 ms leaves at its end, and the pass after it takes a millisecond: what answers the offer
// is read behind that one at the earliest, and the offer is as old as the long pass. It does not stand yet; it does ten
// passes on. By the length of the last pass alone it was let go before the ring was read for its answer.
void testAShortPassBehindALongOneJudgesNoOffer() {
    std::printf("a pass of 20 ms, then short ones\n");
    LossBoard<OnFiveFrames> board;
    auto* const             c = board.accepted(true, false, peerSegment);
    if(c == nullptr) {
        check(false, "precondition: a connection");
        return;
    }
    c->rtt.reset();
    c->rtt.sample(Millis32{1});
    auto const passAfter = [&](std::chrono::milliseconds time) {
        FuzzClock::advance(time);
        board.stack.tcp.service(FuzzClock::now());
    };
    for(int i = 0; i < 3; ++i) { passAfter(1ms); }
    c->rcvAdv     = c->rcvNxt;   // waits for an offer
    c->lastAdvWnd = 0;
    c->ringTurn   = {};
    passAfter(1ms);
    bool const offered = c->ringTurn.offeredAt.set() && c->rcvAdv != c->rcvNxt;
    passAfter(20ms);
    passAfter(1ms);
    int const early = c->ringTurn.stood;
    for(int i = 0; i < 10; ++i) { passAfter(1ms); }
    int const later = c->ringTurn.stood;
    check(offered && early == 0 && later == 1,
          "the offer stands ten passes on, not with the first (" + std::to_string(early) + ", then "
            + std::to_string(later) + ")");
}

// One that sent messages has sent its FIN behind the last: nothing is kept free for another. With 199 octets kept,
// three uploads beside it took turns on a ring of four frames for tcpReceivingFor, and the acknowledgement of one
// waited for its turn.
void testNoMessageIsKeptFreeForOneThatHasFinished() {
    std::printf("a ring of four frames, three uploads beside one that has finished\n");
    Uploads<OnFrames<4, 4>> uploads{4};
    if(!uploads.open()) {
        check(false, "precondition: four connections");
        return;
    }
    for(int pass = 0; pass < 10; ++pass) { uploads.pass(3); }
    auto* const finished       = uploads.all.back();
    finished->ringTurn.stood   = 2;
    finished->ringTurn.largest = 199;
    finished->receivingUntil   = FuzzClock::now() + Traits::tcpReceivingFor;
    auto last                  = segment(finished->remotePort,
                                         listening,
                                         asPeerCounts(finished->rcvNxt),
                                         finished->sndNxt.value(),
                                         tcp_flag::ack | tcp_flag::fin,
                                         65535,
                                         {});
    deliver(uploads.board.stack, last);
    std::size_t held = 0;
    for(int pass = 0; pass < 5; ++pass) {
        uploads.pass(3);
        held += static_cast<std::size_t>(
          std::ranges::count_if(std::span{uploads.all}.first(3), [](auto const* upload) {
              return upload->rcvAdv - upload->rcvNxt < peerSegment;
          }));
    }
    check(finished->state == TcpState::closeWait && finished->ringTurn.idle()
            && finished->receivingUntil.set() && !finished->receivingUntil.reached(FuzzClock::now())
            && held == 0,
          "each upload has a frame after every pass (" + std::to_string(held)
            + " times one had none)");
}

// Uploads that go on beside others whose segments a full ring has dropped, with their first flights or in mid-stream:
// those come again when the peer's timer says so, long after they have stopped counting as receivers. A frame is free
// for them then, two where the others take turns: promised to its last frame, the ring dropped every repeat for as
// long as those went on. And no more is kept back than that, from each in its turn (from the first twice in a row,
// until the last has taken over: an eighth less than the others at most). As many
// receivers as frames, told to take no turns (TcpSizing::linkRxTurnsWhenFull), keep one each: only then none is free.
template<std::size_t Frames,
         bool        TurnsWhenFull = true>
void testAFrameIsAlwaysFree(std::size_t going,
                            std::size_t promised) {
    for(int const before : {0, 20}) {
        Uploads<OnFrames<Frames, 12, TurnsWhenFull>> uploads{going + 2};
        if(!uploads.open()) {
            check(false, "precondition: the uploads");
            return;
        }
        for(int i = 0; i < before; ++i) { uploads.pass(going + 2); }
        for(int i = 0; i * 10ms <= Traits::tcpReceivingFor + 100ms; ++i) { uploads.pass(going); }
        std::ranges::fill(uploads.moved, 0U);
        std::size_t most = 0;
        for(int i = 0; i < 300; ++i) {
            uploads.pass(going);
            most = std::max(most, uploads.promisedTo(going));
        }
        auto const [least, last] = std::ranges::minmax(std::span{uploads.moved}.first(going));
        check(most == promised && last <= least + least / 8,
              std::to_string(going) + " on a ring of " + std::to_string(Frames)
                + (TurnsWhenFull ? " frames, two " : " frames, no turns when it is full, two ")
                + (before == 0 ? "silent since their opening" : "that fell silent") + ": "
                + std::to_string(most) + " frames promised to them at most, "
                + std::to_string(least) + " to " + std::to_string(last) + " segments each");
    }
}

// Five on a ring of ten, each sending when the others still hold their offers: never more than nine frames promised,
// also while the frame less goes from one to the next, and whatever the order they send in. The device may send on
// the same connections: its segments acknowledge too, and what goes out then takes nothing from an offer that is
// unused.
void testAFrameIsFreeWhileOneTakesOver(std::vector<std::size_t> const& order,
                                       bool                            deviceSends) {
    Uploads<OnFrames<10, 12>> uploads{order.size()};
    if(!uploads.open()) {
        check(false, "precondition: the uploads");
        return;
    }
    std::array<std::byte, 100> const own{};
    std::size_t                      most = 0;
    for(int round = 0; round < 60; ++round) {
        for(std::size_t const i : order) {
            uploads.send(i);
            if(deviceSends) {
                for(auto* const c : uploads.all) { (void)c->send(std::span<std::byte const>{own}); }
            }
            FuzzClock::advance(1ms);
            uploads.board.stack.tcp.service(FuzzClock::now());
            if(round >= 2) { most = std::max(most, uploads.promisedTo(order.size())); }
        }
        if(round == 2) { std::ranges::fill(uploads.moved, 0U); }
    }
    auto const [least, last] = std::ranges::minmax(uploads.moved);
    check(most == 9 && last <= least + least / 8,
          "one after the other, " + std::to_string(order.front()) + " first"
            + (deviceSends ? ", the device sends too" : "") + ": " + std::to_string(most)
            + " frames promised at most, " + std::to_string(least) + " to " + std::to_string(last)
            + " segments each");
}

// A sixth upload that comes and goes: with it nobody has a frame less, and without it the turn goes on where it was,
// not with the same one again.
void testTheFrameLessGoesOnWhereItWas() {
    Uploads<OnFrames<10, 12>> uploads{6};
    if(!uploads.open()) {
        check(false, "precondition: the uploads");
        return;
    }
    std::array<bool, 5> hadLess{};
    for(int cycle = 0; cycle < 40; ++cycle) {
        uploads.pass(6);
        for(int i = 0; i * 10ms <= Traits::tcpReceivingFor + 20ms; ++i) {
            uploads.pass(5);
            if(uploads.promisedTo(5) != 9) { continue; }
            for(std::size_t k = 0; k < hadLess.size(); ++k) {
                auto const* const c = uploads.all[k];
                if(c->rcvAdv - c->rcvNxt < 2U * peerSegment) { hadLess[k] = true; }
            }
        }
    }
    check(std::ranges::count(hadLess, true) == 5,
          "a sixth that comes and goes: " + std::to_string(std::ranges::count(hadLess, true))
            + " of the five had a frame less");
}

// Four uploads on a ring of ten and one whose peer sends 100 octets and is answered: each answer finds nearly its whole
// offer unused. It does not take the place of the one with a frame less then: it cannot hold less, and the other would
// have its whole part again, the ring promised to its last frame.
void testOneWithItsWholePartTakesNoFrameLess() {
    Uploads<OnFrames<10, 12>> uploads{5};
    if(!uploads.open()) {
        check(false, "precondition: the uploads");
        return;
    }
    std::vector<std::byte> const message(100);
    auto* const                  c    = uploads.all[4];
    std::size_t                  most = 0;
    for(int i = 0; i < 600; ++i) {
        for(std::size_t k = 0; k < 4; ++k) { uploads.send(k); }
        if(c->rcvAdv - c->rcvNxt >= message.size()) {
            auto arriving = segment(c->remotePort,
                                    listening,
                                    asPeerCounts(c->rcvNxt),
                                    c->sndNxt.value(),
                                    tcp_flag::ack,
                                    65535,
                                    message);
            deliver(uploads.board.stack, arriving);
            (void)c->receive(std::span<std::byte>{uploads.read});
            (void)c->send(std::span<std::byte const>{message});
        }
        FuzzClock::advance(1ms);
        uploads.board.stack.tcp.service(FuzzClock::now());
        if(i >= 100) { most = std::max(most, uploads.promisedTo(5)); }
    }
    check(most == 9,
          "four uploads and one that is answered on a ring of ten: " + std::to_string(most)
            + " frames promised at most");
}

// Four on a ring of eight frames. One falls silent, and holds its whole part when it is to be the next with a frame
// less; a while later another does, in every order. Once they count as receivers no more the frame less goes round
// among the two that go on. Left waiting for the silent one, it stayed with the one that had it, for half the others'
// segments - or, was that the second to fall silent, nobody had it, and the ring was promised to its last frame.
void testTheNextToHaveLessFallsSilent() {
    std::size_t promised = 0;
    std::size_t orders   = 0;
    std::size_t even     = 0;
    for(std::size_t first = 0; first < 4; ++first) {
        for(std::size_t second = 0; second < 4; ++second) {
            if(first == second) { continue; }
            Uploads<OnFrames<8, 12>> uploads{4};
            if(!uploads.open()) {
                check(false, "precondition: the uploads");
                return;
            }
            // The most frames promised to those that go on, at the end of a pass.
            auto const passes = [&](Millis32 time, std::vector<std::size_t> const& going) {
                std::size_t most = 0;
                std::ranges::fill(uploads.moved, 0U);
                for(Millis32 spent{0}; spent < time; spent += 5ms) {
                    std::size_t frames = 0;
                    for(std::size_t const i : going) { uploads.send(i); }
                    FuzzClock::advance(5ms);
                    uploads.board.stack.tcp.service(FuzzClock::now());
                    for(std::size_t const i : going) {
                        auto const* const c = uploads.all[i];
                        frames += (c->rcvAdv - c->rcvNxt + peerSegment - 1U) / peerSegment;
                    }
                    most = std::max(most, frames);
                }
                return most;
            };
            std::vector<std::size_t> going{0, 1, 2, 3};
            passes(100ms, going);
            std::erase(going, first);
            passes(200ms, going);
            std::erase(going, second);
            passes(Traits::tcpReceivingFor + 100ms, going);
            promised         = std::max(promised, passes(1000ms, going));
            auto const least = std::min(uploads.moved[going[0]], uploads.moved[going[1]]);
            auto const most  = std::max(uploads.moved[going[0]], uploads.moved[going[1]]);
            ++orders;
            if(least > 0 && most <= least + least / 8) { ++even; }
        }
    }
    check(promised < 8 && even == orders,
          "two of four on a ring of eight fall silent, one after the other: "
            + std::to_string(promised) + " frames promised to the others at most, even in "
            + std::to_string(even) + " of " + std::to_string(orders) + " orders");
}

// As many connections as the ring has frames, told not to take turns: each is offered a whole segment in every pass,
// and nobody has a frame less, which would be none. Where they answer a segment with one of their own (an echo), the
// answer carries the acknowledgement and the window. Taking turns it left with a shut window, whose opening followed as
// a segment of its own: one more for every segment received.
void testAFrameEachAndNoTurns(bool answers) {
    Uploads<OnFrames<8, 12, false>> uploads{8};
    if(!uploads.open()) {
        check(false, "precondition: the connections");
        return;
    }
    std::array<std::byte, 1000> const answer{};
    for(int round = 0; round < 60; ++round) {
        if(round == 10) {
            uploads.board.sent.clear();
            std::ranges::fill(uploads.moved, 0U);
        }
        for(std::size_t i = 0; i < uploads.all.size(); ++i) {
            uploads.send(i);
            if(answers) { (void)uploads.all[i]->send(std::span<std::byte const>{answer}); }
        }
        FuzzClock::advance(1ms);
        uploads.board.stack.tcp.service(FuzzClock::now());
    }
    auto const bare
      = std::ranges::count_if(uploads.board.sent, [](auto const& one) { return one.payload == 0; });
    auto const [least, most] = std::ranges::minmax(uploads.moved);
    check(least == 50 && most == 50 && (!answers || bare == 0),
          std::string{"eight on a ring of eight frames, no turns when it is full"}
            + (answers ? ", each answers: " : ": ") + std::to_string(least) + " to "
            + std::to_string(most) + " segments each in 50 passes, " + std::to_string(bare)
            + " sent without octets");
}

void testAFrameIsAlwaysFree() {
    std::printf("uploads beside two that are silent\n");
    testAFrameIsAlwaysFree<5>(5, 3);
    testAFrameIsAlwaysFree<10>(2, 9);
    testAFrameIsAlwaysFree<10>(5, 9);
    testAFrameIsAlwaysFree<10>(9, 9);
    testAFrameIsAlwaysFree<10>(10, 8);
    testAFrameIsAlwaysFree<8, false>(4, 7);
    testAFrameIsAlwaysFree<8, false>(8, 8);
    testAFrameIsAlwaysFree<8, false>(9, 6);
    for(bool const deviceSends : {false, true}) {
        testAFrameIsFreeWhileOneTakesOver({0, 1, 2, 3, 4}, deviceSends);
        testAFrameIsFreeWhileOneTakesOver({4, 3, 2, 1, 0}, deviceSends);
        testAFrameIsFreeWhileOneTakesOver({2, 0, 4, 1, 3}, deviceSends);
    }
    testTheFrameLessGoesOnWhereItWas();
    testOneWithItsWholePartTakesNoFrameLess();
    testTheNextToHaveLessFallsSilent();
    for(bool const answers : {false, true}) { testAFrameEachAndNoTurns(answers); }
}

// A ring of two frames that the line fills in 2.5 ms (a 10BASE-T1S MAC-PHY's). The third of three uploads sends
// nothing with a segment offered: it may send at any time, or the full ring dropped what it sent and that comes again.
// Where the ring is looked at every 10 ms, full before each look, the others have one frame together for as long as the
// connection is open: given both after three seconds, one that sent 100 octets every 6 s waited 6 s for them to come
// in. Both at once beside one that receives no more, and where the ring is looked at in time.
void testAFrameIsFreeForWhatMayCome() {
    std::printf("one of three uploads falls silent with a segment offered\n");
    using OnT1s = OnFrames<2, 12, true, false>;
    // The most promised to the two that go on, `from` to `to` after the third fell silent, looked at every `every`.
    auto const verdict = [](std::string const&        what,
                            std::size_t               promised,
                            std::chrono::milliseconds every,
                            std::chrono::milliseconds from,
                            std::chrono::milliseconds to,
                            auto const&               ending) {
        Uploads<OnT1s> uploads{3};
        if(!uploads.open()) {
            check(false, "precondition: the uploads");
            return;
        }
        auto* const silent = uploads.all[2];
        for(int i = 0; i < 20 || silent->rcvAdv - silent->rcvNxt < peerSegment; ++i) {
            uploads.pass(3);
        }
        ending(*silent);
        std::size_t most = 0;
        for(auto at = every; at <= to; at += every) {
            uploads.pass(2, every);
            if(at >= from) { most = std::max(most, uploads.promisedTo(2)); }
        }
        check(most == promised,
              what + ", " + std::to_string(from.count()) + " to " + std::to_string(to.count())
                + " ms, a look every " + std::to_string(every.count())
                + " ms: " + std::to_string(most) + " frames promised to the others at most");
    };
    auto const nothing = [](auto const&) {};
    verdict("an upload", 1, 10ms, 50ms, 3100ms, nothing);
    verdict("an upload", 1, 10ms, 6000ms, 6300ms, nothing);
    verdict("one that let two offers stand", 1, 10ms, 50ms, 3000ms, [](auto& connection) {
        connection.ringTurn.stood = 2;
        connection.receivingUntil = FuzzClock::now() + Traits::tcpReceivingFor;
    });
    verdict("one that sends messages", 1, 10ms, 50ms, 3000ms, [](auto& connection) {
        connection.ringTurn.largest = 100;
    });
    verdict("one whose peer has closed", 2, 10ms, 50ms, 600ms, [](auto& connection) {
        connection.state = TcpState::closeWait;
    });
    verdict("an upload", 1, 3ms, 60ms, 600ms, nothing);
    verdict("an upload", 1, 50ms, 200ms, 900ms, nothing);
    verdict("an upload", 2, 2ms, 60ms, 600ms, nothing);
}

// One that sends 100 octets every 6 s beside three uploads, on such a ring looked at every 3 ms: what finds two frames
// in it is lost, and comes again on the sender's timer, 200 ms and twice as long each time (Linux: TCP_RTO_MIN).
void testAMessageAfterAPause() {
    Uploads<OnFrames<2, 12, true, false>> uploads{4};
    if(!uploads.open()) {
        check(false, "precondition: the connections");
        return;
    }
    auto* const                  speaks = uploads.all[3];
    std::vector<std::byte> const message(100);
    // The frames that came since the last look, then the look.
    auto const pass = [&](bool sends) {
        auto const sent = [&] { return std::ranges::fold_left(uploads.moved, 0U, std::plus{}); };
        std::size_t const before = sent();
        for(std::size_t i = 0; i < 3; ++i) { uploads.send(i); }
        bool const taken = sends && sent() - before < 2;
        if(taken) {
            auto arriving = segment(speaks->remotePort,
                                    listening,
                                    asPeerCounts(speaks->rcvNxt),
                                    speaks->sndNxt.value(),
                                    tcp_flag::ack,
                                    65535,
                                    message);
            uploads.board.stack.tcp.noteFrame();
            deliver(uploads.board.stack, arriving);
            (void)speaks->receive(std::span<std::byte>{uploads.read});
        }
        uploads.pass(0, 3ms);
        return taken;
    };
    for(int i = 0; i < 100 && !pass(true); ++i) {}
    std::chrono::milliseconds longest{0};
    for(int k = 0; k < 5; ++k) {
        for(int i = 0; i < 2000; ++i) { (void)pass(false); }
        std::chrono::milliseconds waited{0};
        for(auto timer = 200ms; !pass(true) && waited < 6s; timer *= 2) {
            for(auto left = timer; left > 0ms; left -= 3ms) { (void)pass(false); }
            waited += timer;
        }
        longest = std::max(longest, waited);
    }
    check(longest <= 500ms,
          "100 octets every 6 s beside three uploads, a look every 3 ms: "
            + std::to_string(longest.count()) + " ms of waiting at most");
}

// Not looked at is the time from the end of one look to the start of the next, not a pass: the driver begins to read,
// takes 2 ms for that, and begins again 2 or 3 ms later. The line fills the ring in 2.5.
void testReadingIsLooking() {
    for(auto const& [rest, promised] :
        {
          std::pair{2ms, 2U},
          {3ms, 1U}
    })
    {
        Uploads<OnFrames<2, 12, true, false>> uploads{3};
        if(!uploads.open()) {
            check(false, "precondition: the uploads");
            return;
        }
        for(int i = 0; i < 20 || uploads.promisedTo(3) - uploads.promisedTo(2) == 0; ++i) {
            uploads.pass(3);
        }
        std::size_t most = 0;
        for(int i = 0; i < 200; ++i) {
            auto const began = FuzzClock::now();
            for(std::size_t const going : {0U, 1U}) { uploads.send(going); }
            FuzzClock::advance(2ms);
            uploads.board.stack.tcp.service(began);
            if(i >= 20) { most = std::max(most, uploads.promisedTo(2)); }
            FuzzClock::advance(rest);
        }
        check(most == promised,
              "2 ms of reading and " + std::to_string(rest.count()) + " ms without a look: "
                + std::to_string(most) + " frames promised to the others at most");
    }
}

// Looked at in time, the same ring has a frame free too: beside a silent upload when the driver leaves frames in it
// (its time for reading was up: the next look begins with a full ring), and beside frames nobody was offered room for,
// one a pass, when a pass takes longer than the line needs to fill the ring. Not for a tenth of a second longer.
void testAFrameIsFreeBesideOthers() {
    enum class Beside { nothing, leftUnread, others };
    using OnT1s        = OnFrames<2, 12, true, false>;
    auto const verdict = [](std::string const&        what,
                            std::size_t               count,
                            Beside                    beside,
                            std::chrono::milliseconds reading,
                            std::size_t               promised) {
        Uploads<OnT1s> uploads{count};
        if(!uploads.open()) {
            check(false, "precondition: the uploads");
            return;
        }
        auto&                  stack = uploads.board.stack;
        std::vector<std::byte> other(60);
        std::ranges::copy(stack.host.mac.octets, other.begin());
        storeBigEndian<std::uint16_t>(other, 12, 0x88cc);   // LLDP, which has no layer here
        // A pass of `reading` and 1 ms. The last of three uploads is silent once it has a segment offered.
        auto const most = [&](std::size_t going, int passes, Beside now) {
            std::size_t frames = 0;
            for(int i = 0; i < passes; ++i) {
                auto const began = FuzzClock::now();
                for(std::size_t k = 0; k < going; ++k) { uploads.send(k); }
                if(now == Beside::others) { stack.onFrame(other, began); }
                if(now == Beside::leftUnread) { stack.tcp.ringLeftUnread(); }
                FuzzClock::advance(reading);
                stack.tcp.service(began);
                if(2 * i >= passes) { frames = std::max(frames, uploads.promisedTo(2)); }
                FuzzClock::advance(1ms);
            }
            return frames;
        };
        (void)most(count, 40, Beside::nothing);
        for(int i = 0; count == 3 && i < 40; ++i) {
            if(uploads.promisedTo(3) != uploads.promisedTo(2)) { break; }
            (void)most(3, 1, Beside::nothing);
        }
        std::size_t const during = most(2, 80, beside);
        std::size_t const after  = most(2, 80, Beside::nothing);
        check(during == promised && after == 2,
              what + ", passes of " + std::to_string(reading.count() + 1)
                + " ms: " + std::to_string(during) + " frames promised to two uploads at most, "
                + std::to_string(after) + " afterwards");
    };
    verdict("a silent upload", 3, Beside::nothing, 2ms, 2);
    verdict("a silent upload and frames left unread", 3, Beside::leftUnread, 2ms, 1);
    verdict("frames left unread, no other connection", 2, Beside::leftUnread, 2ms, 2);
    verdict("other frames", 2, Beside::others, 2ms, 1);
    verdict("other frames", 2, Beside::others, 1ms, 2);
}

// A driver that has the turns told between two frames of its pass is back at the ring each time (Tcp::tellTurns). Its
// pass goes on because the line never pauses, and beside frames nobody was offered room for two uploads keep both frames
// of the ring for as long as it reads in time: up to 2458 us for each of the segments and 153 us for each other frame,
// 5.07 ms for the two and one other. After longer passes one frame stays free.
void testReadInTimeBetweenTheFramesOfAPass() {
    struct Pass {
        std::size_t               others;
        std::chrono::milliseconds reading;
        bool                      segments{true};
    };

    auto const verdict = [](std::string const&       what,
                            std::vector<Pass> const& first,
                            std::vector<Pass> const& then,
                            std::size_t              promised) {
        Uploads<OnFrames<2, 12, true, false>> uploads{2};
        if(!uploads.open()) {
            check(false, "precondition: the uploads");
            return;
        }
        auto&                  stack = uploads.board.stack;
        std::vector<std::byte> other(60);
        std::ranges::copy(stack.host.mac.octets, other.begin());
        storeBigEndian<std::uint16_t>(other, 12, 0x88cc);   // LLDP, which has no layer here
        // The most frames promised in the second half of 80 passes, each of `passes` in turn, looked at every 1 ms.
        auto const most = [&](std::vector<Pass> const& passes) {
            std::size_t frames = 0;
            for(std::size_t i = 0; i < 80; ++i) {
                auto const  began = FuzzClock::now();
                Pass const& pass  = passes[i % passes.size()];
                if(pass.segments) {
                    for(std::size_t const going : {0U, 1U}) { uploads.send(going); }
                }
                for(std::size_t k = 0; k < pass.others; ++k) { stack.onFrame(other, began); }
                for(auto left = pass.reading; left > 0ms; left -= 1ms) {
                    if(left != pass.reading) { stack.tcp.tellTurns(began); }
                    FuzzClock::advance(1ms);
                }
                stack.tcp.service(began);
                if(i >= 40) { frames = std::max(frames, uploads.promisedTo(2)); }
            }
            return frames;
        };
        (void)most(first);
        std::size_t const during = most(then);
        check(during == promised,
              "read between the frames, " + what + ": " + std::to_string(during)
                + " frames promised to two uploads at most");
    };
    Pass const quick{.others = 1, .reading = 4ms};
    Pass const inTime{.others = 1, .reading = 5ms};
    Pass const behind{.others = 1, .reading = 6ms};
    verdict("2 segments and 1 other in 4 ms", {quick}, {quick}, 2);
    verdict("in 5 ms", {quick}, {inTime}, 2);
    verdict("in 6 ms", {quick}, {behind}, 1);
    // With one frame kept free a pass reads one segment and the other, 2.6 ms.
    verdict("in 6 ms before, now in 2 ms",
            {
              behind
    },
            {{.others = 1, .reading = 2ms}},
            2);
    verdict("6 ms and nothing beside the segments",
            {
              quick
    },
            {{.others = 0, .reading = 6ms}},
            2);
    verdict("8 others in 6 ms",
            {
              quick
    },
            {{.others = 8, .reading = 6ms}},
            2);
    verdict("8 others in 7 ms",
            {
              quick
    },
            {{.others = 8, .reading = 7ms}},
            1);
    // A pass without a segment has the time in which the ring fills, however few came.
    Pass const alone{.others = 1, .reading = 2ms, .segments = false};
    verdict("a pass with nothing but 1 other in 2 ms after each", {quick}, {quick, alone}, 2);
}

// One late look alone does not mean that the device is behind: the ring stays the uploads'. The second soon after it
// keeps a frame free. Two uploads beside a silent one, looked at every 2 ms but for the late ones, `gap` apart; the
// most frames promised to the two within tcpDelayedAck after the last late look, in the worst of five rounds.
void testOneLateLookIsNone() {
    using OnT1s = OnFrames<2, 12, true, false>;
    auto const verdict
      = [](std::string const& what, int late, std::chrono::milliseconds gap, std::size_t promised) {
            Uploads<OnT1s> uploads{3};
            if(!uploads.open()) {
                check(false, "precondition: the uploads");
                return;
            }
            for(int i = 0; i < 40; ++i) { uploads.pass(3, 2ms); }
            for(int i = 0; i < 40 && uploads.promisedTo(3) == uploads.promisedTo(2); ++i) {
                uploads.pass(3, 2ms);
            }
            for(int i = 0; i < 100; ++i) { uploads.pass(2, 2ms); }
            std::size_t least = 2;
            for(int round = 0; round < 5; ++round) {
                for(int i = 0; i < late; ++i) {
                    for(auto left = i == 0 ? 300ms : gap - 5ms; left > 0ms; left -= 2ms) {
                        uploads.pass(2, 2ms);
                    }
                    uploads.pass(2, 5ms);
                }
                std::size_t most = 0;
                for(int i = 0; i < 16; ++i) {
                    uploads.pass(2, 2ms);
                    if(i > 4) { most = std::max(most, uploads.promisedTo(2)); }
                }
                least = std::min(least, most);
            }
            check(least == promised,
                  what + ": " + std::to_string(least) + " frames promised to two uploads at least");
        };
    verdict("one look of 5 ms every 300 ms", 1, 300ms, 2);
    verdict("two of them, 20 ms apart", 2, 20ms, 1);
    verdict("two of them, 100 ms apart", 2, 100ms, 2);
}

// Uploads on such a ring looked at every 10 ms, their segments under way for longer than their round trips have been:
// what one was offered in the last pass has not come. Beside a silent one the other is offered nothing yet, of three
// the third is not. Two with nobody beside them wait for nothing: whoever sent has the next frame with that pass, also
// where one's segment comes a pass later than the other's.
void testATurnUnderWayHoldsItsFrame(std::size_t going,
                                    bool        silent,
                                    bool        uneven,
                                    std::size_t promised) {
    Uploads<OnFrames<2, 12, true, false>> uploads{going + (silent ? 1U : 0U)};
    if(!uploads.open()) {
        check(false, "precondition: the uploads");
        return;
    }
    for(int i = 0; i < 20 || (silent && uploads.promisedTo(going + 1) == uploads.promisedTo(going));
        ++i)
    {
        uploads.pass(uploads.all.size());
    }
    for(auto* const c : std::span{uploads.all}.first(going)) {
        c->rtt.reset();
        c->rtt.sample(Millis32{2});
    }
    uploads.moved.assign(uploads.all.size(), 0);
    std::vector<std::size_t> under(going);   // passes until its segment comes
    std::size_t              most  = 0;
    std::size_t              least = 2;
    for(int i = 0; i < 100; ++i) {
        // What was offered before the last pass comes now.
        for(std::size_t k = 0; k < going; ++k) {
            auto const& c = *uploads.all[k];
            if(under[k] != 0) {
                if(--under[k] == 0) { uploads.send(k); }
            } else if(c.rcvAdv - c.rcvNxt >= peerSegment) {
                under[k] = uneven && (uploads.moved[k] + k) % 2 == 0 ? 2 : 1;
            }
        }
        uploads.pass(0);
        if(i >= 10) {
            most  = std::max(most, uploads.promisedTo(going));
            least = std::min(least, uploads.promisedTo(going));
        }
    }
    auto const [fewest, all] = std::ranges::minmax(std::span{uploads.moved}.first(going));
    check(most == promised && least == promised && fewest >= 20,
          std::to_string(going) + " uploads" + (silent ? " beside a silent one" : "")
            + (uneven ? ", uneven" : "") + ", segments that come two passes after their offer: "
            + std::to_string(least) + " to " + std::to_string(most) + " frames promised, "
            + std::to_string(fewest) + " to " + std::to_string(all) + " segments");
}

// No frame is kept free for one whose application reads nothing: its queue full, it was offered no more and sends
// nothing. Two uploads beside it keep both, on such a ring looked at every 10 ms.
void testNoFrameIsFreeForAFullOne() {
    Uploads<OnFrames<2, 12, true, false>> uploads{3};
    if(!uploads.open()) {
        check(false, "precondition: the uploads");
        return;
    }
    auto* const full = uploads.all[2];
    for(int i = 0; i < 500 && full->rx.freeSpace() >= peerSegment; ++i) {
        if(full->rcvAdv - full->rcvNxt >= peerSegment) {
            auto arriving = segment(full->remotePort,
                                    listening,
                                    asPeerCounts(full->rcvNxt),
                                    full->sndNxt.value(),
                                    tcp_flag::ack,
                                    65535,
                                    uploads.payload);
            uploads.board.stack.tcp.noteFrame();
            deliver(uploads.board.stack, arriving);
        }
        uploads.pass(2);
    }
    std::size_t least = 2;
    for(int i = 0; i < 100; ++i) {
        uploads.pass(2);
        if(i >= 50) { least = std::min(least, uploads.promisedTo(2)); }
    }
    check(full->rx.freeSpace() < peerSegment && least == 2,
          "beside one whose application reads nothing: " + std::to_string(least)
            + " frames promised to two uploads at least");
}

// Uploads that take turns have as many of them each, wherever their slots are.
template<std::size_t Frames>
void testTurnsGoRound(std::size_t count) {
    Uploads<OnFrames<Frames, 12>> uploads{count};
    if(!uploads.open()) {
        check(false, "precondition: the uploads");
        return;
    }
    for(int i = 0; i < 20; ++i) { uploads.pass(count); }
    std::ranges::fill(uploads.moved, 0U);
    for(int i = 0; i < 120; ++i) { uploads.pass(count); }
    auto const [least, most] = std::ranges::minmax(uploads.moved);
    check(least > 0 && most <= least + 2,
          std::to_string(count) + " uploads on a ring of " + std::to_string(Frames) + " frames: "
            + std::to_string(least) + " to " + std::to_string(most) + " segments each");
}

// One of them sends in short segments, and pauses with a rest of its turn that would take another: the rest is found to
// stand, and it is told a full segment again. That is a turn in the order like any other: used up at once, the next one
// comes when all the others have had theirs, not ahead of them as if it had waited since the one before.
template<std::size_t Frames>
void testAnOfferToOneThatLetsThemStandHasItsPlace(std::size_t others) {
    Uploads<OnFrames<Frames, 12>> uploads{others + 1};
    if(!uploads.open()) {
        check(false, "precondition: the uploads");
        return;
    }
    auto* const pausing = uploads.all[others];
    pausing->rtt.reset();
    pausing->rtt.sample(Millis32{5});
    std::vector<std::byte> const shortSegment(500);
    auto const                   left  = [&] { return pausing->rcvAdv - pausing->rcvNxt; };
    auto const                   sends = [&] {
        auto arriving = segment(pausing->remotePort,
                                listening,
                                asPeerCounts(pausing->rcvNxt),
                                pausing->sndNxt.value(),
                                tcp_flag::ack,
                                65535,
                                shortSegment);
        deliver(uploads.board.stack, arriving);
        (void)pausing->receive(std::span<std::byte>{uploads.read});
    };
    auto const usesItsTurn = [&] {
        for(int i = 0; i < 2 && left() >= shortSegment.size(); ++i) { sends(); }
    };
    // It sends nothing until it is told of more. `before`: the newest turn told by the pass before that one.
    std::uint32_t before = 0;
    auto const    isTold = [&] {
        Seq const edge = pausing->rcvAdv;
        for(int i = 0; i < 20 && pausing->rcvAdv == edge; ++i) {
            before = 0;
            for(auto const* const c : uploads.all) {
                before = std::max(before, c->ringTurn.number);
            }
            uploads.pass(others);
        }
        return pausing->rcvAdv != edge;
    };
    for(int i = 0; i < 40; ++i) {
        usesItsTurn();
        uploads.pass(others);
    }
    bool const hasATurn = left() >= peerSegment || isTold();
    sends();
    if(!hasATurn || !isTold() || pausing->ringTurn.stood != 1) {
        check(false, "precondition: a rest that stood, and told again");
        return;
    }
    std::vector<std::uint32_t> last;
    last.reserve(uploads.all.size());
    for(auto const* const c : uploads.all) { last.push_back(c->ringTurn.number); }
    std::uint32_t const toldAfter = before;
    usesItsTurn();
    bool const  again = isTold();
    std::size_t had   = 0;
    for(std::size_t i = 0; i < others; ++i) {
        // In the pass it was told in, or in one after that.
        if(last[i] > toldAfter || uploads.all[i]->ringTurn.number != last[i]) { ++had; }
    }
    check(again && had == others,
          "one that let a rest stand, beside " + std::to_string(others) + " on a ring of "
            + std::to_string(Frames) + " frames: before its next turn " + std::to_string(had)
            + " of them had one");
}

void testTurnsGoRound() {
    std::printf("turns go round\n");
    for(std::size_t const count : {3U, 4U, 5U}) { testTurnsGoRound<2>(count); }
    for(std::size_t const count : {10U, 11U, 12U}) { testTurnsGoRound<10>(count); }
    for(std::size_t const others : {4U, 6U, 9U}) {
        testAnOfferToOneThatLetsThemStandHasItsPlace<4>(others);
    }
    testAnOfferToOneThatLetsThemStandHasItsPlace<10>(11);
}

// The first connection's queue is full, its application reads nothing: it has no part, and the second is alone. A
// segment of the first's own octets offers what little room there is, less than a segment: nothing of the peer's comes
// for that, and the second is offered both segments of the ring as before. Once the application has read, the first is
// told and has its part again.
void testOneOfferedLessThanASegmentHoldsNoPart() {
    std::printf("less than a segment offered by a connection whose queue is full\n");
    LossBoard<OnALinkRing> board;
    auto* const            first  = board.accepted(true, false, peerSegment);
    auto* const            second = acceptAnother(board);
    if(first == nullptr || second == nullptr) {
        check(false, "precondition: two connections");
        return;
    }
    std::vector<std::byte> const payload(peerSegment);
    auto const                   arrives = [&](auto* conn, std::uint16_t port) {
        auto arriving = segment(port,
                                listening,
                                asPeerCounts(conn->rcvNxt),
                                conn->sndNxt.value(),
                                tcp_flag::ack,
                                65535,
                                payload);
        deliver(board.stack, arriving);
    };
    auto const bothOfTheSecond = [&] {
        arrives(second, peerPort + 1);
        arrives(second, peerPort + 1);
        return second->rcvAdv - second->rcvNxt;
    };
    while(first->rx.freeSpace() >= peerSegment) {
        first->rcvAdv = first->rcvNxt + peerSegment;
        arrives(first, peerPort);
    }
    first->receivingUntil.clear();
    second->receivingUntil = FuzzClock::now() + 1h;
    std::array<std::byte, 8192> read{};
    for(int time = 1; time <= 3; ++time) {
        check(first->send(std::span<std::byte const>{payload}.first(10)) == 10,
              "precondition: octets to send");
        board.stack.tcp.service(FuzzClock::now());
        check(!first->receivingUntil.set() && bothOfTheSecond() == 2U * peerSegment,
              "it sent, time " + std::to_string(time)
                + ": the second is offered the whole ring all the same");
        (void)second->receive(std::span<std::byte>{read});
    }
    (void)first->receive(std::span<std::byte>{read});
    board.stack.tcp.service(FuzzClock::now());
    check(first->rcvAdv - first->rcvNxt >= peerSegment && bothOfTheSecond() == peerSegment,
          "its application has read: it is told, and each has a segment of the ring");
}

// The first connection's application reads late: its queue is full but for 892 octets, less than a segment, and that is
// what its peer was offered. Then it reads 1000. Both receive, so that its part is one segment: the step of a window
// update, that part, is more than the 568 octets gained. The peer has stopped, and the next pass tells it - counted as
// a receiver for the round trip's timeout after so small an offer, it was told only after that.
void testAPeerStoppedBesideRoomIsToldWithTheNextPass() {
    std::printf("a peer stopped by less than a segment, and room for one again\n");
    LossBoard<OnALinkRing> board;
    auto* const            first  = board.accepted(true, false, peerSegment);
    auto* const            second = acceptAnother(board);
    if(first == nullptr || second == nullptr) {
        check(false, "precondition: two connections");
        return;
    }
    second->receivingUntil = FuzzClock::now() + 1h;
    std::vector<std::byte> const payload(peerSegment);
    while(first->rx.freeSpace() >= peerSegment) {
        first->rcvAdv = first->rcvNxt + peerSegment;
        auto arriving = segment(peerPort,
                                listening,
                                asPeerCounts(first->rcvNxt),
                                first->sndNxt.value(),
                                tcp_flag::ack,
                                65535,
                                payload);
        deliver(board.stack, arriving);
    }
    board.stack.tcp.service(FuzzClock::now());
    std::uint32_t const         left = first->rcvAdv - first->rcvNxt;
    std::array<std::byte, 1000> read{};
    check(left == 892 && !first->ackDueAt.set()
            && first->receive(std::span<std::byte>{read}).size() == read.size(),
          "precondition: 892 octets offered, nothing owed, 1000 read");
    board.sent.clear();
    board.stack.tcp.service(FuzzClock::now());
    check(board.sent.size() == 1 && first->rcvAdv - first->rcvNxt == peerSegment,
          "it is told its part with the next pass (" + std::to_string(first->rcvAdv - first->rcvNxt)
            + " octets)");
}

// The first connection has 456 octets left of what it was offered - its application had read late - and its peer has
// nothing more to send. It is told its part once and counts no more a round trip later: the second is offered the
// whole ring.
void testOneThatIsQuietWithARestIsToldOnce() {
    std::printf("a quiet connection with less than a segment left of its offer\n");
    LossBoard<OnALinkRing> board;
    auto* const            first  = board.accepted(true, false, peerSegment);
    auto* const            second = acceptAnother(board);
    if(first == nullptr || second == nullptr) {
        check(false, "precondition: two connections");
        return;
    }
    first->rcvAdv     = first->rcvNxt + 456U;
    first->lastAdvWnd = 456;
    first->receivingUntil.clear();
    second->receivingUntil.clear();
    std::size_t told = 0;
    for(int pass = 0; pass < 60; ++pass) {
        board.sent.clear();
        FuzzClock::advance(10ms);
        board.stack.tcp.service(FuzzClock::now());
        told += board.sent.size();
    }
    check(told == 1 && first->rcvAdv - first->rcvNxt >= peerSegment,
          "it is told its part, once (" + std::to_string(told) + " segments in 600 ms)");
    second->rcvAdv = second->rcvNxt;
    board.stack.tcp.service(FuzzClock::now());
    check(second->rcvAdv - second->rcvNxt >= 2 * peerSegment,
          "the other is alone: offered both segments of the ring ("
            + std::to_string(second->rcvAdv - second->rcvNxt) + " octets)");
}

// However little a rest is short of a segment, one octet too: a peer whose next segment does not fit waits (Linux
// v6.12: tcp_snd_wnd_test, then the probe timer), so it is told without a lower bound on the gain. And what it is told
// always takes a full segment, which is what RFC 9293 section 3.8.6.2.2 is there for: with less room, nothing.
void testEveryRestIsToldOfAWholeSegment() {
    std::printf("whatever the rest, a quiet connection is told of a whole segment or of nothing\n");
    for(std::uint32_t const rest : {1U, 456U, 1000U, peerSegment - 1U}) {
        LossBoard<OnALinkRing> board;
        auto* const            first  = board.accepted(true, false, peerSegment);
        auto* const            second = acceptAnother(board);
        if(first == nullptr || second == nullptr) {
            check(false, "precondition: two connections");
            return;
        }
        first->rcvAdv     = first->rcvNxt + rest;
        first->lastAdvWnd = static_cast<std::uint16_t>(rest);
        first->receivingUntil.clear();
        second->receivingUntil = FuzzClock::now() + 1h;
        board.sent.clear();
        board.stack.tcp.service(FuzzClock::now());
        std::uint32_t const offered = first->rcvAdv - first->rcvNxt;
        check(board.sent.size() == 1 && offered >= peerSegment,
              "with " + std::to_string(rest) + " octets left it is told in the next pass ("
                + std::to_string(board.sent.size()) + " segments, " + std::to_string(offered)
                + " octets offered)");
        board.sent.clear();
        board.run(600ms);
        check(board.sent.empty(), "and not again (" + std::to_string(board.sent.size()) + ")");
    }

    LossBoard<OnALinkRing> board;
    auto* const            first  = board.accepted(true, false, peerSegment);
    auto* const            second = acceptAnother(board);
    if(first == nullptr || second == nullptr) {
        check(false, "precondition: two connections");
        return;
    }
    std::vector<std::byte> const payload(peerSegment);
    while(first->rx.freeSpace() >= peerSegment) {
        first->rcvAdv = first->rcvNxt + peerSegment;
        auto arriving = segment(peerPort,
                                listening,
                                asPeerCounts(first->rcvNxt),
                                first->sndNxt.value(),
                                tcp_flag::ack,
                                65535,
                                payload);
        deliver(board.stack, arriving);
    }
    board.run(std::chrono::duration_cast<std::chrono::milliseconds>(Traits::tcpDelayedAck) + 1ms);
    std::size_t const room = first->rx.freeSpace();
    first->rcvAdv          = first->rcvNxt + 400U;
    first->lastAdvWnd      = 400;
    first->receivingUntil.clear();
    check(room > 400 && room < peerSegment && !first->ackDueAt.set(),
          "precondition: room for more than its rest, not for a segment (" + std::to_string(room)
            + " octets), nothing owed");
    board.sent.clear();
    board.run(600ms);
    check(board.sent.empty(),
          "without room for a segment it is told nothing (" + std::to_string(board.sent.size())
            + " segments)");
}

// Both connections receive, a part of one segment each. The first's window is shut - its application had read late -
// and nothing of its peer's waits for an acknowledgement: the part, less than the two segments a window update waits
// for otherwise, is told in the next pass, not when the connection no longer counts as receiving (quietWithARest). With timestamps the
// part is 12 octets less than the MSS of the connection (waitsForASegment).
void testAPartOfOneSegmentIsAStep(bool stamped) {
    std::printf("a shut window opens to a part of one segment%s\n",
                stamped ? ", with timestamps" : "");
    std::uint32_t const       full = stamped ? peerSegment - 12U : peerSegment;
    LossBoard<OnARingOfThree> board;
    auto* const               first  = board.accepted(true, stamped, peerSegment);
    auto* const               second = acceptAnother(board, stamped);
    if(first == nullptr || second == nullptr) {
        check(false, "precondition: two connections");
        return;
    }
    for(auto* const one : {first, second}) { one->receivingUntil = FuzzClock::now() + 1h; }
    first->rcvAdv     = first->rcvNxt;
    first->lastAdvWnd = 0;
    first->ackDueAt.clear();
    board.sent.clear();
    board.stack.tcp.service(FuzzClock::now());
    std::uint32_t const offered = first->rcvAdv - first->rcvNxt;
    check(board.sent.size() == 1 && offered >= full && offered < 2 * full,
          "it is told in the next pass (" + std::to_string(board.sent.size()) + " segments, "
            + std::to_string(offered) + " octets offered)");
}

// The peer filled all the queue had room for, a block, and heard of a window of nothing. Then the application read it:
// the room is as large as it gets, less than half the queue's configured size and less than two segments, and nothing
// else would open the window. Untold, the peer's probes brought an octet each, and an upload moved five octets a second
// (RFC 9293 section 3.8.6.2.2: half of the buffer there is).
template<typename Sizing>
void testAShutWindowOpensToAnEmptyQueue(char const* behind) {
    std::printf("a shut window opens to the one block an empty queue has, %s\n", behind);
    LossBoard<Sizing> board;
    auto* const       c     = board.accepted(true, false, peerSegment);
    auto* const       other = acceptAnother(board);
    if(c == nullptr || other == nullptr) {
        check(false, "precondition: two connections");
        return;
    }
    std::size_t const block = Sizing::tcp.arenaBlockBytes;
    check(c->rx.freeSpace() == block,
          "precondition: room for a block (" + std::to_string(c->rx.freeSpace()) + " octets)");
    // The handshake offered more, before the other's queue took its blocks.
    c->rcvAdv     = c->rcvNxt + static_cast<std::uint32_t>(block);
    c->lastAdvWnd = static_cast<std::uint16_t>(block);
    std::vector<std::byte> const payload(block);
    std::vector<std::byte>       read(block);
    for(std::uint32_t round = 0; round < 3; ++round) {
        auto arriving = segment(peerPort,
                                listening,
                                1001 + round * static_cast<std::uint32_t>(block),
                                c->sndNxt.value(),
                                tcp_flag::ack,
                                65535,
                                payload);
        deliver(board.stack, arriving);
        board.run(std::chrono::duration_cast<std::chrono::milliseconds>(Traits::tcpDelayedAck)
                  + 1ms);
        check(c->rx.size() == block && c->rcvAdv == c->rcvNxt && !c->ackDueAt.set(),
              "precondition: the block is full, acknowledged, and the window shut");
        check(c->receive(std::span<std::byte>{read}).size() == block, "the application reads it");
        board.sent.clear();
        board.run(300ms);
        check(board.sent.size() == 1 && c->rcvAdv - c->rcvNxt == block,
              "the peer is told of the block, once (" + std::to_string(board.sent.size())
                + " segments in 300 ms, " + std::to_string(c->rcvAdv - c->rcvNxt)
                + " octets offered)");
    }
}

// The limit on answers (tcpOutOfWindowAckInterval) holds back what a peer's second probe asks, 200 to 400 ms after the
// first: the window that opened between the two is told all the same, by the next pass.
void testAProbeHeldBackHoldsNoWindowBack() {
    std::printf("a window that opens between two probes is told without an answer to the second\n");
    LossBoard<OnALargerBlockEachAndNoRing> board;
    auto* const                            c     = board.accepted(true, false, peerSegment);
    auto* const                            other = acceptAnother(board);
    if(c == nullptr || other == nullptr || c->rx.freeSpace() != 2048) {
        check(false, "precondition: two connections, a block of room");
        return;
    }
    c->rcvAdv     = c->rcvNxt + 2048U;
    c->lastAdvWnd = 2048;
    std::vector<std::byte>       read(2048);
    std::vector<std::byte> const half(1024);
    for(std::uint32_t const seq : {1001U, 2025U}) {
        auto arriving
          = segment(peerPort, listening, seq, c->sndNxt.value(), tcp_flag::ack, 65535, half);
        deliver(board.stack, arriving);
    }
    board.run(std::chrono::duration_cast<std::chrono::milliseconds>(Traits::tcpDelayedAck) + 1ms);
    check(c->rx.size() == 2048 && c->rcvAdv == c->rcvNxt, "precondition: the window is shut");
    auto const probe = [&] {
        board.sent.clear();
        auto asking
          = segment(peerPort, listening, 3048, c->sndNxt.value(), tcp_flag::ack, 65535, {});
        deliver(board.stack, asking);
        return board.sent.size();
    };
    check(probe() == 1 && c->rcvAdv == c->rcvNxt, "the first probe is answered: still shut");
    board.run(200ms);
    check(c->receive(std::span<std::byte>{read}).size() == 2048, "the application reads the block");
    check(probe() == 0 && board.stats().tcpOutOfWindowLimited == 1,
          "the second probe is held back");
    board.run(1ms);
    check(board.sent.size() == 1 && c->rcvAdv - c->rcvNxt == 2048,
          "the window is told with the next pass (" + std::to_string(board.sent.size())
            + " segments, " + std::to_string(c->rcvAdv - c->rcvNxt) + " octets offered)");
}

// The step itself, a buffer of one block of 1024 octets: told from 512 octets more on.
void testTheStepIsHalfTheBuffer() {
    std::printf("the step of a window update is half the buffer the queue has\n");
    for(auto const& [left, expected] :
        {
          std::pair{513U, 0U},
          std::pair{512U, 1U}
    })
    {
        LossBoard<OnABlockEachAndNoRing> board;
        auto* const                      c     = board.accepted(true, false, peerSegment);
        auto* const                      other = acceptAnother(board);
        if(c == nullptr || other == nullptr || c->rx.freeSpace() != 1024) {
            check(false, "precondition: two connections, a block of room");
            return;
        }
        c->rcvAdv     = c->rcvNxt + left;
        c->lastAdvWnd = static_cast<std::uint16_t>(left);
        c->ackDueAt.clear();
        board.sent.clear();
        board.run(300ms);
        check(board.sent.size() == expected
                && c->rcvAdv - c->rcvNxt == (expected != 0 ? 1024U : left),
              std::to_string(left) + " octets left of the offer, room for 1024: told "
                + std::to_string(board.sent.size()) + " times (" + std::to_string(expected) + ")");
    }
}

// The turn is the second connection's, whose queue has room for a segment with the two blocks the first gave back. In
// the pass that gives it, the first takes them again (Tcp::restoreReservation), before the second is told.
void testATurnWhoseRoomIsGone() {
    std::printf("a turn whose room another connection took in the same pass\n");
    LossBoard<OnASmallRingOverAnArena> board;
    auto* const                        first  = board.accepted(true, false, peerSegment);
    auto* const                        second = acceptAnother(board);
    if(first == nullptr || second == nullptr) {
        check(false, "precondition: two connections");
        return;
    }
    auto const bothWait = [&] {
        for(auto* const one : {first, second}) {
            one->rcvAdv         = one->rcvNxt;
            one->receivingUntil = FuzzClock::now() + 1h;
            one->ackDueAt.clear();
        }
        first->idleReservations();
        board.sent.clear();
    };
    bothWait();
    second->ringTurn.number = first->ringTurn.number - 1U;   // the longest without one
    check(second->rx.freeSpace() >= peerSegment,
          "precondition: room for a segment before the pass");
    board.stack.tcp.service(FuzzClock::now());
    check(second->rx.freeSpace() < peerSegment && board.sent.empty()
            && second->rcvAdv == second->rcvNxt,
          "the room is gone: nothing is sent, the last acknowledgement is not repeated ("
            + std::to_string(board.sent.size()) + " segments)");
    // The first keeps none this time: no longer one of those that reserve.
    first->portClass = PortClass::service;
    bothWait();
    board.stack.tcp.service(FuzzClock::now());
    check(second->rcvAdv - second->rcvNxt >= peerSegment && first->rcvAdv == first->rcvNxt,
          "the room is there again: the turn is still the second's");
}

enum class Acknowledgement : std::uint8_t { none, held, due };

// The turn is the second connection's, and the frame that tells it does not go: refused by the driver (Tcp::emit), or
// not built, the driver's staging ring `full`. Nothing was offered, so nothing was given: the next pass tells it, and
// the first gets none before it - for the turn alone, or with an acknowledgement `owed`. The window update looks at
// the staging ring before it asks for a frame: Tcp::sendAck finds it full only for an acknowledgement that is due.
void testARefusedTurnIsStillItsOwn(bool            full,
                                   Acknowledgement owed) {
    std::printf("a turn whose window update %s%s\n",
                full ? "finds the staging ring full" : "the driver refuses",
                owed == Acknowledgement::none   ? ""
                : owed == Acknowledgement::held ? ", an acknowledgement held"
                                                : ", an acknowledgement due");
    LossBoard<OnASmallRingRefusing> board;
    auto* const                     first  = board.accepted(true, false, peerSegment);
    auto* const                     second = acceptAnother(board);
    if(first == nullptr || second == nullptr) {
        check(false, "precondition: two connections");
        return;
    }
    for(auto* const one : {first, second}) {
        one->rcvAdv         = one->rcvNxt;
        one->receivingUntil = FuzzClock::now() + 1h;
        one->ackDueAt.clear();
        if(owed == Acknowledgement::held) {
            one->ackDueAt = FuzzClock::now() + Traits::tcpDelayedAck;
        }
        if(owed == Acknowledgement::due) { one->ackDueAt = FuzzClock::now(); }
    }
    second->ringTurn.number = first->ringTurn.number - 1U;   // the longest without one
    board.sent.clear();
    auto const refused  = board.stats().tcpSegmentsRefused;
    auto&      injector = FaultInjectorT<true>::instance();
    TxStagingRing<LossBoard<OnASmallRingRefusing>::Traits> ring{};
    if(full) {
        while(!ring.full()) { (void)ring.push({}); }
        board.stack.host.staging = &ring;
    } else {
        injector.arm(FaultKind::stageOverflow, 100);
    }
    board.stack.tcp.service(FuzzClock::now());
    injector.disarm();
    board.stack.host.staging = nullptr;
    check((board.stats().tcpSegmentsRefused != refused) != full && board.sent.empty()
            && first->rcvAdv == first->rcvNxt && second->rcvAdv == second->rcvNxt,
          "precondition: the window update does not go, nobody has room");
    board.stack.tcp.service(FuzzClock::now());
    check(second->rcvAdv - second->rcvNxt >= peerSegment && first->rcvAdv == first->rcvNxt,
          "it takes frames again: the second is told its turn, the first has none before");
}

}   // namespace

int main() {
    std::printf("TCP on a shared link receive ring: how long room offered again counts\n");
    forEachPeerShift([] {
        testTheOfferCountsForTheRoundTripsTimeout<OnARingOfFour>("a part of two segments",
                                                                 "tcpDelayedAck at least",
                                                                 Traits::tcpDelayedAck,
                                                                 true);
        testTheOfferCountsForTheRoundTripsTimeout<OnALinkRing>("a part of two segments",
                                                               "3 R, no tcpDelayedAck",
                                                               15ms,
                                                               false);
        testTheOfferCountsForTheRoundTripsTimeout<OnASmallRing>("a part of one segment",
                                                                "3 R, no tcpDelayedAck",
                                                                15ms,
                                                                false);
        testQuietOnesShareTheRing<OnTwoFrames>();
        testQuietOnesShareTheRing<OnSixFrames>();
        testALargerRingKeepsTheFloor();
        testALeftOverCountsByThePeersSegments();
        testOneThatLetsItsOffersStandHasNoPart();
        testTheAcknowledgementOfAMessageIsNoOffer();
        testATurnHoldsTheFramesItsPeerFills<OnARingForFour>(2);
        testATurnHoldsTheFramesItsPeerFills<OnSixFrames>(6);
        testASlowPassCountsALoneOneOnce();
        testOneWithARestIsToldBesideTurns();
        testAnOfferIsNotJudgedBeforeTheRingWasRead();
        testOneThatReceivesNoMoreIsNoReceiver();
        testARestLeavesRoomForATurn();
        testTheRestOfAnUnreadQueueIsOfferedLater();
        testAMessageIsKeptFreeForAWhile(2, 3);
        testAMessageIsKeptFreeForAWhile(4, 2);
        testAShortPassBehindALongOneJudgesNoOffer();
        testNoMessageIsKeptFreeForOneThatHasFinished();
        testAnEmptyQueueShortOfRoomCounts();
        testAnOfferWhoseRoomIsGoneRunsOut();
        testAnAcknowledgementHeldForATurnThatDoesNotCome();
        testARefusedOneIsTriedOnceAPass();
        testOnlyTheOneHeldForATurnGoes();
        testThePartsSecondSegmentWaitsForTheAnswer();
        testAFrameHoldsAFullSegmentOfAnyPeer();
        testOneIsCountedOnceAPass();
        testAFrameIsAlwaysFree();
        testAFrameIsFreeForWhatMayCome();
        testAMessageAfterAPause();
        testReadingIsLooking();
        testAFrameIsFreeBesideOthers();
        testReadInTimeBetweenTheFramesOfAPass();
        testOneLateLookIsNone();
        testATurnUnderWayHoldsItsFrame(2, true, false, 1);
        testATurnUnderWayHoldsItsFrame(3, false, false, 2);
        testATurnUnderWayHoldsItsFrame(2, false, true, 2);
        testNoFrameIsFreeForAFullOne();
        testTurnsGoRound();
        testOneOfferedLessThanASegmentHoldsNoPart();
        testAPeerStoppedBesideRoomIsToldWithTheNextPass();
        testOneThatIsQuietWithARestIsToldOnce();
        testEveryRestIsToldOfAWholeSegment();
        testAPartOfOneSegmentIsAStep(false);
        testAPartOfOneSegmentIsAStep(true);
        testAShutWindowOpensToAnEmptyQueue<OnABlockEach>("behind a ring of two frames");
        testAShutWindowOpensToAnEmptyQueue<OnABlockEachAndNoRing>("on a link that keeps none");
        testAShutWindowOpensToAnEmptyQueue<OnALargerBlockEachAndNoRing>("a block of 2048 octets");
        testTheStepIsHalfTheBuffer();
        testAProbeHeldBackHoldsNoWindowBack();
        testATurnWhoseRoomIsGone();
        for(auto const owed : {Acknowledgement::none, Acknowledgement::held, Acknowledgement::due})
        {
            testARefusedTurnIsStillItsOwn(false, owed);
            testARefusedTurnIsStillItsOwn(true, owed);
        }
    });

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

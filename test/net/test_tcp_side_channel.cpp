// What one connection is answered tells nothing of another: RFC 5961's challenge ACKs and the answer PAWS gives.
//
// A challenge ACK (RFC 5961 sections 3.2, 4.2 and 5.2) is a reply a sender off the path can make the stack send,
// and section 7 asks for a throttle on it. The stack had one budget for all of its connections, ten a second, and
// spent it on PAWS rejects too. That is CVE-2016-5696 (Cao et al., "Off-Path TCP Exploits: Global Rate Limit
// Considered Dangerous", USENIX Security 2016): an attacker with connections of its own empties the budget with
// challenges of its own, forges a segment into a connection it cannot see, and then counts the challenges its own
// connections draw - one fewer when the forged segment drew one, so its guess was right: the four-tuple, a sequence
// number in the window, an acknowledgement in range, a timestamp below TS.Recent. Each test of the first group
// makes that attack with one kind of segment, once with a guess that hits and once with one that misses, and holds
// the attacker's counts equal - and makes it on the one budget the connections still share, the reset for a segment
// to no connection, with a reset in the window or outside it. The limit that replaced the budget - one answer a connection, and a handshake, each
// tcpOutOfWindowAckInterval, shared with the answer to a segment outside the window, as Linux's
// tcp_send_challenge_ack asks __tcp_oow_rate_limited with the socket's last_oow_ack_time - is held to its exact
// counts in the group after, and the answers PAWS gives (Linux's tcp_validate_incoming) in the last - with the
// band in which a repeat behind Last.ACK.sent may set TS.Recent, which a sender off the path guesses within too.
//
// The interval is spelled 500 ms here: tcpOutOfWindowAckInterval's default, Linux's tcp_invalid_ratelimit (HZ/2,
// tcp_ipv4.c tcp_sk_init).

#include "TcpTestHelpers.hpp"

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <map>
#include <span>
#include <string>
#include <string_view>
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
    std::printf("  %-100s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

constexpr std::uint16_t listening         = 8080;
constexpr std::uint16_t victimPort        = 40000;
constexpr std::uint16_t firstAttackerPort = 40001;
// The peer's initial sequence number on every connection here: its data begins at 1001.
constexpr std::uint32_t peerIss = 1000;
// The peer's timestamp clock when it opens a connection.
constexpr std::uint32_t peerClock = 70000;

using Counts = std::map<std::string, std::uint32_t, std::less<>>;

struct Board {
    NetFuzz::NullLink link;

    Board() {
        FuzzClock::reset();
        link.stack.host.secret = NetFuzz::testKey(0x5c5c + keySalt);
        meet(link.stack);
        (void)link.stack.tcpListen(listening);
        link.keepFrames = true;
    }

    Board(Board const&)            = delete;
    Board& operator=(Board const&) = delete;

    [[nodiscard]] auto& stack() { return link.stack; }

    void tick(std::chrono::milliseconds by) { link.tick(by); }

    // Frames to `port` since frame number `from`.
    [[nodiscard]] std::size_t answersTo(std::uint16_t port,
                                        std::size_t   from) const {
        std::size_t n = 0;
        for(std::size_t i = from; i < link.frames.size(); ++i) {
            auto const s = lastTcpSegment(link.frames[i]);
            if(s && s->dport == port) { ++n; }
        }
        return n;
    }

    // Read by name: the test builds against a stack that has other counters too.
    [[nodiscard]] Counts counted() {
        Counts all;
        link.stack.host.stats.forEach([&](std::string_view name, std::uint32_t value) {
            all.emplace(std::string{name}, value);
        });
        return all;
    }

    // How far `name` moved since `before`; a name the stack does not count reads as never moving.
    [[nodiscard]] std::uint32_t moved(Counts const&    before,
                                      std::string_view name) {
        auto const now   = counted();
        auto const later = now.find(name);
        auto const then  = before.find(name);
        if(later == now.end() || then == before.end()) { return 0; }
        return later->second - then->second;
    }
};

// A segment of the peer's carrying the timestamp option (RFC 7323 section 3.2: two NOPs, kind 8, length 10).
[[nodiscard]] std::vector<std::byte> stamped(std::uint16_t              sport,
                                             std::uint32_t              seq,
                                             std::uint32_t              acknowledgment,
                                             std::uint8_t               flags,
                                             std::uint32_t              tsVal,
                                             std::uint32_t              tsEcr,
                                             std::span<std::byte const> payload = {}) {
    std::vector<std::byte> option{std::byte{1}, std::byte{1}, std::byte{8}, std::byte{10}};
    for(std::uint32_t const value : {tsVal, tsEcr}) {
        for(int shift = 24; shift >= 0; shift -= 8) {
            option.push_back(static_cast<std::byte>((value >> shift) & 0xffU));
        }
    }
    return segmentWithOptions(sport,
                              listening,
                              seq,
                              acknowledgment,
                              flags,
                              65535,
                              std::span<std::byte const>{option},
                              payload);
}

// A connection the peer opens from `port`, with timestamps on both sides (TS.Recent: clock + 1, the third step's),
// or without.
template<typename Stack>
auto* open(Stack&        stack,
           std::uint16_t port,
           bool          timestamps,
           std::uint32_t clock = peerClock) {
    if(!timestamps) { return establish(stack, listening, port, peerIss); }
    auto syn = stamped(port, peerIss, 0, tcp_flag::syn, clock, 0);
    deliver(stack, syn);
    auto const* half = findHalfOpen(stack, port, listening);
    if(half == nullptr) { return findConn(stack, port, listening); }
    auto third = stamped(port, peerIss + 1, (half->iss + 1U).value(), tcp_flag::ack, clock + 1, 0);
    deliver(stack, third);
    return findConn(stack, port, listening);
}

// ---- the attack ------------------------------------------------------------------------------------------------

// What the attacker does to its own connection, or to the one it cannot see: build a segment for the connection
// from `port` as it stands.
using Forge = std::function<std::vector<std::byte>(Board&, std::uint16_t port)>;

// The attacker holds every connection slot the victim leaves: a budget the connections share, however it is
// counted, leaks once the attacker's own connections can spend it all, and a limit of one answer a connection - the
// stack's whole output a turn - is what each of them is held to.
constexpr std::size_t attackers = NetFuzz::FuzzTraits::tcpConnections - 1;

[[nodiscard]] std::uint16_t attackerPort(std::size_t which) {
    return static_cast<std::uint16_t>(firstAttackerPort + which);
}

// One round: a fresh board with the victim's connection and the attacker's; the attacker's own segments, more in
// one instant than any budget a stack keeps; a pause longer than one connection's interval; the forged segment
// into the victim's connection; the attacker's own again. Returns how many of those last ones were answered.
std::size_t attackersCount(bool         timestamps,
                           Forge const& forged,
                           Forge const& own,
                           bool&        victimStands) {
    Board board;
    auto* victim = open(board.stack(), victimPort, timestamps);
    victimStands = victim != nullptr;
    for(std::size_t a = 0; a < attackers; ++a) {
        victimStands = victimStands && open(board.stack(), attackerPort(a), timestamps) != nullptr;
    }
    if(!victimStands) { return 0; }
    board.tick(2s);
    constexpr int many  = 64;
    auto const    flood = [&] {
        for(std::size_t a = 0; a < attackers; ++a) {
            for(int i = 0; i < many; ++i) {
                auto mine = own(board, attackerPort(a));
                deliver(board.stack(), mine);
            }
        }
    };
    flood();
    board.tick(600ms);
    auto guess = forged(board, victimPort);
    deliver(board.stack(), guess);
    std::size_t const from = board.link.frames.size();
    flood();
    victimStands         = victim->state == TcpState::established;
    std::size_t answered = 0;
    for(std::size_t a = 0; a < attackers; ++a) {
        answered += board.answersTo(attackerPort(a), from);
    }
    return answered;
}

void theAttack(char const*  kind,
               bool         timestamps,
               Forge const& hit,
               Forge const& miss,
               Forge const& own) {
    bool              hitStands  = false;
    bool              missStands = false;
    std::size_t const afterAHit  = attackersCount(timestamps, hit, own, hitStands);
    std::size_t const afterAMiss = attackersCount(timestamps, miss, own, missStands);
    check(hitStands && missStands,
          std::string{"precondition ("} + kind + "): the victim's connection stands either way");
    check(
      afterAHit == afterAMiss && afterAHit == attackers,
      std::string{kind}
        + ": each of the attacker's connections is answered once whether its guess hit or not "
          "(hit: "
        + std::to_string(afterAHit) + ", miss: " + std::to_string(afterAMiss) + ")");
}

// Where the connection from `port` is in the peer's sequence space and in ours.
template<typename Conn>
[[nodiscard]] std::uint32_t next(Conn const* c) {
    return asPeerCounts(c->rcvNxt);
}

void testAResetInTheWindowTellsNothing() {
    std::printf("a forged reset: in the victim's window or not (RFC 5961 section 3.2)\n");
    auto const resetAt = [](std::uint32_t offset) {
        return Forge{[offset](Board& board, std::uint16_t port) {
            auto const* c = findConn(board.stack(), port, listening);
            return segment(port, listening, next(c) + offset, 0, tcp_flag::rst, 0);
        }};
    };
    theAttack("a reset", false, resetAt(10), resetAt(200'000), resetAt(10));
}

void testASynTellsNothingOfTheFourTuple() {
    std::printf("a forged SYN: on the victim's four-tuple or on none (RFC 5961 section 4.2)\n");
    Forge const synOn = [](Board& board, std::uint16_t port) {
        auto const* c = findConn(board.stack(), port, listening);
        return segment(port, listening, next(c) + 7, 0, tcp_flag::syn, 4096);
    };
    // The port guessed wrong: a SYN to the listener from a port with no connection - a handshake of its own.
    Forge const synOff = [](Board&, std::uint16_t) {
        return segment(victimPort + 100, listening, 5000, 0, tcp_flag::syn, 4096);
    };
    theAttack("a SYN", false, synOn, synOff, synOn);
}

void testABadAcknowledgementTellsNothingOfTheWindow() {
    std::printf(
      "a forged acknowledgement of what was never sent: in the victim's window or not (RFC 5961 "
      "5.2)\n");
    auto const badAckAt = [](std::uint32_t offset) {
        return Forge{[offset](Board& board, std::uint16_t port) {
            auto const* c = findConn(board.stack(), port, listening);
            return segment(port,
                           listening,
                           next(c) + offset,
                           (c->sndNxt + 100'000U).value(),
                           tcp_flag::ack,
                           4096);
        }};
    };
    theAttack("an unacceptable acknowledgement",
              false,
              badAckAt(0),
              badAckAt(200'000),
              badAckAt(0));
}

void testATimestampBelowTsRecentTellsNothing() {
    std::printf("a forged timestamp: below the victim's TS.Recent or not (RFC 7323 section 5.3)\n");
    auto const ackStamped = [](std::int32_t fromRecent) {
        return Forge{[fromRecent](Board& board, std::uint16_t port) {
            auto const* c = findConn(board.stack(), port, listening);
            return stamped(port,
                           next(c),
                           c->sndNxt.value(),
                           tcp_flag::ack,
                           c->ts.recent.value() + static_cast<std::uint32_t>(fromRecent),
                           0);
        }};
    };
    theAttack("a timestamp", true, ackStamped(-1000), ackStamped(1000), ackStamped(-1000));
}

// A segment without the ACK bit: outside the window it is answered (RFC 9293 section 3.10.7.4, first), inside it
// dropped unanswered (fifth). The answer goes to the peer and is the connection's own: the attacker counts the same.
void testASegmentWithoutTheAckBitTellsNothingOfTheWindow() {
    std::printf("a forged segment without the ACK bit: outside the victim's window or in it\n");
    auto const bareAt = [](std::uint32_t offset) {
        return Forge{[offset](Board& board, std::uint16_t port) {
            auto const* c = findConn(board.stack(), port, listening);
            return segment(port, listening, next(c) + offset, 0, 0, 4096);
        }};
    };
    theAttack("a segment without the ACK bit", false, bareAt(200'000), bareAt(0), bareAt(200'000));
}

// The budget the connections do share - the reset for a segment to no connection, tcpResetRate - read the same way:
// the attacker spends it with segments of its own to a port nobody listens on, waits until it has earned one reset
// back, forges a reset into the victim's connection and asks once more. A connection's own answer never comes out of
// that budget, so the attacker's last segment draws its reset whether the forged one landed in the window or not.
// FreeBSD charges the budget for each challenge too (tcp_challenge_ack_check: badport_bandlim) and leaks exactly
// that. What the budget does tell - whether the four-tuple has a connection at all - is still open (Security.md).
constexpr std::uint16_t closedPort  = 9;
constexpr std::uint16_t probingPort = 39000;

std::size_t resetsAfter(Forge const& forged,
                        bool&        victimStands) {
    Board board;
    auto* victim = open(board.stack(), victimPort, false);
    victimStands = victim != nullptr;
    if(!victimStands) { return 0; }
    board.tick(2s);
    for(int i = 0; i < 2 * static_cast<int>(NetFuzz::FuzzTraits::tcpResetRate.count); ++i) {
        auto s = segment(static_cast<std::uint16_t>(probingPort + 1 + i),
                         closedPort,
                         1,
                         1,
                         tcp_flag::ack,
                         4096);
        deliver(board.stack(), s);
    }
    board.tick(std::chrono::milliseconds{1000 / NetFuzz::FuzzTraits::tcpResetRate.count});
    auto guess = forged(board, victimPort);
    deliver(board.stack(), guess);
    std::size_t const from  = board.link.frames.size();
    auto              probe = segment(probingPort, closedPort, 1, 1, tcp_flag::ack, 4096);
    deliver(board.stack(), probe);
    victimStands = victim->state == TcpState::established;
    return board.answersTo(probingPort, from);
}

void testTheResetBudgetTellsNothingOfTheWindow() {
    std::printf("the reset budget: a forged reset in the victim's window or not\n");
    auto const resetAt = [](std::uint32_t offset) {
        return Forge{[offset](Board& board, std::uint16_t port) {
            auto const* c = findConn(board.stack(), port, listening);
            return segment(port, listening, next(c) + offset, 0, tcp_flag::rst, 0);
        }};
    };
    bool              hitStands  = false;
    bool              missStands = false;
    std::size_t const afterAHit  = resetsAfter(resetAt(10), hitStands);
    std::size_t const afterAMiss = resetsAfter(resetAt(200'000), missStands);
    check(hitStands && missStands,
          "precondition (the reset budget): the victim's connection stands");
    check(
      afterAHit == afterAMiss && afterAHit == 1,
      "the attacker's last segment to a closed port draws its reset whether the guess hit or not "
      "(hit: "
        + std::to_string(afterAHit) + ", miss: " + std::to_string(afterAMiss) + ")");
}

// ---- the limit ---------------------------------------------------------------------------------------------------

// Every kind of challenge and the answer to a segment outside the window share one time a connection: what one
// was answered holds back the others for the interval, and only on that connection.
void testOneAnswerAConnectionEachInterval() {
    std::printf("one answer a connection each 500 ms, whatever earned it\n");
    Board board;
    auto* c     = open(board.stack(), victimPort, false);
    auto* other = open(board.stack(), firstAttackerPort, false);
    check(c != nullptr && other != nullptr, "precondition: two connections");
    if(c == nullptr || other == nullptr) { return; }
    board.tick(2s);
    auto const reset = [&](std::uint16_t port) {
        auto s = segment(port,
                         listening,
                         next(findConn(board.stack(), port, listening)) + 10,
                         0,
                         tcp_flag::rst,
                         0);
        deliver(board.stack(), s);
    };
    auto const syn = [&] {
        auto s = segment(victimPort, listening, next(c) + 3, 0, tcp_flag::syn, 4096);
        deliver(board.stack(), s);
    };
    auto const badAck = [&] {
        auto s = segment(victimPort,
                         listening,
                         next(c),
                         (c->sndNxt + 100'000U).value(),
                         tcp_flag::ack,
                         4096);
        deliver(board.stack(), s);
    };
    auto const outside = [&] {
        auto s = segment(victimPort,
                         listening,
                         next(c) + 200'000,
                         c->sndNxt.value(),
                         tcp_flag::ack,
                         4096);
        deliver(board.stack(), s);
    };

    auto before = board.counted();
    reset(victimPort);
    check(board.moved(before, "tcp_challenge_acks") == 1, "a reset in the window: challenged");
    board.tick(100ms);
    before = board.counted();
    syn();
    badAck();
    outside();
    check(board.moved(before, "tcp_challenge_acks") == 0
            && board.moved(before, "tcp_challenge_acks_skipped") == 2
            && board.moved(before, "tcp_out_of_window_limited") == 1,
          "100 ms on, a SYN, an unacceptable acknowledgement and an empty segment outside the "
          "window: none "
          "answered, each counted");
    before = board.counted();
    reset(firstAttackerPort);
    check(board.moved(before, "tcp_challenge_acks") == 1,
          "a reset in the other connection's window in the same instant: challenged");
    board.tick(399ms);
    before = board.counted();
    syn();
    check(board.moved(before, "tcp_challenge_acks_skipped") == 1,
          "499 ms after the challenge: not yet");
    board.tick(1ms);
    before = board.counted();
    outside();
    check(board.moved(before, "tcp_out_of_window_limited") == 0
            && board.moved(before, "tcp_rx_empty_out_of_window") == 1,
          "500 ms after it: the empty segment outside the window is answered");
    before = board.counted();
    badAck();
    check(board.moved(before, "tcp_challenge_acks_skipped") == 1
            && board.moved(before, "tcp_bad_ack_dropped") == 1,
          "and holds back the challenge of an unacceptable acknowledgement in the same instant");
    board.tick(500ms);
    before = board.counted();
    syn();
    check(board.moved(before, "tcp_challenge_acks") == 1, "500 ms on: a SYN is challenged");
    check(c->state == TcpState::established && other->state == TcpState::established,
          "both connections stand throughout");
}

// Octets on a segment that earns a challenge do not buy it an answer: Linux's tcp_send_challenge_ack asks
// __tcp_oow_rate_limited itself, without tcp_oow_rate_limited's exception for data ("so that an RST carrying
// payload cannot bypass the per-request rate limit", tcp_reqsk_send_challenge_ack) - only the answer to a segment
// outside the window is owed whatever octets it carries.
void testOctetsBuyAChallengeNothing() {
    std::printf("a challenge for a segment with octets is limited all the same\n");
    Board board;
    auto* c = open(board.stack(), victimPort, false);
    check(c != nullptr, "precondition: a connection");
    if(c == nullptr) { return; }
    board.tick(2s);
    std::vector<std::byte> const octets(10, std::byte{0x5a});
    auto                         before = board.counted();
    for(int i = 0; i < 2; ++i) {
        auto s = segment(victimPort,
                         listening,
                         next(c) + 10,
                         0,
                         tcp_flag::rst,
                         0,
                         std::span<std::byte const>{octets});
        deliver(board.stack(), s);
    }
    check(board.moved(before, "tcp_challenge_acks") == 1
            && board.moved(before, "tcp_challenge_acks_skipped") == 1,
          "two resets with octets in one instant: one challenge");
    board.tick(500ms);
    before = board.counted();
    for(int i = 0; i < 2; ++i) {
        auto s = segment(victimPort,
                         listening,
                         next(c),
                         (c->sndNxt + 100'000U).value(),
                         tcp_flag::ack | tcp_flag::psh,
                         4096,
                         std::span<std::byte const>{octets});
        deliver(board.stack(), s);
    }
    check(board.moved(before, "tcp_challenge_acks") == 1
            && board.moved(before, "tcp_challenge_acks_skipped") == 1 && c->available() == 0,
          "two data segments acknowledging what was never sent: one challenge, nothing taken");
    board.tick(500ms);
    before                 = board.counted();
    std::size_t const from = board.link.frames.size();
    for(int i = 0; i < 2; ++i) {
        auto s = segment(victimPort,
                         listening,
                         next(c) + 200'000,
                         c->sndNxt.value(),
                         tcp_flag::ack | tcp_flag::psh,
                         4096,
                         std::span<std::byte const>{octets});
        deliver(board.stack(), s);
    }
    check(board.answersTo(victimPort, from) == 2
            && board.moved(before, "tcp_out_of_window_limited") == 0,
          "while two data segments outside the window are both answered");
    // And those answers spend nothing of the connection's limit: tcp_oow_rate_limited returns before
    // __tcp_oow_rate_limited for data without a SYN, so last_oow_ack_time stays where the challenge put it.
    before     = board.counted();
    auto reset = segment(victimPort, listening, next(c) + 10, 0, tcp_flag::rst, 0);
    deliver(board.stack(), reset);
    check(
      board.moved(before, "tcp_challenge_acks") == 1,
      "and a reset in the window in that instant is challenged: answering octets spent nothing");
}

// ---- what PAWS answers ---------------------------------------------------------------------------------------------

// RFC 7323 section 5.3, R1: a segment whose timestamp is older than TS.Recent "is not acceptable. Send an
// acknowledgment in reply ... and drop the segment" - as Linux's tcp_validate_incoming answers it: a SYN with a
// challenge (syn_challenge), an acknowledgement alone from behind RCV.NXT not at all (tcp_disordered_ack_check:
// "Old ACK are common ... do not send a dupack"), anything else with a duplicate acknowledgement, at most one a
// connection each interval when it carries nothing (tcp_oow_rate_limited). None of them a challenge ACK.
void testWhatPawsAnswers() {
    std::printf("the answers to a segment PAWS refuses (RFC 7323 section 5.3)\n");
    Board board;
    auto* c = open(board.stack(), victimPort, true);
    check(c != nullptr && c->ts.ok && c->ts.haveRecent,
          "precondition: a connection with timestamps");
    if(c == nullptr || !c->ts.ok) { return; }
    board.tick(2s);
    std::uint32_t const old      = c->ts.recent.value() - 1000;
    auto const          rcvNxt   = next(c);
    auto const          answered = [&](std::vector<std::byte> s) {
        std::size_t const from = board.link.frames.size();
        deliver(board.stack(), s);
        return board.answersTo(victimPort, from);
    };

    auto before = board.counted();
    check(answered(stamped(victimPort, rcvNxt - 1, c->sndNxt.value(), tcp_flag::ack, old, 0)) == 0
            && board.moved(before, "tcp_paws_dropped") == 1,
          "an old acknowledgement from behind RCV.NXT: dropped, not answered");
    before = board.counted();
    check(answered(stamped(victimPort, rcvNxt, c->sndNxt.value(), tcp_flag::ack, old, 0)) == 1
            && board.moved(before, "tcp_paws_dropped") == 1
            && board.moved(before, "tcp_challenge_acks") == 0,
          "one at RCV.NXT: answered with an acknowledgement, no challenge");
    before = board.counted();
    check(answered(stamped(victimPort, rcvNxt, c->sndNxt.value(), tcp_flag::ack, old, 0)) == 0
            && board.moved(before, "tcp_out_of_window_limited") == 1,
          "another in the same instant: held back, counted");
    std::vector<std::byte> const octets(10, std::byte{0x33});
    before = board.counted();
    check(answered(stamped(victimPort,
                           rcvNxt,
                           c->sndNxt.value(),
                           tcp_flag::ack | tcp_flag::psh,
                           old,
                           0,
                           std::span<std::byte const>{octets}))
              == 1
            && answered(stamped(victimPort,
                                rcvNxt,
                                c->sndNxt.value(),
                                tcp_flag::ack | tcp_flag::psh,
                                old,
                                0,
                                std::span<std::byte const>{octets}))
                 == 1
            && board.moved(before, "tcp_paws_dropped") == 2 && c->available() == 0,
          "two with octets in that instant: both answered, neither taken");
    before = board.counted();
    check(answered(
            stamped(victimPort, rcvNxt, c->sndNxt.value(), tcp_flag::ack | tcp_flag::fin, old, 0))
              == 1
            && !c->peerClosed,
          "a FIN alone: answered, not taken");
    board.tick(500ms);
    before = board.counted();
    check(answered(stamped(victimPort, rcvNxt - 1, c->sndNxt.value(), tcp_flag::ack, old, 0)) == 0
            && board.moved(before, "tcp_paws_dropped") == 1
            && board.moved(before, "tcp_out_of_window_limited") == 0,
          "an old acknowledgement from behind RCV.NXT with the interval over: still not answered");
    before = board.counted();
    check(answered(stamped(victimPort, rcvNxt + 5, 0, tcp_flag::syn, old, 0)) == 1
            && board.moved(before, "tcp_challenge_acks") == 1,
          "a SYN with an old timestamp: a challenge ACK (RFC 5961 section 4.2)");
    check(c->state == TcpState::established && c->ts.recent.value() == old + 1000,
          "the connection stands and TS.Recent is unmoved");
}

// Behind RCV.NXT only an acknowledgement alone goes unanswered: tcp_disordered_ack_check returns PAWS_ACK for a pure
// ACK (seq == end_seq) only, so a repeat of octets already taken, or of the FIN, with an old timestamp gets
// tcp_send_dupack - not limited, data without a SYN (tcp_oow_rate_limited). And "behind" is before(seq, rcv_nxt): an
// old acknowledgement between RCV.WUP and RCV.NXT, while ours of the octets taken is still delayed, is not answered
// either.
void testWhatPawsAnswersBehindRcvNxt() {
    std::printf(
      "the answers to a segment behind RCV.NXT that PAWS refuses (RFC 7323 section 5.3)\n");
    Board board;
    auto* c = open(board.stack(), victimPort, true);
    check(c != nullptr && c->ts.ok && c->ts.haveRecent,
          "precondition: a connection with timestamps");
    if(c == nullptr || !c->ts.ok) { return; }
    board.tick(2s);
    auto const answered = [&](std::vector<std::byte> s) {
        std::size_t const from = board.link.frames.size();
        deliver(board.stack(), s);
        return board.answersTo(victimPort, from);
    };
    std::uint32_t const          fresh = c->ts.recent.value() + 10;
    std::uint32_t const          old   = fresh - 1000;
    std::uint32_t const          first = next(c);
    std::vector<std::byte> const octets(10, std::byte{0x44});
    check(answered(stamped(victimPort,
                           first,
                           c->sndNxt.value(),
                           tcp_flag::ack,
                           fresh,
                           0,
                           std::span<std::byte const>{octets}))
              == 0
            && c->available() == octets.size() && next(c) == first + 10
            && asPeerCounts(c->rcvWup) == first && c->ts.recent.value() == fresh,
          "precondition: ten octets taken, their acknowledgement delayed (RCV.WUP behind RCV.NXT)");

    auto before = board.counted();
    check(answered(stamped(victimPort, first, c->sndNxt.value(), tcp_flag::ack, old, 0)) == 0
            && board.moved(before, "tcp_paws_dropped") == 1,
          "an old acknowledgement at RCV.WUP, behind RCV.NXT: dropped, not answered");
    board.tick(1s);
    before = board.counted();
    check(answered(stamped(victimPort,
                           first,
                           c->sndNxt.value(),
                           tcp_flag::ack | tcp_flag::psh,
                           old,
                           0,
                           std::span<std::byte const>{octets}))
              == 1
            && answered(stamped(victimPort,
                                first,
                                c->sndNxt.value(),
                                tcp_flag::ack | tcp_flag::psh,
                                old,
                                0,
                                std::span<std::byte const>{octets}))
                 == 1
            && board.moved(before, "tcp_paws_dropped") == 2 && c->available() == octets.size(),
          "the ten octets again with an old timestamp, twice in one instant: both answered");
    auto fin
      = stamped(victimPort, first + 10, c->sndNxt.value(), tcp_flag::ack | tcp_flag::fin, fresh, 0);
    deliver(board.stack(), fin);
    board.tick(1s);
    check(c->peerClosed && next(c) == first + 11, "precondition: the peer's FIN taken");
    before = board.counted();
    check(
      answered(
        stamped(victimPort, first + 10, c->sndNxt.value(), tcp_flag::ack | tcp_flag::fin, old, 0))
          == 1
        && answered(stamped(victimPort,
                            first + 10,
                            c->sndNxt.value(),
                            tcp_flag::ack | tcp_flag::fin,
                            old,
                            0))
             == 1
        && board.moved(before, "tcp_paws_dropped") == 2,
      "the FIN again with an old timestamp, twice in one instant: both answered");
}

// Two acknowledgements of the peer's overtaken on the way: the newer one is taken, and the older one - between the old
// SND.UNA and the new, at RCV.NXT, its timestamp older than TS.Recent - is refused. Linux v6.12 answers it
// (net/ipv4/tcp_input.c, tcp_validate_incoming: tcp_disordered_ack spares only a duplicate of SND.UNA, "ack ==
// tp->snd_una", so tcp_paws_discard is true and tcp_send_dupack acknowledges): one acknowledgement, no more, with what
// was said before - also when the stack said it an instant ago.
void testWhatPawsAnswersAnOvertakenAcknowledgement() {
    std::printf("the answer to an acknowledgement a newer one overtook (RFC 7323 section 5.3)\n");
    Board board;
    auto* c = open(board.stack(), victimPort, true);
    check(c != nullptr && c->ts.ok && c->ts.haveRecent,
          "precondition: a connection with timestamps");
    if(c == nullptr || !c->ts.ok) { return; }
    std::uint32_t const          una = c->sndUna.value();
    std::vector<std::byte> const out(200, std::byte{0x55});
    (void)c->send(out);
    board.stack().tcp.service(FuzzClock::now());
    check(c->sndNxt.value() == una + 200, "precondition: two hundred octets in flight");
    std::uint32_t const clock    = c->ts.recent.value();
    std::uint32_t const rcvNxt   = next(c);
    auto const          answered = [&](std::vector<std::byte> s) {
        std::size_t const from = board.link.frames.size();
        deliver(board.stack(), s);
        return board.answersTo(victimPort, from);
    };
    check(answered(stamped(victimPort, rcvNxt, una + 120, tcp_flag::ack, clock + 20, 0)) == 0
            && c->sndUna.value() == una + 120 && c->ts.recent.value() == clock + 20,
          "the newer acknowledgement: taken, not answered");
    auto const before = board.counted();
    check(answered(stamped(victimPort, rcvNxt, una + 60, tcp_flag::ack, clock + 10, 0)) == 1
            && board.moved(before, "tcp_paws_dropped") == 1
            && board.moved(before, "tcp_challenge_acks") == 0,
          "the older one behind it: refused, and answered once");
    auto const answer = lastTcpSegment(board.link.frames.back());
    check(answer && answer->seq == una + 200 && answer->ack == rcvNxt && answer->payloadSize == 0
            && answer->flags == tcp_flag::ack,
          "  with an acknowledgement of what was taken");
    check(c->sndUna.value() == una + 120 && c->ts.recent.value() == clock + 20,
          "  and it moved neither SND.UNA nor TS.Recent");
}

// RFC 7323 section 4.3 rule (2) and appendix H (f)(1) take the TSval of a repeat that ends behind Last.ACK.sent
// (Tcp::recordRepeat), and a sender who knows only the four-tuple sets TS.Recent that way wherever it guesses one
// right - PAWS then drops the peer's real segments as old. So only within one segment behind Last.ACK.sent, the
// segment of the link and the family (Tcp::linkMss: IPv6's fixed header is forty octets where IPv4's is twenty),
// the band in which a segment of that size that reaches Last.ACK.sent records already. And never one without the
// option: the peer's clock here is in the upper half of the space, where the TSval zero such a segment reads as is
// not behind TS.Recent - recorded, it made every real segment of the peer look old.
void testARepeatRecordsOnlyWithinASegmentOfTheLink() {
    std::printf(
      "a repeat behind Last.ACK.sent records its timestamp within a segment of the link only\n");
    Board board;
    auto* c = open(board.stack(), victimPort, true, 0x9000'0000U);
    check(c != nullptr && c->ts.ok && c->ts.haveRecent,
          "precondition: a connection with timestamps");
    if(c == nullptr || !c->ts.ok) { return; }
    board.tick(2s);
    std::uint32_t const          fresh = c->ts.recent.value() + 10;
    std::uint32_t const          first = next(c);
    std::vector<std::byte> const octets(1000, std::byte{0x55});
    std::size_t                  read = 0;
    for(std::uint32_t const at : {first, first + 1000}) {
        auto s = stamped(victimPort,
                         at,
                         c->sndNxt.value(),
                         tcp_flag::ack | tcp_flag::psh,
                         fresh,
                         0,
                         std::span<std::byte const>{octets});
        deliver(board.stack(), s);
        // Read, so that the next thousand fit the board's receive buffer.
        board.tick(1s);
        std::vector<std::byte> into(octets.size());
        read += c->receive(std::span<std::byte>{into}).size();
    }
    std::uint32_t const lastAckSent = first + 2000;
    check(asPeerCounts(c->rcvWup) == lastAckSent && next(c) == lastAckSent
            && c->ts.recent.value() == fresh && read == 2 * octets.size(),
          "precondition: two thousand octets taken, acknowledged and read");
    auto const repeat = [&](std::uint32_t behind, std::uint32_t tsVal) {
        auto s = stamped(victimPort,
                         lastAckSent - behind,
                         c->sndNxt.value(),
                         tcp_flag::ack | tcp_flag::psh,
                         tsVal,
                         0,
                         std::span<std::byte const>{octets}.first(100));
        deliver(board.stack(), s);
    };
    repeat(ourMss() + 1U, fresh + 100);
    check(c->ts.recent.value() == fresh,
          "a repeat that starts one octet more than the link's segment behind records nothing");
    repeat(ourMss(), fresh + 200);
    check(
      c->ts.recent.value() == fresh + 200 && c->available() == 0,
      "one that starts the link's segment behind records its TSval, its octets not taken twice");
    std::uint32_t const recent = c->ts.recent.value();
    auto                bare   = segmentWithOptions(victimPort,
                                                    listening,
                                                    lastAckSent - 200,
                                                    c->sndNxt.value(),
                                                    tcp_flag::ack | tcp_flag::psh,
                                                    65535,
                                                    {},
                                                    std::span<std::byte const>{octets}.first(100));
    deliver(board.stack(), bare);
    check(c->ts.recent.value() == recent && c->state == TcpState::established,
          "one without the timestamp option, wholly behind, records nothing");
}

}   // namespace

int main() {
    forEachPeerShiftAndFamily([] {
        testAResetInTheWindowTellsNothing();
        testASynTellsNothingOfTheFourTuple();
        testABadAcknowledgementTellsNothingOfTheWindow();
        testATimestampBelowTsRecentTellsNothing();
        testASegmentWithoutTheAckBitTellsNothingOfTheWindow();
        testTheResetBudgetTellsNothingOfTheWindow();
        testOneAnswerAConnectionEachInterval();
        testOctetsBuyAChallengeNothing();
        testWhatPawsAnswers();
        testWhatPawsAnswersBehindRcvNxt();
        testWhatPawsAnswersAnOvertakenAcknowledgement();
        testARepeatRecordsOnlyWithinASegmentOfTheLink();
    });

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("all checks passed\n");
    return 0;
}

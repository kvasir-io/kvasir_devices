// The SNTP client's reply path - an unauthenticated UDP protocol whose answer
// sets the device's idea of what year it is.
//
// test_dns_sntp.cpp already covers the arithmetic helpers and checks that a
// query goes out. What it never does is deliver a REPLY, so `on_reply` - which
// is the whole validation surface, and the only thing standing between a
// stranger on the link and the device's wall clock - had no coverage at all.
// That is why this file exists separately.
//
// The harness answers the way a real server does: it reads the query off the
// wire, echoes the originate timestamp out of it, and sends the reply back to
// the ephemeral port the query came from. Nothing is called directly, so what
// is tested is what a machine on the network can actually provoke.

#include "HostEnvironment.hpp"
#include "kvasir/Net/Sntp.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

using namespace Kvasir::Net;
using NetFuzz::FuzzClock;
using NetFuzz::FuzzTraits;
using namespace std::chrono_literals;

namespace {

int failures = 0;
int checks   = 0;

void check(bool               ok,
           std::string const& what) {
    ++checks;
    std::printf("  %-72s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

using Stack = NetFuzz::NullLink::Stack;

Ipv4Address const ourIp{"192.0.2.50"};
Ipv4Address const serverIp{"192.0.2.1"};
Ipv4Address const strangerIp{"192.0.2.9"};
MacAddress const  ourMac{"02:00:00:00:00:01"};
MacAddress const  serverMac{"02:00:00:00:00:aa"};

NtpTimestamp later(NtpTimestamp              stamp,
                   std::chrono::milliseconds by) {
    // Seconds and the sub-second remainder separately: `(millis << 32)`
    // overflows past about 2^31 ms, and the lead from a boot-relative clock to
    // 2026 is 4e12 ms.
    auto const whole = by.count() / 1000;
    auto const rem   = by.count() % 1000;
    auto       fixed = (static_cast<std::uint64_t>(stamp.seconds) << 32) | stamp.fraction;
    fixed += static_cast<std::uint64_t>(whole) << 32;
    fixed += static_cast<std::uint64_t>((rem << 32) / 1000);
    return NtpTimestamp{static_cast<std::uint32_t>(fixed >> 32),
                        static_cast<std::uint32_t>(fixed & 0xffffffffU)};
}

// Everything a server chooses when it answers - which is to say, every lever an
// attacker who can reach the port also has.
struct ReplyOptions {
    std::uint8_t leapIndicator = 0;
    std::uint8_t version       = 4;
    std::uint8_t mode          = 4;   // server
    std::uint8_t stratum       = 2;
    bool         echoOriginate = true;
    NtpTimestamp forgedOriginate{};
    bool         zeroTransmit = false;
    bool         zeroReceive  = false;
    // From our clock, which counts from boot, to the server's: a day in 2026 and 5 s. A lead of a few seconds
    // would be a server in 1900, whose seconds field RFC 4330 section 3 reads as after 2036.
    std::chrono::milliseconds serverLead = std::chrono::seconds{3'995'914'005LL};
    std::chrono::milliseconds processing = 1ms;
    std::size_t               truncateTo = 0;
    Ipv4Address               source     = serverIp;
    std::uint16_t             sourcePort = 123;
    // Reference identifier (bytes 12..15): a kiss-o'-death code for stratum 0.
    std::array<char, 4> referenceId{'\0', '\0', '\0', '\0'};
};

struct Board {
    NetFuzz::NullLink                        link;
    SntpClient<Stack, FuzzClock, FuzzTraits> sntp{link.stack};

    Board(Board const&)            = delete;
    Board& operator=(Board const&) = delete;

    Board() {
        FuzzClock::reset();
        link.stack.host.secret = NetFuzz::testKey(0x5117);
        link.stack.arp.insert(serverIp, serverMac, FuzzClock::now());
        link.stack.arp.insert(strangerIp, serverMac, FuzzClock::now());
        // The server answers the stack's questions for its address, a test of minutes long.
        link.neighbors.answerFor(IpAddr{serverIp}, serverMac);
        link.neighbors.answerFor(IpAddr{strangerIp}, serverMac);
        sntp.setServer(IpAddr{serverIp});
    }

    void tick(std::chrono::milliseconds by) {
        link.neighbors.answer(link.stack);
        FuzzClock::advance(by);
        link.stack.serviceFast(FuzzClock::now());
        link.stack.serviceSlow(FuzzClock::now());
    }

    // The SNTP payload of the last frame the device sent, plus the ephemeral
    // port it came from. Reading these back off the wire is what lets the test
    // answer as a server does rather than reaching into the client.
    struct Query {
        bool          present{false};
        std::uint16_t clientPort{};
        NtpTimestamp  originate{};
    };

    [[nodiscard]] Query lastQuery() const {
        Query       q{};
        auto const& f = link.lastFrame;
        if(f.size() < 14 + 20 + 8 + sntp::packetSize) { return q; }
        if(f[14 + 9] != static_cast<std::byte>(std::to_underlying(IpProto::udp))) { return q; }
        auto const view = std::span<std::byte const>{f};
        if(loadBigEndian<std::uint16_t>(view, 14 + 20 + 2) != 123) { return q; }
        q.present          = true;
        q.clientPort       = loadBigEndian<std::uint16_t>(view, 14 + 20 + 0);
        auto const payload = view.subspan(14 + 20 + 8);
        q.originate = NtpTimestamp{loadBigEndian<std::uint32_t>(payload, sntp::transmitOffset),
                                   loadBigEndian<std::uint32_t>(payload, sntp::transmitOffset + 4)};
        return q;
    }

    // Where the last query went.
    [[nodiscard]] Ipv4Address lastDestination() const {
        Ipv4Address to{};
        std::ranges::copy(std::span{link.lastFrame}.subspan(14 + 16, 4), to.octets.begin());
        return to;
    }

    // How long after the last ask() the next question leaves, in steps of 100 ms; ask()'s flight is the first.
    [[nodiscard]] std::chrono::milliseconds untilNextQuestion() {
        for(std::chrono::milliseconds waited{100}; waited < 200s; waited += 100ms) {
            link.lastFrame.clear();
            sntp.service(NetFuzz::tick());
            if(lastQuery().present) { return waited; }
            tick(100ms);
        }
        return std::chrono::milliseconds::max();
    }

    // The query as it was at the moment it went out.
    //
    // Captured rather than read back at answer() time, because `last_frame`
    // holds only the LAST frame the device sent and the stack keeps talking:
    // between the query and the reply it emits IPv6 DAD and MLD traffic, which
    // overwrites it. Reading it late made every "refused" check below pass
    // without a reply ever being delivered.
    Query pending{};

    // Build and deliver a server reply to the query we just saw.
    void answer(ReplyOptions const& options) {
        auto const query = pending;
        if(!query.present) {
            check(false, "the harness saw a query to answer");
            return;
        }

        std::vector<std::byte> ntp(sntp::packetSize, std::byte{0});
        ntp[0] = static_cast<std::byte>((options.leapIndicator << 6) | (options.version << 3)
                                        | options.mode);
        ntp[1] = static_cast<std::byte>(options.stratum);
        for(std::size_t i = 0; i < 4; ++i) {
            ntp[12 + i] = static_cast<std::byte>(options.referenceId[i]);
        }

        auto const originate = options.echoOriginate ? query.originate : options.forgedOriginate;
        storeBigEndian<std::uint32_t>(ntp, sntp::originateOffset, originate.seconds);
        storeBigEndian<std::uint32_t>(ntp, sntp::originateOffset + 4, originate.fraction);

        // The server received our request `server_lead_ms` ahead of our clock,
        // and replied `processing_ms` later.
        auto const receive  = later(query.originate, options.serverLead);
        auto const transmit = later(receive, options.processing);
        if(!options.zeroReceive) {
            storeBigEndian<std::uint32_t>(ntp, sntp::receiveOffset, receive.seconds);
            storeBigEndian<std::uint32_t>(ntp, sntp::receiveOffset + 4, receive.fraction);
        }
        if(!options.zeroTransmit) {
            storeBigEndian<std::uint32_t>(ntp, sntp::transmitOffset, transmit.seconds);
            storeBigEndian<std::uint32_t>(ntp, sntp::transmitOffset + 4, transmit.fraction);
        }
        if(options.truncateTo != 0 && options.truncateTo < ntp.size()) {
            ntp.resize(options.truncateTo);
        }

        deliverUdp(ntp, options.source, options.sourcePort, query.clientPort);
    }

    void deliverUdp(std::vector<std::byte> const& payload,
                    Ipv4Address                   from,
                    std::uint16_t                 fromPort,
                    std::uint16_t                 toPort) {
        std::vector<std::byte> udp(8 + payload.size(), std::byte{0});
        storeBigEndian<std::uint16_t>(udp, 0, fromPort);
        storeBigEndian<std::uint16_t>(udp, 2, toPort);
        storeBigEndian<std::uint16_t>(udp, 4, static_cast<std::uint16_t>(udp.size()));
        std::ranges::copy(payload, udp.begin() + 8);
        storeBigEndian<std::uint16_t>(udp, 6, l4Checksum(from, ourIp, 17, udp));

        std::vector<std::byte> frame(14 + 20 + udp.size(), std::byte{0});
        std::ranges::copy(ourMac.octets, frame.begin());
        std::ranges::copy(serverMac.octets, frame.begin() + 6);
        storeBigEndian<std::uint16_t>(frame, 12, 0x0800);
        frame[14] = std::byte{0x45};
        storeBigEndian<std::uint16_t>(frame, 14 + 2, static_cast<std::uint16_t>(20 + udp.size()));
        frame[14 + 8] = std::byte{64};
        frame[14 + 9] = static_cast<std::byte>(std::to_underlying(IpProto::udp));
        std::ranges::copy(from.octets, frame.begin() + 14 + 12);
        std::ranges::copy(ourIp.octets, frame.begin() + 14 + 16);
        storeBigEndian<std::uint16_t>(
          frame,
          14 + 10,
          ipChecksum(std::span<std::byte const>{frame}.subspan(14, 20)));
        std::ranges::copy(udp, frame.begin() + 14 + 20);

        link.stack.onFrame(std::span<std::byte>{frame}, FuzzClock::now());
        sntp.service(NetFuzz::tick());
    }

    // Send a query and let the clock move on by `flight` before the answer.
    void ask(std::chrono::milliseconds flight = std::chrono::milliseconds{40}) {
        link.lastFrame.clear();
        sntp.service(NetFuzz::tick());   // opens the port and queries
        pending = lastQuery();           // before anything else overwrites it
        tick(flight);
    }

    // How many UDP sockets are still free - the resource an abandoned exchange
    // quietly consumes.
    [[nodiscard]] std::size_t freeUdpSockets() {
        std::vector<UdpSocket<Stack>> held;
        for(std::uint16_t i = 0; i < 32; ++i) {
            auto p = link.stack.openUdp(static_cast<std::uint16_t>(20000 + i));
            if(!p) { break; }
            held.push_back(std::move(p));
        }
        return held.size();
    }
};

// ---------------------------------------------------------------------------
// The reply is accepted, and the arithmetic is right
// ---------------------------------------------------------------------------

void testAWellFormedReplyProducesASample() {
    // Positive control for every rejection below.
    Board board;
    board.ask();
    board.answer(ReplyOptions{});

    auto const sample = board.sntp.last();
    check(sample.has_value(), "a well-formed reply produces a sample");
    if(!sample) { return; }
    check(sample->stratum == 2, "the server's stratum is reported");
    // The server's lead, 40 ms of flight, 1 ms of processing:
    //   offset = ((T2-T1) + (T3-T4)) / 2 ~ lead
    //   delay  = (T4-T1) - (T3-T2)       ~ 39
    auto const lead = ReplyOptions{}.serverLead;
    check(sample->offset > lead - 50ms && sample->offset < lead + 50ms,
          "the offset recovers the server's lead (got " + std::to_string(sample->offset.count())
            + " ms)");
    check(sample->roundTrip >= 30ms && sample->roundTrip <= 50ms,
          "and the round trip is recovered (got " + std::to_string(sample->roundTrip.count())
            + " ms)");
}

// ---------------------------------------------------------------------------
// What it refuses. Each of these is a lever anyone who can reach the port has.
// ---------------------------------------------------------------------------

void testAReplyFromAnotherAddressIsRefused() {
    Board board;
    board.ask();
    board.answer(ReplyOptions{.source = strangerIp});
    check(!board.sntp.last().has_value(), "a reply from an address we did not ask is refused");
}

void testAReplyFromAnotherPortIsRefused() {
    Board board;
    board.ask();
    board.answer(ReplyOptions{.sourcePort = 1234});
    check(!board.sntp.last().has_value(), "a reply from the wrong source port is refused");
}

void testAReplyThatIsNotAServerMessageIsRefused() {
    Board board;
    board.ask();
    board.answer(ReplyOptions{.mode = 3});   // client mode, reflected back at us
    check(!board.sntp.last().has_value(), "a reply whose mode is not 'server' is refused");
}

void testAnUnsynchronisedServerIsRefused() {
    // Leap indicator 3 means the server's own clock is not synchronised. Its
    // idea of the time is no better than ours.
    Board board;
    board.ask();
    board.answer(ReplyOptions{.leapIndicator = 3});
    check(!board.sntp.last().has_value(), "a leap indicator of 3 is refused");
}

void testAKissOfDeathIsNotTreatedAsATimeSource() {
    // Stratum 0 is a control message (RFC 4330 section 8), not a time. Reading
    // its timestamps as time is how a server telling you to go away ends up
    // setting your clock.
    Board board;
    board.ask();
    board.answer(ReplyOptions{.stratum = 0});
    check(!board.sntp.last().has_value(), "a stratum 0 kiss-of-death is refused");
    check(!board.sntp.denied(), "an unexplained one does not stop the client");

    // RFC 4330 section 8: DENY / RSTR mean "never ask me again". The client
    // kept polling every sntpPoll.
    Board denied;
    denied.ask();
    denied.answer(ReplyOptions{
      .stratum     = 0,
      .referenceId = {'D', 'E', 'N', 'Y'}
    });
    check(denied.sntp.denied(), "a DENY kiss-o'-death is honoured");
    denied.link.lastFrame.clear();
    for(int i = 0; i < 3; ++i) { denied.tick(FuzzTraits::sntpPoll + std::chrono::seconds{1}); }
    check(!denied.lastQuery().present, "and no further query goes to that server");
    denied.sntp.setServer(IpAddr{Ipv4Address{"192.0.2.9"}});
    check(!denied.sntp.denied(), "naming a different server clears it");

    // A forged DENY that does not echo our timestamp is ignored.
    Board forged;
    forged.ask();
    forged.answer(ReplyOptions{
      .stratum       = 0,
      .echoOriginate = false,
      .referenceId   = {'D', 'E', 'N', 'Y'}
    });
    check(!forged.sntp.denied(), "a DENY that does not echo our originate timestamp is ignored");
}

void testAnUnsynchronisedStratumIsRefused() {
    Board board;
    board.ask();
    board.answer(ReplyOptions{.stratum = 16});
    check(!board.sntp.last().has_value(), "a stratum of 16 or more is refused");
}

void testAReplyThatDoesNotEchoOurTimestampIsRefused() {
    // THE anti-spoofing check. SNTP has no authentication: the only thing an
    // off-path attacker cannot do is know the 64-bit timestamp we sent, part of
    // which is entropy. A reply that does not echo it exactly is a forgery.
    Board board;
    board.ask();
    board.answer(ReplyOptions{
      .echoOriginate   = false,
      .forgedOriginate = NtpTimestamp{12345, 67890}
    });
    check(!board.sntp.last().has_value(), "a reply that does not echo our timestamp is refused");
}

void testAReplyEchoingOnlyTheSecondsIsRefused() {
    // The interesting near-miss: an attacker who can guess the SECOND we sent -
    // which is easy - but not the fractional bits, which carry the entropy.
    Board board;
    board.ask();
    auto const query = board.pending;
    board.answer(ReplyOptions{
      .echoOriginate   = false,
      .forgedOriginate = NtpTimestamp{query.originate.seconds, 0}
    });
    check(!board.sntp.last().has_value(),
          "guessing the seconds but not the entropy in the fraction is not enough");
}

void testAZeroTransmitTimestampIsRefused() {
    Board board;
    board.ask();
    board.answer(ReplyOptions{.zeroTransmit = true});
    check(!board.sntp.last().has_value(), "a reply with no transmit timestamp is refused");
}

// A server whose receive stamp is 0 - nothing, or nonsense - and whose transmit stamp is right. By RFC 4330
// section 3's rule the 0 is 7 February 2036, after the transmit stamp of 2026: the server would have sent its
// reply ten years before it received the request. Read bare, as before the rule, the 0 was 1900 and the delay
// came out negative, which refused it; with the rule the delay is ten years and the offset five years off what
// the transmit stamp says, and nothing refused that.
void testAReceiveStampAfterTheTransmitStampIsRefused() {
    Board board;
    board.ask();
    board.answer(ReplyOptions{.zeroReceive = true});
    check(!board.sntp.last().has_value(),
          "a reply whose receive stamp is after its transmit stamp is refused");
}

void testAShortPacketIsRefused() {
    Board board;
    board.ask();
    board.answer(ReplyOptions{.truncateTo = 32});
    check(!board.sntp.last().has_value(), "a packet shorter than 48 bytes is refused");
}

// What the client does not take as a time sample, it counts - whatever the reason: from outside a server whose
// answers are refused looks like one that is silent.
void testRepliesThatAreNotTakenAreCounted() {
    auto const refused = [](ReplyOptions const& options) {
        Board board;
        board.ask();
        board.answer(options);
        return board.sntp.last().has_value()
               ? -1
               : static_cast<int>(board.link.stack.host.stats.sntpRepliesRejected);
    };
    check(refused(ReplyOptions{.source = strangerIp}) == 1,
          "a reply from another address is counted");
    check(refused(ReplyOptions{.sourcePort = 1234}) == 1, "one from another port");
    check(refused(ReplyOptions{.mode = 3}) == 1, "one that is no server's message");
    check(refused(ReplyOptions{.leapIndicator = 3}) == 1,
          "one from a server that is not synchronised");
    check(refused(ReplyOptions{.stratum = 0}) == 1, "a kiss of death");
    check(refused(ReplyOptions{.stratum = 16}) == 1, "a stratum of sixteen");
    check(refused(ReplyOptions{.echoOriginate = false}) == 1,
          "one that does not echo our timestamp");
    check(refused(ReplyOptions{.zeroTransmit = true}) == 1, "one without a transmit timestamp");
    check(refused(ReplyOptions{.truncateTo = 20}) == 1, "half a packet");

    Board board;
    board.ask();
    board.answer(ReplyOptions{});
    check(board.sntp.last().has_value() && board.link.stack.host.stats.sntpRepliesRejected == 0,
          "the reply that becomes the sample is not");
}

void testAReplyArrivingWithNothingOutstandingIsIgnored() {
    // Replay. Once a reply has been accepted the exchange is over; a second
    // copy - or a stale one from a previous exchange - must not be acted on.
    Board board;
    board.ask();
    board.answer(ReplyOptions{});
    check(board.sntp.last().has_value(), "the first reply is accepted");
    if(!board.sntp.last()) { return; }   // check() records and continues
    auto const first = board.sntp.last()->offset;

    board.answer(ReplyOptions{.serverLead = 99s});
    check(board.sntp.last().has_value() && board.sntp.last()->offset == first,
          "a second reply with nothing outstanding does not overwrite the sample");
}

// ---------------------------------------------------------------------------
// The ephemeral socket
// ---------------------------------------------------------------------------

void testThePortIsGivenBackAfterASuccessfulExchange() {
    // The documented design: "the socket is only needed around an exchange".
    Board      board;
    auto const idle = board.freeUdpSockets();
    board.ask();
    check(board.sntp.started(), "the port is held while the exchange is outstanding");
    board.answer(ReplyOptions{});
    board.sntp.service(NetFuzz::tick());
    check(!board.sntp.started(), "and given back once the reply has arrived");
    check(board.freeUdpSockets() == idle, "leaving the socket table as it was");
}

void testAnUnansweredQueryDoesNotHoldThePortForEver() {
    // The same promise, for the case that actually happens in the field: the
    // time server is unreachable. `outstanding_` was only ever cleared by a
    // successful reply, so a server that never answers held the ephemeral
    // socket for the life of the device - one of a handful, shared with DNS.
    //
    // From outside it presents as some unrelated service failing to bind, which
    // is about as far from "NTP is unreachable" as a symptom can get.
    Board      board;
    auto const idle = board.freeUdpSockets();
    board.ask();
    check(board.sntp.started(), "the port is held while the query is outstanding");

    for(int i = 0; i < 120; ++i) {
        board.tick(std::chrono::milliseconds{1'000});
        board.sntp.service(NetFuzz::tick());
        if(!board.sntp.started()) { break; }
    }
    check(!board.sntp.started(), "an unanswered query eventually gives the port back");
    check(board.freeUdpSockets() == idle, "and the socket table recovers");
}

void testTheClientKeepsAskingAfterATimeout() {
    // Giving the port back must not mean giving up: the next poll has to go out
    // as usual, or an NTP server that is briefly unreachable is unreachable for
    // ever.
    Board board;
    board.ask();
    auto const first = board.link.transmitted;

    for(int i = 0; i < 300; ++i) {
        board.tick(std::chrono::milliseconds{1'000});
        board.link.lastFrame.clear();
        board.sntp.service(NetFuzz::tick());
        // Capture the NEW query as it goes out - `pending` still holds the
        // first one, and answering that would echo a timestamp the client is
        // no longer waiting for.
        if(auto const q = board.lastQuery(); q.present) {
            board.pending = q;
            break;
        }
    }
    check(board.link.transmitted > first, "another query goes out after the timeout");

    // And a reply to THAT query is accepted, so the client really did recover
    // rather than merely emitting packets.
    //
    // The flight time is not decoration: with the reply delivered at the same
    // instant the query went out, (T4-T1) is zero while (T3-T2) is the server's
    // 1 ms of processing, so the round trip computes as -1 ms and is refused -
    // correctly, since negative delay means the timestamps disagree.
    board.tick(std::chrono::milliseconds{20});
    board.answer(ReplyOptions{});
    check(board.sntp.last().has_value(), "and the reply to it is accepted");
}

// ---------------------------------------------------------------------------
// Another server
// ---------------------------------------------------------------------------

// A name looked up again may name another server while the one before still owes its reply. The new one is asked with
// the next pass - not after the old one's timeout and the retry behind it - and nothing of the old one is taken.
void testAnotherServerIsAskedAtOnce() {
    Board board;
    board.ask();
    auto const first = board.pending;
    board.sntp.setServer(IpAddr{strangerIp});
    board.ask(20ms);
    check(first.present && board.pending.present && board.lastDestination() == strangerIp,
          "another server is asked with the next pass");
    check(first.originate.seconds != board.pending.originate.seconds
            || first.originate.fraction != board.pending.originate.fraction,
          "with a timestamp of its own");
    auto const second = board.pending;

    // The old server's reply, late: from its own address, and as if from the new one's.
    board.pending = first;
    board.answer(ReplyOptions{});
    check(!board.sntp.last().has_value(), "the old server's late reply is refused");
    board.answer(ReplyOptions{.source = strangerIp});
    check(!board.sntp.last().has_value(), "so is its timestamp from the new server's address");

    board.pending = second;
    board.answer(ReplyOptions{.source = strangerIp});
    check(board.sntp.last().has_value(), "the new server's reply is taken");
}

// A server that did not answer leaves no backoff to the next one.
void testAnotherServerStartsWithoutTheBackoff() {
    Board board;
    // Three questions unanswered: the wait behind the next is the poll interval.
    for(int asked = 0; asked < 3;) {
        board.link.lastFrame.clear();
        board.sntp.service(NetFuzz::tick());
        if(board.lastQuery().present) { ++asked; }
        board.tick(100ms);
    }
    board.sntp.setServer(IpAddr{strangerIp});
    board.ask(100ms);
    check(board.pending.present, "another server is asked at once after a silent one");
    check(board.untilNextQuestion() == FuzzTraits::sntpTimeout + FuzzTraits::sntpRetry,
          "and asked again after the timeout and the shortest wait");
}

// Back to the first server within the 15 s: it is asked when they are over. The question to the one between is
// over with the change - its timeout moves nothing - and holds no port meanwhile.
void testTheServerNamedAfterTheNextWaitsItsTurn() {
    Board board;
    board.ask(100ms);
    board.sntp.setServer(IpAddr{strangerIp});
    board.ask(1s);
    board.sntp.setServer(IpAddr{serverIp});
    board.ask(100ms);
    check(!board.pending.present && !board.sntp.started(),
          "back to the first server at once: not asked yet, and no port held");
    auto const waited = board.untilNextQuestion();
    check(waited == FuzzTraits::sntpRetry - 1s && board.lastDestination() == serverIp,
          "but 15 s after the change before (" + std::to_string(waited.count() + 1'000) + " ms)");
}

// The same server named again: nothing is asked twice, nothing forgotten.
void testTheSameServerNamedAgainChangesNothing() {
    Board board;
    board.ask();
    board.sntp.setServer(IpAddr{serverIp});
    auto const asked = board.pending;
    board.ask();
    check(!board.pending.present, "the same server named again is not asked again");
    board.pending = asked;
    board.answer(ReplyOptions{});
    check(board.sntp.last().has_value(), "and its reply is still taken");
    board.sntp.setServer(IpAddr{serverIp});
    board.ask();
    check(!board.pending.present, "nor after its reply");
    // The same address on another port is another server.
    board.sntp.setServer(IpAddr{serverIp}, 1123);
    board.sntp.service(NetFuzz::tick());
    check(board.sntp.started(), "another port is another server");
}

// Two servers named in turn, as a name with several addresses gives them: neither is asked twice within 15 s
// (RFC 4330 section 10: "A client MUST NOT under any conditions use a poll interval less than 15 seconds").
void testServersNamedInTurnAreNotAskedTooOften() {
    Board                                               board;
    std::array const                                    servers{serverIp, strangerIp};
    std::array<std::optional<FuzzClock::time_point>, 2> last{};
    auto                                                closest = std::chrono::milliseconds::max();
    int                                                 asked   = 0;
    for(int i = 0; i < 1'200; ++i) {
        if(i % 10 == 0) {
            board.sntp.setServer(IpAddr{servers[static_cast<std::size_t>(i / 10 % 2)]});
        }
        board.link.lastFrame.clear();
        board.sntp.service(NetFuzz::tick());
        if(board.lastQuery().present) {
            ++asked;
            auto&      before = last[board.lastDestination() == serverIp ? 0 : 1];
            auto const now    = FuzzClock::now();
            if(before) {
                closest
                  = std::min(closest,
                             std::chrono::duration_cast<std::chrono::milliseconds>(now - *before));
            }
            before = now;
        }
        board.tick(100ms);
    }
    check(asked >= 6, "two servers named in turn are asked (" + std::to_string(asked) + " times)");
    check(closest >= 15s,
          "but neither twice within 15 s (" + std::to_string(closest.count()) + " ms)");
}

// ---------------------------------------------------------------------------
// Timestamp arithmetic across the 2036 rollover
// ---------------------------------------------------------------------------

void testTheOffsetIsRightForABootRelativeClock() {
    // The case SNTP exists for: the device's clock counts from boot, the
    // server's from 1900, and the offset between them is the whole point of
    // the exchange. A day in 2026 is NTP second 3,99x,xxx,xxx - about 4e12 ms.
    //
    // The offset used to come out at about -4e11 ms: difference()
    // subtracted in 32.32 fixed point and reinterpreted the unsigned result as
    // signed, which is only right for differences under 68 years. Every
    // existing test used a server a few seconds ahead, and the device reports
    // only the fields (stratum, unix time, round trip) that were correct.
    Board board;
    board.tick(std::chrono::milliseconds{1'500});   // some uptime
    board.ask();
    constexpr std::chrono::milliseconds lead = 3'995'914'000s;   // 1900 -> a day in 2026
    board.answer(ReplyOptions{.serverLead = lead});

    auto const sample = board.sntp.last();
    check(sample.has_value(), "a reply from a server 126 years ahead produces a sample");
    if(!sample) { return; }
    check(sample->offset > lead - 100ms && sample->offset < lead + 100ms,
          "the offset is the full lead (got " + std::to_string(sample->offset.count()) + " ms)");
    check(sample->roundTrip >= 30ms && sample->roundTrip <= 50ms,
          "and the round trip is still recovered (got " + std::to_string(sample->roundTrip.count())
            + " ms)");
    // The relation the device reports for the host suite to check: local +
    // offset is the server's clock in NTP terms, i.e. unix + the 70 years
    // between the two epochs.
    constexpr std::chrono::seconds ntpToUnix{2'208'988'800LL};
    auto const reconstructed = sample->local.time_since_epoch() + sample->offset - ntpToUnix;
    auto const server        = sample->serverTime.time_since_epoch();
    check(reconstructed > server - 100ms && reconstructed < server + 100ms,
          "local + offset reproduces the server's unix time");
    check(sample->local.time_since_epoch() >= 1'500ms, "local is our own clock at the reply");
}

// ---------------------------------------------------------------------------
// The second era. The seconds field wraps on 7 February 2036, 06:28:16 UTC, and the
// wire carries no era (RFC 5905 section 6: "Eras cannot be produced by NTP
// directly"); RFC 4330 section 3 reads a stamp with the top bit set as
// 1968-2036 and one without it as 2036-2104. Our own clock counts from boot,
// so it cannot tell the era: the client has to.
// ---------------------------------------------------------------------------

// 2208988800 s between the epochs, and the instants the tests below are about.
constexpr std::chrono::seconds      ntpToUnixEpoch{2'208'988'800LL};
constexpr std::chrono::sys_seconds  year2040{std::chrono::seconds{2'208'988'800LL}};
constexpr std::chrono::sys_seconds  eraOneBegins{std::chrono::seconds{2'085'978'496LL}};
constexpr std::chrono::milliseconds ntpEra{4'294'967'296'000LL};

// A server in 2040 sends seconds 123010304: after 1970 by every reading but
// the right one. Its time came out as nothing, and the offset an era short.
void testAServerInTheSecondEraGivesItsTime() {
    Board board;
    board.tick(1'500ms);
    board.ask();
    // From our 1.5 s of uptime to 2040-01-01 00:00:00 UTC, 4417977600 s after 1900.
    constexpr std::chrono::milliseconds lead = std::chrono::seconds{4'417'977'600LL} - 1'500ms;
    board.answer(ReplyOptions{.serverLead = lead});

    auto const sample = board.sntp.last();
    check(sample.has_value(), "a reply from a server in 2040 produces a sample");
    if(!sample) { return; }
    auto const serverTime
      = sample->serverTime - std::chrono::sys_time<std::chrono::milliseconds>{year2040};
    check(serverTime >= 0ms && serverTime < 100ms,
          "its time is read in the second era: 2040 (got " + std::to_string(serverTime.count())
            + " ms from 2040-01-01)");
    check(sample->offset > lead - 100ms && sample->offset < lead + 100ms,
          "the offset is the whole lead, not an era less (got "
            + std::to_string(sample->offset.count()) + " ms)");
    auto const reconstructed = sample->local.time_since_epoch() + sample->offset - ntpToUnixEpoch;
    auto const server        = sample->serverTime.time_since_epoch();
    check(reconstructed > server - 100ms && reconstructed < server + 100ms,
          "and local + offset still reproduces the server's unix time");
}

// The server received our query in the last millisecond of the first era and
// answered in the second: its two stamps read 4294967295.999 and 0.002. The
// exact difference of the bare fields is minus 136 years, the round trip came
// out negative and the sample was refused.
void testAReplyAcrossTheEraBoundaryIsMeasured() {
    Board board;
    board.ask();
    auto const sent   = board.pending.originate;
    auto const sentAt = std::chrono::seconds{sent.seconds}
                      + std::chrono::milliseconds{
                        static_cast<std::int64_t>((std::uint64_t{sent.fraction} * 1000U) >> 32)};
    // Received within the millisecond before the wrap, sent 3 ms later.
    board.answer(ReplyOptions{.serverLead = ntpEra - sentAt - 1ms, .processing = 3ms});

    auto const sample = board.sntp.last();
    check(sample.has_value(),
          "a reply received before the 2036 wrap and sent after it produces a sample");
    if(!sample) { return; }
    auto const afterWrap
      = sample->serverTime - std::chrono::sys_time<std::chrono::milliseconds>{eraOneBegins};
    check(afterWrap >= 2ms && afterWrap <= 3ms,
          "its time is just after 7 February 2036, 06:28:16 (got "
            + std::to_string(afterWrap.count()) + " ms after)");
    check(sample->roundTrip >= 30ms && sample->roundTrip <= 50ms,
          "and the round trip is the 40 ms of flight (got "
            + std::to_string(sample->roundTrip.count()) + " ms)");
}

// Every reply is read by that rule alone (Sntp.hpp, NtpTimestamp::dated). A
// server that once answered nonsense - 1970 here - does not change how the
// next right answer is read: an era judged from the last sample would put
// 2040 within 68 years of 1970 as 1904, and keep doing so until a reboot.
void testAWrongSampleDoesNotMoveTheEraOfTheNext() {
    Board board;
    board.ask();
    auto const uptime = std::chrono::seconds{board.pending.originate.seconds};
    board.answer(ReplyOptions{.serverLead = ntpToUnixEpoch + 60s - uptime});   // 1970-01-01 00:01
    auto const first = board.sntp.last();
    check(first.has_value() && first->serverTime.time_since_epoch() >= 60s
            && first->serverTime.time_since_epoch() < 61s,
          "a server that says 1970 is taken at its word");

    // The next poll, answered by a server that is right.
    for(int s = 1; s <= 600; ++s) {
        board.tick(1'000ms);
        board.link.lastFrame.clear();
        board.sntp.service(NetFuzz::tick());
        if(board.lastQuery().present) { break; }
    }
    board.pending = board.lastQuery();
    board.tick(20ms);
    auto const uptimeNow = std::chrono::seconds{board.pending.originate.seconds};
    board.answer(ReplyOptions{.serverLead = std::chrono::seconds{4'417'977'600LL} - uptimeNow});
    auto const second = board.sntp.last();
    check(second.has_value() && first.has_value() && second->serverTime != first->serverTime,
          "the next reply is a new sample");
    if(!second) { return; }
    auto const from2040
      = second->serverTime - std::chrono::sys_time<std::chrono::milliseconds>{year2040};
    check(from2040 >= 0ms && from2040 < 2s,
          "and it reads 2040, not 1904 (got " + std::to_string(from2040.count())
            + " ms from 2040-01-01)");
}

// How long an unanswered query leaves the device without time. Found on
// hardware: one lost reply from a public pool server - the ordinary
// case - and the next question went out a full sntpPoll (64 s) later, because
// the timeout only gave the socket back and left the schedule where a
// *successful* exchange would have put it. RFC 4330 section 10 allows a retry
// from 15 s with doubling backoff, and that is what a device with no clock yet
// should do.
void testAnUnansweredQueryIsRetriedFromTheFloorAndBacksOff() {
    Board board;
    board.ask();

    // Seconds until the next query goes out, counted from now.
    auto const secondsToNextQuery = [&] {
        for(int s = 1; s <= 600; ++s) {
            board.tick(std::chrono::milliseconds{1'000});
            board.link.lastFrame.clear();
            board.sntp.service(NetFuzz::tick());
            if(board.lastQuery().present) { return s; }
        }
        return -1;
    };

    constexpr auto timeoutS = FuzzTraits::sntpTimeout.count() / 1000;
    constexpr auto retryS   = FuzzTraits::sntpRetry.count() / 1000;
    constexpr auto pollS    = FuzzTraits::sntpPoll.count() / 1000;
    static_assert(retryS * 4 < pollS, "the backoff must have room to double before it caps");

    auto const firstRetry = secondsToNextQuery();
    check(firstRetry > 0 && firstRetry <= timeoutS + retryS + 1,
          "the first retry goes out at the RFC 4330 floor, not a whole poll later");
    check(firstRetry >= retryS, "but never faster than the floor");

    auto const secondRetry = secondsToNextQuery();
    check(secondRetry >= 2 * retryS && secondRetry <= timeoutS + 2 * retryS + 1,
          "a second unanswered query doubles the wait");

    auto const thirdRetry = secondsToNextQuery();
    check(thirdRetry >= 4 * retryS && thirdRetry <= timeoutS + 4 * retryS + 1,
          "and it keeps doubling");

    // A reply resets the schedule to the normal poll interval.
    board.pending = board.lastQuery();
    board.tick(std::chrono::milliseconds{20});
    board.answer(ReplyOptions{});
    check(board.sntp.last().has_value(), "the reply to a retry is accepted");
    auto const afterReply = secondsToNextQuery();
    check(afterReply >= pollS - 1 && afterReply <= pollS + 1,
          "and the next poll after an answer is sntpPoll again, not the backed-off wait");
}

void testDifferencesAreCorrectAcrossTheSecondRollover() {
    // The NTP seconds field is 32 bits and wraps in 2036. An earlier
    // difference() made a straddling pair come out as "two seconds" by
    // subtracting modulo 2^64 - and thereby made every difference over 68
    // years wrong, including the one this device always has (boot-relative
    // clock vs 1900-relative server; see the boot-relative test). The
    // difference of two dates is exact; a server's stamps are dated first
    // (RFC 4330 section 3), and that is what makes a straddling pair two
    // seconds. This pins both so neither is re-reversed by accident.
    NtpTimestamp const before{0xffffffffU, 0};   // the last second of the era
    NtpTimestamp const after{1U, 0};             // two seconds later, next era

    check(NtpDate::difference(NtpDate::ours(after), NtpDate::ours(before)) == -4'294'967'294s,
          "two era-0 dates 136 years apart are an exact, huge, negative difference");
    check(NtpDate::difference(NtpDate::ours(before), NtpDate::ours(after)) == 4'294'967'294s,
          "and positive the other way");
    check(NtpDate::difference(after.dated(), before.dated()) == 2s,
          "a server's stamps across the wrap, dated, are two seconds apart");
    check(after.dated().sincePrimeEpoch == sntp::era + 1s, "the one after the wrap is in era 1");
    check(before.dated().sincePrimeEpoch == sntp::era - 1s, "the one before it in era 0");

    // The ordinary case must be unaffected.
    NtpDate const a{1'000s, 0};
    NtpDate const b{1'002s, 1U << 31};   // 2.5 s later
    check(NtpDate::difference(b, a) == 2'500ms, "an ordinary difference is unchanged");
    check(NtpDate::difference(a, b) == -2'500ms, "and its negation is exact");
}

}   // namespace

int main() {
    // Provoked on purpose: a kiss-o'-death from the server.
    UcLogShim::allow("sntp: server sent kiss-o'-death");
    std::printf("SNTP client\n");
    testAWellFormedReplyProducesASample();
    testAReplyFromAnotherAddressIsRefused();
    testAReplyFromAnotherPortIsRefused();
    testAReplyThatIsNotAServerMessageIsRefused();
    testAnUnsynchronisedServerIsRefused();
    testAKissOfDeathIsNotTreatedAsATimeSource();
    testAnUnsynchronisedStratumIsRefused();
    testAReplyThatDoesNotEchoOurTimestampIsRefused();
    testAReplyEchoingOnlyTheSecondsIsRefused();
    testAZeroTransmitTimestampIsRefused();
    testAReceiveStampAfterTheTransmitStampIsRefused();
    testAShortPacketIsRefused();
    testRepliesThatAreNotTakenAreCounted();
    testAReplyArrivingWithNothingOutstandingIsIgnored();
    testThePortIsGivenBackAfterASuccessfulExchange();
    testAnUnansweredQueryDoesNotHoldThePortForEver();
    testTheClientKeepsAskingAfterATimeout();
    testAnotherServerIsAskedAtOnce();
    testAnotherServerStartsWithoutTheBackoff();
    testTheServerNamedAfterTheNextWaitsItsTurn();
    testTheSameServerNamedAgainChangesNothing();
    testServersNamedInTurnAreNotAskedTooOften();
    testAnUnansweredQueryIsRetriedFromTheFloorAndBacksOff();
    testDifferencesAreCorrectAcrossTheSecondRollover();
    testTheOffsetIsRightForABootRelativeClock();
    testAServerInTheSecondEraGivesItsTime();
    testAReplyAcrossTheEraBoundaryIsMeasured();
    testAWrongSampleDoesNotMoveTheEraOfTheNext();

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

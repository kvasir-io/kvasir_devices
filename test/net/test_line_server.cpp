// LineCommandServer and LineReader - the admin port's contract, on the host.
//
// Until this file the only test of the admin server was the device suite
// talking to it over a real socket, which proves it answers `metrics` and
// `status` and proves nothing about the edges its header documents: a command
// arriving in two segments, a client that connects and says nothing, a reply
// larger than the send queue takes in one go, an unknown verb. Each of those
// is a bug that was found on hardware; each is a check here.
//
// And who may ask: a source outside link-local and the configured prefixes,
// a session over Traits::adminSessionRate and a wrong token are each reset
// unread and counted - the checks below read the handler's own count, what
// went to the peer and the stack's counters, never only one of them.

#include "TcpTestHelpers.hpp"
#include "kvasir/Net/CounterFields.hpp"
#include "kvasir/Net/Counters.hpp"
#include "kvasir/Net/LineCommandServer.hpp"
#include "kvasir/Net/TcpConnectionPool.hpp"
#include "kvasir/Net/TextWriter.hpp"

#include <array>
#include <chrono>
#include <cstdio>
#include <string>
#include <string_view>

using namespace Kvasir::Net;
using namespace KvasirTcpTest;

namespace {

int failures = 0;
int checks   = 0;

void check(bool               ok,
           std::string const& what) {
    ++checks;
    std::printf("  %-74s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

struct HostEth {
    using Stack     = NetFuzz::NullLink::Stack;
    using Clock     = FuzzClock;
    using TcpStream = Kvasir::Net::TcpStream<Stack>;

    Stack* stack{};

    bool tcpListen(std::uint16_t port,
                   PortClass     which) {
        return stack->tcpListen(port, which);
    }

    TcpStream accept(std::uint16_t port) { return stack->accept(port); }
};

using Pool   = TcpConnectionPool<HostEth, 2>;
using Server = LineCommandServer<Pool::Port, 256, 32>;

constexpr std::uint16_t adminPort = 8083;
constexpr std::uint16_t peerPort  = 40000;
constexpr std::uint16_t window    = 65535;
// The override timeout of the sender's silly window avoidance (RFC 9293 section 3.8.6.2.1): a client that offered 65535
// octets and has room for less than half a segment now is sent what fits once in each, a client that has closed its side
// too.
constexpr std::chrono::milliseconds crumbTime{200};

// The peer of the older cases (TcpTestHelpers' 192.0.2.60) is admitted by a configured prefix: that is the bound
// those cases run under. RFC 5737 / RFC 3849 documentation blocks throughout.
constexpr std::array<IpPrefix, 1> testNet{IpPrefix::fromText("192.0.2.0/24").value()};
constexpr std::array<IpPrefix, 2> otherNets{IpPrefix::fromText("198.51.100.0/24").value(),
                                            IpPrefix::fromText("2001:db8:1::/48").value()};

Ipv4Address const v4LinkLocalPeer{"169.254.7.9"};
Ipv4Address const outsidePeer{"203.0.113.7"};
Ipv6Address const v6LinkLocalPeer{"fe80::2"};
Ipv6Address const v6OutsidePeer{"2001:db8:2::7"};
Ipv4Address const gateway{"192.0.2.1"};

// A test value, in the firmware's shape: a secret from its configuration.
constexpr std::string_view token = "s3cret-token";

template<typename ServerT>
struct BoardOf {
    NetFuzz::NullLink link;
    HostEth           eth{&link.stack};
    Pool              pool{};
    ServerT           admin;
    IpAddr            peer{peerIp};
    std::uint16_t     port{peerPort};
    std::uint32_t     peerSeq{1001};

    explicit BoardOf(LineCommandConfig config = {.allowed = testNet},
                     IpAddr            from   = IpAddr{peerIp})
      : admin{pool.open(eth,
                        adminPort,
                        PortClass::service),
              config} {
        FuzzClock::reset();
        link.keepFrames        = true;
        link.stack.host.secret = NetFuzz::testKey(31 + KvasirTcpTest::keySalt);
        link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());
        link.stack.arp.insert(gateway, peerMac, FuzzClock::now());
        link.stack.ndp.insert(v6LinkLocalPeer, peerMac, FuzzClock::now());
        check(connect(from, peerPort), "a client connected to the admin port");
    }

    BoardOf(BoardOf const&)            = delete;
    BoardOf& operator=(BoardOf const&) = delete;

    // Our address in the peer's family: the global v4 one, or the v6 link-local one.
    [[nodiscard]] IpAddr ours(IpAddr const& from) const {
        return from.isV4() ? IpAddr{ourIp} : IpAddr{link.stack.host.v6LinkLocal};
    }

    // One segment from `from` to the admin port, checksummed for the pair.
    void deliverFrom(IpAddr const&           from,
                     std::vector<std::byte>& seg) {
        IpAddr const dst = ours(from);
        storeBigEndian<std::uint16_t>(seg, 16, 0);
        storeBigEndian<std::uint16_t>(seg,
                                      16,
                                      l4ChecksumIp(from,
                                                   dst,
                                                   std::to_underlying(IpProto::tcp),
                                                   std::span<std::byte const>{seg}));
        link.stack.tcp.onSegment(
          L4In{from, dst, std::to_underlying(IpProto::tcp), std::span<std::byte>{seg}},
          FuzzClock::now());
    }

    // A passive open from `from`:`sport`; the new connection becomes the one send() talks on.
    bool connect(IpAddr const& from,
                 std::uint16_t sport) {
        peer     = from;
        port     = sport;
        peerSeq  = 1001;
        auto syn = segment(sport, adminPort, 1000, 0, tcp_flag::syn, window);
        deliverFrom(from, syn);
        // The handshake waits in the listen backlog; the third leg makes the connection.
        auto const next = NetFuzz::halfOpenAck(link.stack, sport);
        if(!next) { return false; }
        auto ack = segment(sport, adminPort, 1001, *next, tcp_flag::ack, window);
        deliverFrom(from, ack);
        return findConn(link.stack, sport, adminPort) != nullptr;
    }

    // The peer sends `text`; the stack processes it.
    void send(std::string_view text) {
        auto const* c = findConn(link.stack, port, adminPort);
        if(c == nullptr) { return; }
        auto seg = segment(port,
                           adminPort,
                           peerSeq,
                           c->sndNxt.value(),
                           tcp_flag::ack | tcp_flag::psh,
                           window,
                           bytesOf(text));
        deliverFrom(peer, seg);
        peerSeq += static_cast<std::uint32_t>(text.size());
    }

    // The peer resets its connection, at RCV.NXT (RFC 5961 section 3.2).
    void peerReset() {
        auto seg = segment(port, adminPort, peerSeq, 0, tcp_flag::rst, 0);
        deliverFrom(peer, seg);
    }

    // The peer acknowledges everything it has been sent. A FIN queues behind
    // unacknowledged data, so a test that wants to see the close has to play
    // the peer's half.
    void ackAll() {
        auto const* c = findConn(link.stack, port, adminPort);
        if(c == nullptr) { return; }
        auto seg = segment(port, adminPort, peerSeq, c->sndNxt.value(), tcp_flag::ack, window);
        deliverFrom(peer, seg);
        link.stack.tcp.service(FuzzClock::now());
    }

    template<typename... Handlers>
    void serve(int passes,
               Handlers&... handlers) {
        for(int i = 0; i < passes; ++i) {
            admin.service(NetFuzz::tick(), handlers...);
            link.stack.tcp.service(FuzzClock::now());
        }
    }

    // Everything the device put on the wire to the peer's port as TCP payload, as text. IPv4 frames only: the v6
    // cases judge by the handler's count and the counters.
    std::string received() {
        std::string out;
        for(auto const& frame : link.frames) {
            auto const seg = lastTcpSegment(frame);
            if(!seg || seg->dport != port || seg->payloadSize == 0) { continue; }
            auto const f       = std::span<std::byte const>{frame};
            auto const ihl     = std::to_integer<std::size_t>(f[14] & std::byte{0x0f}) * 4;
            auto const payload = f.subspan(14 + ihl + seg->dataOffset, seg->payloadSize);
            auto const text    = asText(payload);
            out.append(text.data(), text.size());
        }
        return out;
    }

    bool sent(std::uint8_t flag) {
        for(auto const& frame : link.frames) {
            auto const seg = lastTcpSegment(frame);
            if(seg && seg->dport == port && (seg->flags & flag) != 0) { return true; }
        }
        return false;
    }

    bool finSent() { return sent(tcp_flag::fin); }

    [[nodiscard]] auto const& stats() const { return link.stack.host.stats; }
};

using Board = BoardOf<Server>;

// Two handlers in the shape AdminCommands.hpp uses.
struct Ping {
    int answered{0};

    template<typename Writer>
    bool command(CommandLine const& cmd,
                 Writer&            out) {
        if(!cmd.is("ping")) { return false; }
        ++answered;
        // No `end` here: the terminator is the SERVER's to write -
        // nineteen hand-written copies of it were exactly as forgettable as
        // they sound, and a reply without one held the client until the
        // idle deadline.
        out.putLine("pong");
        return true;
    }

    static constexpr std::string_view usage() { return "ping"; }
};

struct Big {
    template<typename Writer>
    bool command(CommandLine const& cmd,
                 Writer&            out) {
        if(!cmd.is("big")) { return false; }
        for(int i = 0; i < 100; ++i) { out.putLine("0123456789"); }
        out.putLine("end");
        return true;
    }

    static constexpr std::string_view usage() { return "big"; }
};

void testACommandSplitAcrossSegmentsIsParsedOnce() {
    std::printf("fragmented input\n");
    Board board;
    Ping  ping;
    Big   big;

    board.send("pi");
    board.serve(3, ping, big);
    check(ping.answered == 0, "half a command is not a command");
    check(board.received().empty(), "and nothing was answered");

    board.send("ng\n");
    board.serve(3, ping, big);
    check(ping.answered == 1, "the second fragment completes it, and it is answered once");
    check(board.received() == "pong\nend\n",
          "the reply is the handler's body plus the server's own `end`");
    board.ackAll();
    check(board.finSent(), "and the connection is closed after the reply");
    check(!board.admin.busy(), "the server's single slot is free again");
}

// More than the command. What the server does not read is lost, and the peer is told by a reset (RFC 9293 section 3.6.1) -
// behind the answer, or the peer could lose it to that (Tcp::release).
void testARequestLongerThanItsCommandIsAnswered() {
    std::printf("more than the command\n");
    Board             board;
    Ping              ping;
    std::string const rest(200, 'x');
    auto* const       connection = findConn(board.link.stack, peerPort, adminPort);
    board.send("ping\n" + rest);
    board.serve(3, ping);
    check(connection != nullptr && !connection->used && !board.admin.busy(),
          "answered and let go of: the server is free for the next client");
    check(board.received() == "pong\nend\n" && ping.answered == 1 && board.finSent()
            && !board.sent(tcp_flag::rst),
          "the whole answer goes out, once, a FIN behind it, no reset");
    board.ackAll();
    check(board.received() == "pong\nend\n" && board.sent(tcp_flag::rst)
            && board.stats().tcpUnreadResets == 1 && connection->state == TcpState::closed,
          "both acknowledged, the reset");
}

// A session that has just ended leaves its connection in TIME-WAIT, which gives its slot to a new one (Tcp::alloc). As
// many clients at once as there are slots and places in the backlog all get in.
void testASessionThatEndedLeavesTheWholeRoom() {
    std::printf("as many clients as there is room for, behind a session\n");
    Board board;
    Ping  ping;
    board.send("ping\n");
    board.serve(3, ping);
    board.ackAll();
    auto* const first = findConn(board.link.stack, peerPort, adminPort);
    check(first != nullptr && first->state == TcpState::finWait2, "answered, the FIN acknowledged");
    if(first == nullptr) { return; }
    auto fin = segment(peerPort,
                       adminPort,
                       board.peerSeq,
                       first->sndNxt.value(),
                       tcp_flag::ack | tcp_flag::fin,
                       window);
    board.deliverFrom(board.peer, fin);
    board.serve(1, ping);
    check(first->state == TcpState::timeWait && !first->used,
          "the client closes: let go of at once");

    auto const slots   = board.link.stack.tcp.conns.size();
    auto const backlog = board.link.stack.tcp.backlog.entries.size();
    auto       sport   = static_cast<std::uint16_t>(peerPort + 1);
    bool       all     = true;
    for(std::size_t i = 0; i < slots; ++i) { all = board.connect(board.peer, sport++) && all; }
    check(all, "every slot takes a client");
    for(std::size_t i = 0; i < backlog; ++i) {
        auto syn = segment(sport, adminPort, 1000, 0, tcp_flag::syn, window);
        board.deliverFrom(board.peer, syn);
        all = NetFuzz::halfOpenAck(board.link.stack, sport++).has_value() && all;
    }
    check(all && board.stats().tcpSynsBacklogFull == 0 && board.stats().tcpConnectionsRefused == 0,
          "and every place of the backlog a handshake, none refused");
}

// A client that reads slowly and goes on sending, and a second session that begins and ends meanwhile: nothing the second
// one does takes the first one's answer away.
void testASlowClientThatSendsOnGetsItsAnswerWhileAnotherSessionEnds() {
    std::printf("a slow client that sends on, another session meanwhile\n");
    Board       board;
    Ping        ping;
    auto* const slow = findConn(board.link.stack, peerPort, adminPort);
    if(slow == nullptr) { return; }
    auto       seq    = board.peerSeq;
    auto const unread = slow->sndNxt.value();
    auto const says = [&](std::string_view text, std::uint32_t acknowledged, std::uint16_t offers) {
        auto seg = segment(peerPort,
                           adminPort,
                           seq,
                           acknowledged,
                           tcp_flag::ack | tcp_flag::psh,
                           offers,
                           bytesOf(text));
        board.deliverFrom(IpAddr{peerIp}, seg);
        seq += static_cast<std::uint32_t>(text.size());
    };
    std::string const more(100, 'y');
    says("ping\n", unread, 4);   // four octets of nine
    board.serve(3, ping);
    FuzzClock::advance(crumbTime - std::chrono::milliseconds{1});
    board.serve(1, ping);
    check(board.received().empty() && board.stats().tcpSndWndHeld != 0,
          "its window has room for less than half a segment: nothing until the override timeout");
    FuzzClock::advance(std::chrono::milliseconds{1});
    board.serve(1, ping);
    check(board.received() == "pong", "and then what fits");
    says(more, unread, 4);

    check(board.connect(board.peer, peerPort + 1), "a second client connects");
    board.send("ping\n");
    says(more, unread + 4, 0);
    board.serve(3, ping);
    check(ping.answered == 2 && board.received() == "pong\nend\n", "and is answered at once");
    board.ackAll();
    says(more, unread + 4, 0);
    board.serve(3, ping);
    board.port = peerPort;
    check(board.received() == "pong" && !board.sent(tcp_flag::rst),
          "the first one's answer still waits, no reset");

    says(more, unread + 4, window);
    board.serve(3, ping);
    check(board.received() == "pong\nend\n" && board.finSent() && !board.sent(tcp_flag::rst),
          "it reads: the whole answer, a FIN behind it");
    says("", slow->sndNxt.value(), window);
    check(board.sent(tcp_flag::rst) && board.stats().tcpUnreadResets == 1
            && slow->state == TcpState::closed,
          "both acknowledged, the reset");
}

void testAnUnknownVerbGetsTheUsageAssembledFromTheHandlers() {
    std::printf("usage\n");
    Board board;
    Ping  ping;
    Big   big;
    board.send("bogus\n");
    board.serve(3, ping, big);
    check(board.received() == "usage: ping | big\nend\n",
          "usage lists every handler that has one - and is terminated like "
          "any reply (it used to go out without `end` and hold the client)");
}

void testAReplyThatDoesNotFitIsTruncatedWithItsTrailer() {
    std::printf("truncation\n");
    Board board;
    Ping  ping;
    Big   big;
    board.send("big\n");
    board.serve(20, ping, big);
    auto const got = board.received();
    check(got.size() <= 256, "the reply is bounded by the writer");
    check(got.ends_with("truncated\nend\n"), "and ends with the trailer the reader keys on");
}

// A handler that says how long its reply gets, and a server sized for it.
struct Table {
    static constexpr std::size_t lines         = 400;
    static constexpr std::size_t maxReplyBytes = lines * 11;   // "0123456789\n"

    template<typename Writer>
    bool command(CommandLine const& cmd,
                 Writer&            out) {
        if(!cmd.is("table")) { return false; }
        for(std::size_t i = 0; i < lines; ++i) { out.putLine("0123456789"); }
        return true;
    }
};

// `printf 'table\nmore\n' | nc`: the client has closed its side before the answer begins, reads slowly, and the answer is
// many of its windows long. Its FIN says that nothing more arrives, not that it has read everything: the connection is let
// go of with most of the answer still in the send queue, and TCP delivers that.
void testAHalfClosedClientGetsALongAnswerWhole() {
    std::printf("a long answer behind the client's FIN\n");
    using Sized                    = LineCommandServer<Pool::Port, lineReplyBytes<Ping, Table>, 32>;
    constexpr std::uint16_t narrow = 200;
    BoardOf<Sized>          board;
    Ping                    ping;
    Table                   table;
    auto* const             connection = findConn(board.link.stack, peerPort, adminPort);
    if(connection == nullptr) { return; }
    std::string_view const request{"table\nmore\n"};
    auto                   asked = segment(peerPort,
                                           adminPort,
                                           board.peerSeq,
                                           connection->sndNxt.value(),
                                           tcp_flag::ack | tcp_flag::psh | tcp_flag::fin,
                                           narrow,
                                           bytesOf(request));
    board.deliverFrom(board.peer, asked);
    board.peerSeq += static_cast<std::uint32_t>(request.size()) + 1;

    std::string expected;
    for(std::size_t i = 0; i < Table::lines; ++i) { expected += "0123456789\n"; }
    expected += "end\n";
    std::size_t letGoAt = 0;
    for(int turn = 0; turn < 200 && !board.finSent(); ++turn) {
        FuzzClock::advance(crumbTime);
        board.serve(2, ping, table);
        if(letGoAt == 0 && !connection->used) { letGoAt = board.received().size(); }
        auto ack = segment(peerPort,
                           adminPort,
                           board.peerSeq,
                           connection->sndNxt.value(),
                           tcp_flag::ack,
                           narrow);
        board.deliverFrom(board.peer, ack);
        board.link.stack.tcp.service(FuzzClock::now());
    }
    check(letGoAt != 0 && letGoAt + narrow < expected.size(),
          "the service has let go with more than a window of the answer unsent");
    check(board.received() == expected, "the answer arrives whole");
    check(board.finSent() && !board.sent(tcp_flag::rst) && board.stats().tcpUnreadResets == 0,
          "a FIN behind it, no reset");
}

void testAServerSizedForItsHandlersCutsNothing() {
    std::printf("a reply as long as its handler says\n");
    using Sized = LineCommandServer<Pool::Port, lineReplyBytes<Ping, Table>, 32>;
    Sized::Writer out;
    Table         table;
    check(table.command(CommandLine{"table"}, out), "the handler answers");
    // What the server adds after any reply (dispatch).
    out.put("end\n");
    check(!out.truncated() && out.size() == Table::maxReplyBytes + 4,
          "the longest reply and its `end` line fit a server sized by lineReplyBytes, to the byte");
    out.put("x");
    check(out.truncated(), "and not one byte more: the size is the bound, not a guess above it");
    check(lineReplyBytes<Ping> == 3072 && lineReplyBytes<> == 3072,
          "handlers that declare nothing get the default");
}

// The counter table is the long reply there is. Its bound has to be what the table comes to when every counter
// has all ten digits - and no more than that, or a board pays for room nothing can fill.
void testTheBoundOfTheCounterTableIsItsLongestText() {
    std::printf("the counter table's bound\n");
    using Counters  = NetCountersT<true>;
    auto const text = [](Counters const& counters) {
        TextWriter<16384> out;
        counters.forEach(
          [&](std::string_view name, std::uint32_t value) { out.putMetric("net.", name, value); });
        return out.truncated() ? std::size_t{0} : out.size();
    };
    Counters full{};
    for(auto const& field : Counters::fields()) { full.*field.value = 0xffff'ffffU; }
    std::printf("  (%zu counters, %zu bytes at the longest)\n",
                Counters::fields().size(),
                metricTextBytes<Counters>("net."));
    check(text(full) == metricTextBytes<Counters>("net."),
          "with every counter at 4294967295 the table is exactly its bound");
    check(text(Counters{}) + 9 * Counters::fields().size() == metricTextBytes<Counters>("net."),
          "and with nothing counted nine characters a counter shorter");
}

void testASilentClientIsDroppedAtTheIdleDeadline() {
    std::printf("idle deadline\n");
    Board board;
    Ping  ping;
    Big   big;
    board.admin.service(NetFuzz::tick(), ping, big);
    check(board.admin.busy(), "the connection was taken");
    FuzzClock::advance(std::chrono::seconds{9});
    board.admin.service(NetFuzz::tick(), ping, big);
    check(board.admin.busy(), "and is held while the deadline has not passed");
    FuzzClock::advance(std::chrono::seconds{2});
    board.admin.service(NetFuzz::tick(), ping, big);
    board.link.stack.tcp.service(FuzzClock::now());
    check(!board.admin.busy(), "at the deadline the slot is released");
    check(board.finSent(), "and the client is told");
}

// ---- who may ask -------------------------------------------------------------

void testASourceOutsideTheBoundIsResetUnread() {
    std::printf("source bound\n");
    // The same peer as every case above, with a bound that does not contain it.
    Board board{{.allowed = otherNets}};
    Ping  ping;
    Big   big;
    board.send("ping\n");
    board.serve(3, ping, big);
    check(ping.answered == 0,
          "a source in none of the prefixes and not link-local is not answered");
    check(board.received().empty(), "nothing goes back to it");
    check(board.sent(tcp_flag::rst) && !board.finSent(), "it is reset, not closed politely");
    check(board.stats().adminSessionsRefused == 1, "and counted in admin_sessions_refused");
    check(!board.admin.busy(), "the server holds nothing for it");
    check(board.stats().adminSessionsRateLimited == 0,
          "a refused source draws nothing from the session budget");
}

void testLinkLocalSourcesAreAdmittedWithoutAPrefix() {
    std::printf("link-local sources\n");
    {
        Board board{{}, IpAddr{v4LinkLocalPeer}};
        Ping  ping;
        board.send("ping\n");
        board.serve(3, ping);
        check(ping.answered == 1, "169.254/16 is admitted with no prefix configured (RFC 3927)");
        check(board.received() == "pong\nend\n", "and answered");
    }
    {
        Board board{{}, IpAddr{v6LinkLocalPeer}};
        Ping  ping;
        board.send("ping\n");
        board.serve(3, ping);
        check(ping.answered == 1,
              "fe80::/10 is admitted with no prefix configured (RFC 4291 2.5.6)");
        check(board.stats().adminSessionsRefused == 0, "and nothing was refused");
    }
    {
        Board board{{}, IpAddr{outsidePeer}};
        Ping  ping;
        board.send("ping\n");
        board.serve(3, ping);
        check(ping.answered == 0 && board.stats().adminSessionsRefused == 1,
              "with no prefix configured, a global v4 source is refused");
    }
    {
        Board board{{.allowed = otherNets}, IpAddr{v6OutsidePeer}};
        Ping  ping;
        board.send("ping\n");
        board.serve(3, ping);
        check(ping.answered == 0 && board.stats().adminSessionsRefused == 1,
              "a v6 source outside the configured v6 prefix is refused");
        // No route back to a global v6 source here (no router): its SYN-ACK could not leave - the refusal under
        // test needs none (connect() completes the handshake from the backlog's ISS).
        (void)UcLogShim::taken("tcp: SYN-ACK could not be sent");
    }
}

void testEveryPendingOutsiderIsResetInOnePass() {
    std::printf("refusals in one pass\n");
    // Three connections from outside the bound wait in the accept queue ahead of the operator's.
    Board board{{.allowed = testNet}, IpAddr{outsidePeer}};
    Ping  ping;
    check(board.connect(IpAddr{outsidePeer}, peerPort + 1), "a second outsider connected");
    check(board.connect(IpAddr{outsidePeer}, peerPort + 2), "a third outsider connected");
    check(board.connect(IpAddr{peerIp}, peerPort + 3), "then the operator, from inside the bound");
    board.admin.service(NetFuzz::tick(), ping);
    check(board.stats().adminSessionsRefused == 3, "one service pass resets all three outsiders");
    check(board.admin.busy(), "and takes the operator's connection behind them");
    board.send("ping\n");
    board.serve(3, ping);
    check(ping.answered == 1, "which is answered");
}

void testTheSessionRateIsBounded() {
    std::printf("session rate\n");
    auto const budget = NetFuzz::FuzzTraits::adminSessionRate.count;
    Board      board;
    Ping       ping;
    unsigned   admitted = 0;
    // Every session within the same instant; each one taken, then reset by the peer so the next can be taken.
    for(unsigned i = 0; i <= budget; ++i) {
        if(i != 0 && !board.connect(IpAddr{peerIp}, static_cast<std::uint16_t>(peerPort + i))) {
            break;
        }
        board.admin.service(NetFuzz::tick(), ping);
        if(board.admin.busy()) {
            ++admitted;
            board.peerReset();
            board.serve(1, ping);
        }
    }
    check(admitted == budget,
          "Traits::adminSessionRate (" + std::to_string(budget)
            + " a second) sessions are taken at once");
    check(board.stats().adminSessionsRateLimited == 1,
          "the one over the budget is reset and counted in admin_sessions_rate_limited");
    check(!board.admin.busy(), "and not held");

    FuzzClock::advance(std::chrono::seconds{1});
    check(board.connect(IpAddr{peerIp}, static_cast<std::uint16_t>(peerPort + budget + 1)),
          "a second later a client connects");
    board.send("ping\n");
    board.serve(3, ping);
    check(ping.answered == 1, "and is answered: the budget earns itself back");
}

void testARefusedSourceCannotSpendTheBudget() {
    std::printf("the budget is the admitted sources'\n");
    auto const budget = NetFuzz::FuzzTraits::adminSessionRate.count;
    Board      board{{.allowed = testNet}, IpAddr{outsidePeer}};
    Ping       ping;
    board.admin.service(NetFuzz::tick(), ping);
    for(unsigned i = 1; i < 2U * budget; ++i) {
        (void)board.connect(IpAddr{outsidePeer}, static_cast<std::uint16_t>(peerPort + i));
        board.serve(1, ping);
    }
    check(board.stats().adminSessionsRefused == 2U * budget,
          "twice the budget's sessions from outside are refused");
    check(board.connect(IpAddr{peerIp}, static_cast<std::uint16_t>(peerPort + 2U * budget)),
          "then the operator connects, in the same instant");
    board.send("ping\n");
    board.serve(3, ping);
    check(ping.answered == 1 && board.stats().adminSessionsRateLimited == 0,
          "and is answered - the refusals drew nothing from its budget");
}

void testTheTokenComesFirst() {
    std::printf("token\n");
    LineCommandConfig const config{.allowed = testNet, .token = token};
    {
        Board board{config};
        Ping  ping;
        board.send("ping\n");
        board.serve(3, ping);
        check(ping.answered == 0, "with a token set, a command without it is not answered");
        check(board.received().empty() && board.sent(tcp_flag::rst), "the session is reset unread");
        check(board.stats().adminTokenFailures == 1, "and counted in admin_token_failures");
        check(!board.admin.busy(), "the slot is free again");
    }
    {
        Board board{config};
        Ping  ping;
        board.send(std::string{token} + "\nping\n");
        board.serve(3, ping);
        check(ping.answered == 1 && board.received() == "pong\nend\n",
              "the token line and the command in ONE segment: answered");
        check(board.stats().adminTokenFailures == 0, "and nothing counted");
    }
    {
        Board board{config};
        Ping  ping;
        board.send("s3cr");
        board.serve(2, ping);
        board.send("et-token\r\npi");
        board.serve(2, ping);
        check(ping.answered == 0, "a token split across segments, then half a command: waits");
        board.send("ng\r\n");
        board.serve(3, ping);
        check(ping.answered == 1 && board.received() == "pong\nend\n",
              "then answers once the command is complete (CRLF terminators)");
    }
    // A wrong token in every shape a byte-wise or length-wise slip would accept.
    for(std::string_view const wrong : {std::string_view{"s3cret-tokeN"},
                                        std::string_view{"s3cret-toke"},
                                        std::string_view{"s3cret-token!"},
                                        std::string_view{"S3cret-token"}})
    {
        Board board{config};
        Ping  ping;
        board.send(std::string{wrong} + "\nping\n");
        board.serve(3, ping);
        check(ping.answered == 0 && board.stats().adminTokenFailures == 1,
              "the token '" + std::string{wrong} + "' is refused");
    }
}

void testEmptyLinesDoNotHoldTheSlotPastItsDeadline() {
    std::printf("empty lines\n");
    Board board{
      {.allowed = testNet, .token = token}
    };
    Ping ping;
    board.send(std::string(30, '\n'));
    board.admin.service(NetFuzz::tick(), ping);
    check(board.admin.busy(), "a client sending only empty lines is taken");
    FuzzClock::advance(std::chrono::seconds{11});
    board.serve(3, ping);
    check(!board.admin.busy(), "and released at the idle deadline, with empty lines still queued");
    check(board.stats().adminTokenFailures == 0, "an empty line is no token attempt");
}

// ---- the pieces --------------------------------------------------------------

void testLineReaderReturnsAFullBufferAsALine() {
    std::printf("LineReader\n");

    struct Feed {
        std::string_view data;
        std::size_t      at{0};

        std::span<std::byte> receive(std::span<std::byte> into) {
            auto const n = std::min(into.size(), data.size() - at);
            for(std::size_t i = 0; i < n; ++i) { into[i] = static_cast<std::byte>(data[at + i]); }
            at += n;
            return into.first(n);
        }
    };

    LineReader<8> reader;
    Feed          feed{"ab\r\n"};
    auto          line = reader.readLine(feed);
    check(line && *line == "ab", "a CRLF-terminated line comes back without its terminator");

    Feed full{"0123456789"};
    auto first = reader.readLine(full);
    check(first && *first == "01234567", "a buffer that fills without a newline is a line");
    check(reader.pending() == 0, "and the reader is empty afterwards");

    LineReader<16> two;
    Feed           both{"key\r\ncmd x\nrest"};
    auto           a = two.readLine(both);
    check(a && *a == "key", "two lines in one read: the first");
    auto b = two.readLine(both);
    check(b && *b == "cmd x", "the second is kept for the next readLine, not dropped");
    check(two.pending() == 4, "and what follows it is still held");
    check(!two.readLine(both), "an unterminated tail is no line yet");
}

void testTheTokenCompareAndThePrefixes() {
    std::printf("constant-time compare, prefixes\n");
    using Detail::equalInConstantTime;
    check(equalInConstantTime<8>("abc", "abc") && equalInConstantTime<8>("", ""),
          "equal strings are equal");
    check(!equalInConstantTime<8>("abd", "abc") && !equalInConstantTime<8>("ab", "abc")
            && !equalInConstantTime<8>("abcd", "abc") && !equalInConstantTime<8>("", "abc"),
          "a different last byte, a prefix, a longer string and nothing are not");
    check(!equalInConstantTime<8>(std::string_view{"abc\0", 4}, "abc"),
          "a trailing NUL is a difference, not padding");
    check(!equalInConstantTime<4>("abcdef", "abcdef"),
          "past the bound nothing is equal (fail closed)");

    auto const net = IpPrefix::fromText("198.51.100.128/25");
    check(net && net->contains(IpAddr{Ipv4Address{"198.51.100.200"}})
            && !net->contains(IpAddr{Ipv4Address{"198.51.100.100"}}),
          "a /25 holds its upper half and not its lower (RFC 4632 3.1)");
    auto const v6 = IpPrefix::fromText("2001:db8::/32");
    check(v6 && v6->contains(IpAddr{Ipv6Address{"2001:db8:1::5"}})
            && !v6->contains(IpAddr{Ipv6Address{"2001:db9::5"}})
            && !v6->contains(IpAddr{Ipv4Address{"198.51.100.200"}}),
          "a v6 prefix (RFC 4291 2.3) holds its block, not its neighbour or a v4 address");
    auto const all = IpPrefix::fromText("0.0.0.0/0");
    check(all && all->contains(IpAddr{Ipv4Address{"203.0.113.1"}})
            && !all->contains(IpAddr{v6LinkLocalPeer}),
          "/0 is every address of its family only");
    for(std::string_view const bad : {std::string_view{"198.51.100.0/33"},
                                      std::string_view{"2001:db8::/129"},
                                      std::string_view{"198.51.100.0"},
                                      std::string_view{"198.51.100.0/"},
                                      std::string_view{"198.51.100.0/2x"}})
    {
        check(!IpPrefix::fromText(bad), "'" + std::string{bad} + "' is no prefix");
    }
    check(IpAddr{Ipv4Address{"169.254.0.1"}}.isLinkLocal()
            && !IpAddr{Ipv4Address{"169.253.0.1"}}.isLinkLocal()
            && !IpAddr{Ipv4Address{"169.255.0.1"}}.isLinkLocal(),
          "169.254/16 and only it is v4 link-local");
    check(IpAddr{Ipv6Address{"febf::1"}}.isLinkLocal()
            && !IpAddr{Ipv6Address{"fec0::1"}}.isLinkLocal(),
          "fe80::/10 ends at febf::");
}

}   // namespace

int main() {
    // The whole suite, once for each place in the sequence space the peer may be (TcpTestHelpers.hpp).
    KvasirTcpTest::forEachPeerShift([] {
        testACommandSplitAcrossSegmentsIsParsedOnce();
        testARequestLongerThanItsCommandIsAnswered();
        testASessionThatEndedLeavesTheWholeRoom();
        testAHalfClosedClientGetsALongAnswerWhole();
        testASlowClientThatSendsOnGetsItsAnswerWhileAnotherSessionEnds();
        testAnUnknownVerbGetsTheUsageAssembledFromTheHandlers();
        testAReplyThatDoesNotFitIsTruncatedWithItsTrailer();
        testAServerSizedForItsHandlersCutsNothing();
        testTheBoundOfTheCounterTableIsItsLongestText();
        testASilentClientIsDroppedAtTheIdleDeadline();
        testASourceOutsideTheBoundIsResetUnread();
        testLinkLocalSourcesAreAdmittedWithoutAPrefix();
        testEveryPendingOutsiderIsResetInOnePass();
        testTheSessionRateIsBounded();
        testARefusedSourceCannotSpendTheBudget();
        testTheTokenComesFirst();
        testEmptyLinesDoNotHoldTheSlotPastItsDeadline();
        testLineReaderReturnsAFullBufferAsALine();
        testTheTokenCompareAndThePrefixes();
    });

    std::printf("\n%d checks, %d failures\n", checks, failures);
    return failures == 0 ? 0 : 1;
}

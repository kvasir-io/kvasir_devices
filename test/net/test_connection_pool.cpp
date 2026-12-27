// TcpConnectionPool - the layer every service on this device draws its sockets
// from, and the one piece of the stack that had no host test at all.
//
// It was untestable rather than untested, and for a specific reason: the pool
// is written against an `Eth` - a DRIVER - because that is what re-exports
// TcpStream and owns the stack. The host has no driver, so nothing ever
// instantiated the template and its 179 lines were checked only by whether the
// board still worked.
//
// The fix is small: the pool needs four things from an Eth (a Clock, a
// TcpStream type, tcp_listen and accept), and all four exist on the host stack
// already. HostEth below is that adapter. It is deliberately thin - it forwards
// and does nothing else - so what these tests exercise is the pool's own logic
// against real TcpStreams and a real TCP state machine, not a mock of either.
//
// What the pool has to get right is ownership. Every service gets a Port and
// may touch only the connections that arrived on it; a service that can see
// another's sockets, or that leaks a stack slot when the pool is full, breaks
// services that were written and tested independently.

#include "HostEnvironment.hpp"
#include "TcpPeerShift.hpp"
#include "kvasir/Net/TcpConnectionPool.hpp"

#include <chrono>
#include <cstdio>
#include <span>
#include <string>
#include <utility>
#include <vector>

using namespace Kvasir::Net;
using NetFuzz::FuzzClock;

namespace {

int failures = 0;
int checks   = 0;

void check(bool               ok,
           std::string const& what) {
    ++checks;
    std::printf("  %-70s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

constexpr std::uint16_t echoPort  = 8080;
constexpr std::uint16_t adminPort = 8083;

Ipv4Address const ourIp{"192.0.2.50"};
Ipv4Address const peerIp{"192.0.2.60"};
MacAddress const  peerMac{"02:00:00:00:00:02"};

// The four things TcpConnectionPool asks an Eth for. A driver supplies these
// alongside a great deal of hardware; the pool uses only these.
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

using Pool = TcpConnectionPool<HostEth, 3>;

// A driver's Eth: tcpListen() refuses until ready(), as every link driver's wrapper does.
struct DriverEth {
    using Stack     = HostEth::Stack;
    using Clock     = HostEth::Clock;
    using TcpStream = HostEth::TcpStream;

    Stack* stack{};
    bool   up{false};

    [[nodiscard]] bool ready() const { return up; }

    bool tcpListen(std::uint16_t port,
                   PortClass     which) {
        return up && stack->tcpListen(port, which);
    }

    TcpStream accept(std::uint16_t port) { return stack->accept(port); }
};

using DriverPool = TcpConnectionPool<DriverEth, 3>;

// What the port's BindReporter was told.
std::vector<BindEvent> bindEvents{};

void recordBind(BindEvent const& event) { bindEvents.push_back(event); }

// A link with a peer that can open connections on demand.
struct Board {
    NetFuzz::NullLink link;
    HostEth           eth{};

    Board() {
        FuzzClock::reset();
        link.stack.host.secret = NetFuzz::testKey(31 + KvasirTcpTest::keySalt);
        link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());
        eth.stack = &link.stack;
    }

    Board(Board const&)            = delete;
    Board& operator=(Board const&) = delete;

    void deliver(std::vector<std::byte>& seg) {
        IpAddr const src{peerIp};
        IpAddr const dst{ourIp};
        storeBigEndian<std::uint16_t>(seg, 16, 0);
        std::span<std::byte> const view{seg.data(), seg.size()};
        storeBigEndian<std::uint16_t>(seg,
                                      16,
                                      l4ChecksumIp(src,
                                                   dst,
                                                   std::to_underlying(IpProto::tcp),
                                                   std::span<std::byte const>{view}));
        link.stack.tcp.onSegment(L4In{src, dst, std::to_underlying(IpProto::tcp), view},
                                 FuzzClock::now());
    }

    static std::vector<std::byte> segment(std::uint16_t sport,
                                          std::uint16_t dport,
                                          std::uint32_t seq,
                                          std::uint32_t ack,
                                          std::uint8_t  flags) {
        std::vector<std::byte> out(20, std::byte{0});
        storeBigEndian<std::uint16_t>(out, 0, sport);
        storeBigEndian<std::uint16_t>(out, 2, dport);
        storeBigEndian<std::uint32_t>(out, 4, seq + KvasirTcpTest::peerShift);
        storeBigEndian<std::uint32_t>(out, 8, ack);
        out[12] = static_cast<std::byte>(5 << 4);
        out[13] = static_cast<std::byte>(flags);
        storeBigEndian<std::uint16_t>(out, 14, 65535);
        return out;
    }

    // Open one connection from `sport` to `dport` and drive it to Established.
    void openConnection(std::uint16_t sport,
                        std::uint16_t dport) {
        auto syn = segment(sport, dport, 5000, 0, tcp_flag::syn);
        deliver(syn);
        // The SYN-ACK's sequence is the stack's; find it to acknowledge.
        for(auto const& half : link.stack.tcp.backlog.entries) {
            if(half.active && half.remotePort == sport && half.localPort == dport) {
                auto ack = segment(sport, dport, 5001, (half.iss + 1U).value(), tcp_flag::ack);
                deliver(ack);
                return;
            }
        }
    }

    // How many of the stack's connection slots are still SPOKEN FOR.
    //
    // Deliberately `used`, not `state != Closed`. Tcp::release() is polite: it
    // sends a FIN and clears `used`, leaving the engine to reclaim the slot
    // once the close actually completes. So a released connection sits in
    // LastAck for a while and still has a non-Closed state - counting states
    // here would report a leak that is not one.
    [[nodiscard]] std::size_t stackSlotsClaimed() const {
        std::size_t claimed = 0;
        for(auto const& c : link.stack.tcp.conns) {
            if(c.used) { ++claimed; }
        }
        return claimed;
    }

    [[nodiscard]] auto* findConn(std::uint16_t sport,
                                 std::uint16_t dport) {
        for(auto& c : link.stack.tcp.conns) {
            if(c.state != TcpState::closed && c.remotePort == sport && c.localPort == dport) {
                return &c;
            }
        }
        return static_cast<decltype(link.stack.tcp.conns.data())>(nullptr);
    }
};

// ---------------------------------------------------------------------------

void testOpenStartsListening() {
    // Without this every "no connection arrived" below could be a port that
    // was never listening in the first place.
    Board board;
    Pool  pool{};
    auto  echo = pool.open(board.eth, echoPort);

    check(static_cast<bool>(echo), "an opened port is engaged");
    check(echo.number() == echoPort, "and reports the port it was opened on");

    board.openConnection(40000, echoPort);
    check(pool.activeCount() == 0, "a connection is not in the pool until it is accepted");
    check(echo.accept() == 1, "accept() takes the pending connection");
    check(pool.activeCount() == 1, "and it now occupies a pool slot");
}

void testADefaultPortIsInert() {
    // Services hold a Port by value and a default-constructed one is what they
    // have before they are wired up. Every operation on it must be a no-op
    // rather than a null dereference.
    Pool const          pool{};
    typename Pool::Port unbound{};
    check(!static_cast<bool>(unbound), "a default-constructed port is not engaged");
    check(!unbound.open(), "open() on it fails rather than crashing");
    check(unbound.accept() == 0, "accept() on it takes nothing");
    check(unbound.active() == 0, "active() on it is zero");
    check(!static_cast<bool>(unbound.take()), "take() on it yields no stream");
    unbound.service([](auto&) { check(false, "service() must not visit anything"); });
    unbound.closeAll();
    check(true, "service() and close_all() on it are no-ops");
}

void testListenIsIdempotent() {
    // Services call listen() on every pass rather than tracking a flag of their
    // own - the flag that historically latched and left a port dead for a whole
    // boot after one early failure.
    Board board;
    Pool  pool{};
    auto  echo = pool.open(board.eth, echoPort);
    for(int i = 0; i < 5; ++i) { check(echo.open() || i == 0, "open() can be called repeatedly"); }
    board.openConnection(40000, echoPort);
    check(echo.accept() == 1, "and the port still accepts afterwards");
}

void testAcceptRegistersAListenerThatOpenCouldNot() {
    // The listener table is small and can be full at the moment a port is
    // opened. The services used to re-assert `listen()` at the top of every
    // pass to cover that; now accept() and take() do it, so a service that
    // never heard of listen() still comes up once a slot frees.
    Board board;
    auto& stack = board.link.stack;
    for(std::size_t i = 0; i < stack.tcp.listeners.size(); ++i) {
        check(stack.tcpListen(static_cast<std::uint16_t>(50000 + i)), "filling a listener slot");
    }
    Pool pool{};
    auto echo = pool.open(board.eth, echoPort);
    check(echo.failure() == BindFailure::noListener,
          "open() could not listen: no slot, and says so");

    // A slot frees (a service shut down its listener).
    stack.tcp.listeners[0].active = false;
    check(echo.accept() == 0, "nothing is pending yet");
    check(echo.failure() == BindFailure::none, "but accept() registered the listener");
    board.openConnection(40000, echoPort);
    check(echo.accept() == 1, "and the port accepts a connection without anyone calling listen()");
}

void testFailureNamesTheDriverBeforeItIsReady() {
    // failure() is the reason a log line gives for a port that does not listen: before the driver is up its
    // refusal is `notReady` and reported as nothing, after it a full listener table is `noListener` and reported once.
    Board     board;
    DriverEth eth{};
    eth.stack = &board.link.stack;
    bindEvents.clear();
    DriverPool pool{};
    auto       echo = pool.open(eth, echoPort, PortClass::bulk, &recordBind);
    check(echo.failure() == BindFailure::notReady, "before ready() the port's failure is notReady");
    check(bindEvents.empty(), "  ... and a refusal before ready() is not reported");

    auto& stack = board.link.stack;
    for(std::size_t i = 0; i < stack.tcp.listeners.size(); ++i) {
        check(stack.tcpListen(static_cast<std::uint16_t>(50000 + i)), "filling a listener slot");
    }
    eth.up = true;
    check(echo.failure() == BindFailure::noListener,
          "after ready() a full listener table is noListener");
    check(bindEvents.size() == 1 && bindEvents.front().kind == BindEvent::Kind::failed
            && bindEvents.front().failure == BindFailure::noListener,
          "  ... reported once, as noListener");

    stack.tcp.listeners[0].active = false;
    check(echo.failure() == BindFailure::none, "a freed slot: no failure");
    board.openConnection(40000, echoPort);
    check(echo.accept() == 1, "  ... and the port accepts");
}

void testServiceAcceptsBeforeItServes() {
    // One call per pass. A service that only ever calls service() must still
    // see its connections - accept() used to be a separate, forgettable call.
    Board board;
    Pool  pool{};
    auto  echo = pool.open(board.eth, echoPort);

    board.openConnection(40000, echoPort);
    int served = 0;
    echo.service([&](typename Pool::Port::Stream&) { ++served; });
    check(served == 1, "service() alone accepts the pending connection and serves it");
    check(pool.activeCount() == 1, "and it occupies a pool slot");

    board.openConnection(40001, echoPort);
    int greeted = 0;
    served      = 0;
    echo.service([&](typename Pool::Port::Stream&) { ++served; },
                 [&](typename Pool::Port::Stream& connection) {
                     ++greeted;
                     check(connection.remotePort() == 40001, "on_accept sees the NEW connection");
                 });
    check(greeted == 1, "on_accept is called once, for the newly accepted one");
    check(served == 2, "and both connections are then served");

    served = 0;
    echo.serveAll([&](typename Pool::Port::Stream&) { ++served; });
    check(served == 2, "serve_all() visits without accepting");
    board.openConnection(40002, echoPort);
    served = 0;
    echo.serveAll([&](typename Pool::Port::Stream&) { ++served; });
    check(served == 2, "a pending connection is left pending by serve_all()");
}

void testAcceptDrainsEveryPendingConnection() {
    Board board;
    Pool  pool{};
    auto  echo = pool.open(board.eth, echoPort);

    board.openConnection(40000, echoPort);
    board.openConnection(40001, echoPort);

    std::size_t seen     = 0;
    auto const  accepted = echo.accept([&](typename Pool::Port::Stream& connection) {
        ++seen;
        check(connection.localPort() == echoPort, "each accepted connection is on this port");
    });
    check(accepted == 2, "one accept() call drains both pending connections");
    check(seen == 2, "and the callback ran once per connection");
    check(echo.active() == 2, "both are active on the port");
}

void testPortsDoNotSeeEachOthersConnections() {
    // The whole reason the pool exists. An echo service and an admin service
    // share one bounded set of slots and must never touch each other's
    // sockets.
    Board board;
    Pool  pool{};
    auto  echo  = pool.open(board.eth, echoPort);
    auto  admin = pool.open(board.eth, adminPort);

    board.openConnection(40000, echoPort);
    board.openConnection(40001, adminPort);
    check(echo.accept() == 1, "the echo port accepts its own connection");
    check(admin.accept() == 1, "the admin port accepts its own connection");

    check(echo.active() == 1, "the echo port sees exactly one connection");
    check(admin.active() == 1, "the admin port sees exactly one connection");
    check(pool.activeCount() == 2, "and the pool holds both");

    std::size_t echoVisited = 0;
    echo.service([&](typename Pool::Port::Stream& connection) {
        ++echoVisited;
        check(connection.localPort() == echoPort,
              "service() on the echo port visits only echo connections");
    });
    check(echoVisited == 1, "service() visited one connection, not both");

    // Tearing one port down must leave the other alone.
    echo.closeAll();
    check(echo.active() == 0, "close_all() on the echo port releases its connections");
    check(admin.active() == 1, "and leaves the admin port's connection untouched");
}

void testAFullPoolLeavesTheSurplusQueuedInTheStack() {
    // The pool holds three slots and the stack four connections. The fourth
    // is NOT taken: accept() used to take it and then discover there was no
    // slot, and the stream's destructor closed it - so under load a client
    // saw its connection accepted and FIN'd without a byte exchanged. It
    // stays in the stack's accept queue, where
    // keepalive and the user timeout bound its wait, and is taken the
    // moment a slot frees.
    Board board;
    Pool  pool{};
    auto  echo = pool.open(board.eth, echoPort);

    for(std::uint16_t i = 0; i < 4; ++i) {
        board.openConnection(static_cast<std::uint16_t>(40000 + i), echoPort);
    }
    check(board.stackSlotsClaimed() == 4, "the stack has four connections open");

    auto const accepted = echo.accept();
    check(accepted == 3, "the pool accepts exactly as many as it has slots");
    check(pool.full(), "and reports itself full");
    check(pool.activeCount() == 3, "with every slot occupied");
    check(board.stackSlotsClaimed() == 4,
          "the connection the pool could not hold is still open and queued, not closed behind the "
          "client's back");

    // Free one slot: the fourth connection is taken on the next accept().
    bool freed = false;
    echo.service([&](auto& stream) {
        if(!freed) {
            stream.reset();
            freed = true;
        }
    });
    check(echo.accept() == 1, "once a slot frees, the waiting connection is accepted");
    check(pool.full(), "and the pool is full again");
}

void testTakeHandsOverSoleOwnership() {
    // A service that wants one socket of its own holds it across polls instead
    // of parking it in the pool.
    Board board;
    Pool  pool{};
    auto  admin = pool.open(board.eth, adminPort);

    board.openConnection(40002, adminPort);
    auto const held = admin.take();
    check(static_cast<bool>(held), "take() yields the pending connection");
    check(held.localPort() == adminPort, "on the port it was taken from");
    check(pool.activeCount() == 0, "and it does not occupy a pool slot");
    check(admin.active() == 0, "nor is it visited by the port's service()");

    check(!static_cast<bool>(admin.take()), "a second take() with nothing pending is empty");
}

// The peers' ports in the order one pass serves them, a pass per string.
std::string servedInOrder(typename Pool::Port& port) {
    std::string order;
    port.serveAll([&](typename Pool::Port::Stream& connection) {
        order += (order.empty() ? "" : " ") + std::to_string(connection.remotePort());
    });
    return order;
}

void testEachConnectionIsServedFirstInItsTurn() {
    // What the connections of a port share runs out within a pass - the arena's blocks for their send queues, most of
    // all: the one served first gets them. The same one every pass left the last ones without.
    Board board;
    Pool  pool{};
    auto  echo = pool.open(board.eth, echoPort);
    board.openConnection(40000, echoPort);
    board.openConnection(40001, echoPort);
    board.openConnection(40002, echoPort);
    check(echo.accept() == 3, "three connections on a port");

    check(servedInOrder(echo) == "40000 40001 40002", "a pass serves each once");
    check(servedInOrder(echo) == "40001 40002 40000", "the next begins with the second");
    check(servedInOrder(echo) == "40002 40000 40001", "then with the third");
    check(servedInOrder(echo) == "40000 40001 40002", "and with the first again");
}

void testAFreeSlotGivesNobodyTwoTurns() {
    // Two connections with a free slot between them: the one behind the gap is not first twice as often.
    Board board;
    Pool  pool{};
    auto  echo = pool.open(board.eth, echoPort);
    board.openConnection(40000, echoPort);
    board.openConnection(40001, echoPort);
    board.openConnection(40002, echoPort);
    check(echo.accept() == 3, "three connections on a port");
    echo.serveAll([&](typename Pool::Port::Stream& connection) {
        if(connection.remotePort() == 40001) { connection.reset(); }
    });
    check(echo.active() == 2, "the middle one gone, its slot is free");

    int first = 0;
    for(int pass = 0; pass < 12; ++pass) {
        if(servedInOrder(echo).starts_with("40000")) { ++first; }
    }
    check(first == 6, "each of the two is first in half of the passes");
}

void testTheTurnsOfAPortAreItsOwn() {
    // Two ports of one pool, each served once a pass: one's turns do not move the other's.
    Board board;
    Pool  pool{};
    auto  echo  = pool.open(board.eth, echoPort);
    auto  admin = pool.open(board.eth, adminPort);
    board.openConnection(40000, echoPort);
    board.openConnection(40001, echoPort);
    check(echo.accept() == 2, "two connections on the echo port");
    board.openConnection(40002, adminPort);
    check(admin.accept() == 1, "one on the admin port");

    int first = 0;
    for(int pass = 0; pass < 12; ++pass) {
        if(servedInOrder(echo) == "40000 40001") { ++first; }
        check(servedInOrder(admin) == "40002", "the admin port serves its own");
    }
    check(first == 6, "each of the echo port's two is first in half of the passes");
}

void testAClosedConnectionFreesItsSlot() {
    // Slots free themselves: a stream that has reached Closed is reset on the
    // next service() pass. Without it a pool fills up permanently after enough
    // connections have come and gone.
    Board board;
    Pool  pool{};
    auto  echo = pool.open(board.eth, echoPort);

    board.openConnection(40000, echoPort);
    check(echo.accept() == 1, "a connection is accepted");
    check(pool.activeCount() == 1, "and occupies a slot");

    // Walk the close all the way to Closed. Anything short of that leaves the
    // connection in CloseWait or LastAck, where `closed()` is false and the
    // slot is correctly still held - so a sloppy teardown here would test
    // nothing.
    auto const* conn = board.findConn(40000, echoPort);
    check(conn != nullptr, "the connection is findable in the stack");
    // check() records and continues, so the dereferences below need their own
    // guard - without it a genuine failure here becomes a null dereference and
    // the run aborts before reporting anything.
    if(conn == nullptr) { return; }

    // 1. The peer closes first: we move to CloseWait.
    auto fin
      = Board::segment(40000, echoPort, 5001, conn->sndNxt.value(), tcp_flag::fin | tcp_flag::ack);
    board.deliver(fin);
    check(conn->state == TcpState::closeWait, "the peer's FIN moves us to CloseWait");
    check(pool.activeCount() == 1, "and the slot is still held while the close is in progress");

    // 2. Our side closes: we send our own FIN and move to LastAck.
    echo.service([](typename Pool::Port::Stream& connection) { connection.close(); });
    board.link.stack.tcp.service(FuzzClock::now());
    check(conn->state == TcpState::lastAck, "closing our end moves us to LastAck");
    check(pool.activeCount() == 1, "the slot is still held until the peer acknowledges");

    // 3. The peer acknowledges our FIN. Now, and only now, we are Closed.
    auto last = Board::segment(40000, echoPort, 5002, conn->sndNxt.value(), tcp_flag::ack);
    board.deliver(last);
    check(conn->state == TcpState::closed, "the peer's final ack completes the close");

    // The pool frees the slot on the next service pass, not before.
    echo.service([](typename Pool::Port::Stream&) {});
    check(pool.activeCount() == 0, "the slot is released once the connection reaches Closed");

    // And the freed slot is reusable, which is the point of freeing it.
    board.openConnection(40010, echoPort);
    check(echo.accept() == 1, "the freed slot takes a new connection");
}

void testServiceFinishesAHalfClosedConnectionOnceDrained() {
    // The rule every service used to spell out for itself - "the peer has
    // hung up and left nothing behind: finish the close rather than sit in
    // CloseWait holding a pool slot" - and that ControlService got wrong once
    // (it needed a flag of its own to tell CloseWait from SynSent, and held a
    // slot for twenty seconds until it had one). Port::service() applies it,
    // so a service that only reads and writes never writes it again.
    Board board;
    Pool  pool{};
    auto  echo = pool.open(board.eth, echoPort);

    board.openConnection(40000, echoPort);
    check(echo.accept() == 1, "a connection is accepted");
    auto const* conn = board.findConn(40000, echoPort);
    check(conn != nullptr, "the connection is findable in the stack");
    if(conn == nullptr) { return; }

    // The peer sends four bytes and its FIN in one segment.
    auto dataFin = Board::segment(40000,
                                  echoPort,
                                  5001,
                                  conn->sndNxt.value(),
                                  tcp_flag::fin | tcp_flag::ack | tcp_flag::psh);
    dataFin.insert(dataFin.end(), {std::byte{'p'}, std::byte{'i'}, std::byte{'n'}, std::byte{'g'}});
    board.deliver(dataFin);
    check(conn->state == TcpState::closeWait, "the peer's FIN moves us to CloseWait");

    // A pass that does NOT read: the bytes are still owed to the service, so
    // the connection must stay open for it.
    echo.service([](typename Pool::Port::Stream&) {});
    board.link.stack.tcp.service(FuzzClock::now());
    check(conn->state == TcpState::closeWait, "unread bytes keep a half-closed connection open");

    // A pass that reads everything: nothing is owed any more, the close is
    // finished for the service.
    std::array<std::byte, 16> buf{};
    echo.service([&](typename Pool::Port::Stream& connection) { (void)connection.receive(buf); });
    board.link.stack.tcp.service(FuzzClock::now());
    check(conn->state == TcpState::lastAck, "once drained, service() closes our end");

    // And a port that asks to be left alone is left alone.
    Board board2;
    Pool  pool2{};
    auto  manual = pool2.open(board2.eth, echoPort);
    board2.openConnection(40001, echoPort);
    check(manual.accept() == 1, "a second connection, on a port that manages its own close");
    auto const* conn2 = board2.findConn(40001, echoPort);
    if(conn2 == nullptr) { return; }
    auto fin2
      = Board::segment(40001, echoPort, 5001, conn2->sndNxt.value(), tcp_flag::fin | tcp_flag::ack);
    board2.deliver(fin2);
    manual.service([](typename Pool::Port::Stream&) {}, PeerClose::leaveToService);
    board2.link.stack.tcp.service(FuzzClock::now());
    check(conn2->state == TcpState::closeWait,
          "PeerClose::leave_to_service leaves it in CloseWait");
}

void testPoolCloseAllReleasesEveryPort() {
    Board board;
    Pool  pool{};
    auto  echo  = pool.open(board.eth, echoPort);
    auto  admin = pool.open(board.eth, adminPort);

    board.openConnection(40000, echoPort);
    board.openConnection(40001, adminPort);
    (void)echo.accept();
    (void)admin.accept();
    check(pool.activeCount() == 2, "two connections across two ports");

    pool.closeAll();
    check(pool.empty(), "close_all() on the pool releases every port's connections");
    check(echo.active() == 0 && admin.active() == 0, "and both ports report nothing active");
}

}   // namespace

int main() {
    std::printf("TCP connection pool\n");
    // The whole suite, once for each place in the sequence space the peer may be (TcpPeerShift.hpp).
    KvasirTcpTest::forEachPeerShift([] {
        testOpenStartsListening();
        testADefaultPortIsInert();
        testListenIsIdempotent();
        testAcceptRegistersAListenerThatOpenCouldNot();
        testFailureNamesTheDriverBeforeItIsReady();
        testServiceAcceptsBeforeItServes();
        testAcceptDrainsEveryPendingConnection();
        testPortsDoNotSeeEachOthersConnections();
        testAFullPoolLeavesTheSurplusQueuedInTheStack();
        testTakeHandsOverSoleOwnership();
        testEachConnectionIsServedFirstInItsTurn();
        testAFreeSlotGivesNobodyTwoTurns();
        testTheTurnsOfAPortAreItsOwn();
        testAClosedConnectionFreesItsSlot();
        testServiceFinishesAHalfClosedConnectionOnceDrained();
        testPoolCloseAllReleasesEveryPort();
    });

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

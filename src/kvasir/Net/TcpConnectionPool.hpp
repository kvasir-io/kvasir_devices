#pragma once
// TcpConnectionPool<Eth, N> - the one place a device's TCP connections live,
// shared by services that do not know about each other.
//
// A service asks the pool for a *port* and gets a `Port` back. Everything it
// can then do is scoped to that port: it accepts on it, it services the
// connections that arrived on it, and it can take sole ownership of one of
// them. It never sees - and cannot touch - any other service's connections,
// which is what lets an echo service, a sink service and a command server be
// written, tested and moved around independently while still drawing from one
// bounded set of slots.
//
//   TcpConnectionPool<Eth, Eth::TcpPoolSize> clients;
//
//   auto echoPort  = clients.open(eth, 8080);
//   auto adminPort = clients.open(eth, 8083);
//
//   // A service that serves many connections at once - one call per pass,
//   // which accepts what is pending and then serves everything on the port:
//   echoPort.service([](auto& connection) { /* receive / send / close */ });
//   // ...with a line when a connection arrives:
//   echoPort.service([](auto& connection) { /* ... */ },
//                    [](auto& connection) { NET_LOG_D("from {}", connection.remote_ip()); });
//
//   // A service that wants ONE socket of its own, held across polls:
//   if(!held) { held = adminPort.take(); }
//
// Slots free themselves: a stream that reaches the Closed state is reset (its
// stack slot returns to the connection pool) on the next service() pass. The
// pool holds handles, not buffers - the memory that matters is the stack's
// connection pool, which this only ever borrows from.

#include "NetTraits.hpp"
#include "kvasir/Net/Hot.hpp"

#include <algorithm>
#include <array>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <utility>

namespace Kvasir::Net {

// What Port::service() does with a connection whose peer has sent its FIN.
//
//   finishWhenDrained  once the service has consumed everything the peer
//                        sent, close our side too. The right answer for a
//                        service that only reads and writes - which is every
//                        one of them that used to spell this rule out for
//                        itself, and one of which got it wrong (a flag to
//                        tell CloseWait from SynSent, and a slot held for
//                        twenty seconds until it had one).
//   leave_to_service     the service decides; it has something left to say
//                        after the peer has finished (a reply to a request
//                        that ended with a shutdown(SHUT_WR)).
enum class PeerClose : std::uint8_t { finishWhenDrained, leaveToService };

template<typename Eth, std::size_t MaxConnections>
class TcpConnectionPool {
public:
    using Stream = typename Eth::TcpStream;

    static constexpr std::size_t capacity = MaxConnections;

    // One port's view of the pool. Copyable and cheap: a service stores one
    // by value and needs nothing else. The bind-report streak state rides in
    // each copy, which is right - the copy a service holds is the one whose
    // open() calls it sees.
    class Port {
    public:
        using Stream = typename Eth::TcpStream;
        using Clock  = typename Eth::Clock;

        Port() = default;

        Port(Eth&               eth,
             TcpConnectionPool& pool,
             std::uint16_t      port,
             PortClass          which  = PortClass::bulk,
             BindReporter       report = nullptr)
          : eth_{&eth}
          , pool_{&pool}
          , port_{port}
          , class_{which}
          , report_{report} {}

        // What the connections on this port are for. Lets a service assert
        // that the port it was handed matches the class its own comment
        // argues for - see checkPortClass in Node.hpp.
        [[nodiscard]] PortClass portClass() const { return class_; }

        [[nodiscard]] std::uint16_t number() const { return port_; }

        [[nodiscard]] explicit operator bool() const { return eth_ != nullptr; }

        // Register the listener. Idempotent and cheap, so a service can call it
        // on every pass rather than tracking a "did I listen yet" flag of its
        // own - which is the flag that historically latched and left a port
        // dead for the rest of a boot after one early failure. Named open(),
        // as UdpPort's is: a TCP port and a UDP port have the same lifecycle
        // triad (open / reset / failure) and now spell it the same.
        //
        // Failure and recovery are reported through the BindReporter, once
        // per transition, exactly as UdpPort does - because a full
        // listener table used to be visible only as an unexplained connection
        // refused: `(void)listen()` on every pass meant nothing ever LOOKED
        // at the false. Start-up registrations are not "recovered".
        //
        // A refusal from a driver that is not up yet is not a failure and is
        // not reported: the real drivers refuse tcpListen() until ready(),
        // every service opens its port at construction, a second or more
        // before the link is, and the result used to be five "out of TCP
        // listener slots" lines on every boot that said something false about
        // a table with room in it. The listen is still attempted (a bare
        // stack accepts it, and then the port simply is registered early);
        // when it is refused before ready() the streak is left alone, so the
        // registration on the first pass after the driver is up is a start-up
        // one, not a recovery. failure() says `notReady` in the meantime.
        [[NET_HOT]] bool open() {
            if(eth_ == nullptr) { return false; }
            bool const ok = eth_->tcpListen(port_, class_);
            if(ok) {
                if(failing_ && listenedOnce_ && report_ != nullptr) {
                    report_(BindEvent{.port  = port_,
                                      .kind  = BindEvent::Kind::recovered,
                                      .proto = BindEvent::Proto::tcp});
                }
                listenedOnce_ = true;
                failing_      = false;
            } else {
                if(!driverReady()) { return false; }
                if(!failing_ && report_ != nullptr) {
                    report_(BindEvent{.port    = port_,
                                      .kind    = BindEvent::Kind::failed,
                                      .failure = BindFailure::noListener,
                                      .proto   = BindEvent::Proto::tcp});
                }
                failing_ = true;
            }
            return ok;
        }

        // Why open() would fail right now: the driver is not up, or every
        // listener slot is taken - the only two ways, so this is a yes/no with
        // a name, for the log line that says so.
        [[nodiscard]] BindFailure failure() {
            if(open()) { return BindFailure::none; }
            return driverReady() ? BindFailure::noListener : BindFailure::notReady;
        }

        // Sole ownership of the next newly established connection on this port,
        // for a service that holds its own single socket. Empty when there is
        // none - which is a value, not an error.
        //
        // Opens first, as accept() does: every service used to start with
        // `(void)port_.listen();` and the one that forgot had a dead port.
        [[nodiscard]] [[NET_HOT]] Stream take() {
            if(eth_ == nullptr) { return Stream{}; }
            (void)open();
            return eth_->accept(port_);
        }

        // Drain every pending connection on this port into free pool slots,
        // calling `on_accept(stream)` for each. When the pool is full the
        // pending connections are LEFT in the stack's accept queue (where
        // keepalive and the user timeout bound how long they wait) rather
        // than taken and closed: this used to call accept() first and find
        // the slot second, so under load a client saw its connection accepted
        // and then FIN'd without a byte exchanged.
        template<typename OnAccept>
        [[NET_HOT]] std::size_t accept(OnAccept&& onAccept) {
            if(eth_ == nullptr) { return 0; }
            // Re-asserted on every pass, cheaply (Tcp::listen is idempotent):
            // a listener that could not be registered while the link was
            // coming up is registered here, the next time anyone asks.
            if(!open()) { return 0; }
            std::size_t accepted = 0;
            while(true) {
                Stream* slot = pool_->freeSlot();
                if(slot == nullptr) { break; }   // full: leave them queued
                auto stream = eth_->accept(port_);
                if(!stream) { break; }
                *slot = std::move(stream);
                onAccept(*slot);
                ++accepted;
            }
            return accepted;
        }

        std::size_t accept() {
            return accept([](Stream&) {});
        }

        // The whole of a service's pass: accept what is pending, then
        // `serve(stream)` for every connection on THIS port; closed ones are
        // then released. Connections belonging to other ports are not visited.
        //
        // `on_accept(stream)` is called once for each newly taken connection,
        // before it is served - the place for the "connected from" line. The
        // overload without it accepts silently. Either way the service makes
        // ONE call per pass; it used to make two, and the accept half was the
        // same three lines in every service that had it.
        //
        // After `serve`, a connection whose peer has finished and whose bytes
        // have all been consumed is closed here (see PeerClose) - so the
        // service never has to know that CloseWait exists.
        template<typename Service,
                 typename OnAccept>
            requires std::invocable<OnAccept&,
                                    Stream&>
        void service(Service&&  serve,
                     OnAccept&& onAccept,
                     PeerClose  peerClose = PeerClose::finishWhenDrained) {
            (void)accept(onAccept);
            serveAll(serve, peerClose);
        }

        template<typename Service>
        void service(Service&& serve,
                     PeerClose peerClose = PeerClose::finishWhenDrained) {
            (void)accept();
            serveAll(serve, peerClose);
        }

        // `serve` only: nothing pending is taken. For a pass that must not
        // grow the set of connections it is visiting (a teardown, a test).
        //
        // Each connection once, from the one behind the first of the last pass: what they share runs out within a
        // pass - the arena's blocks for their send queues - and the first one served gets it.
        template<typename Service>
        void serveAll(Service&& serve,
                      PeerClose peerClose = PeerClose::finishWhenDrained) {
            if(pool_ == nullptr) { return; }
            pool_->forEachFrom(begin_, port_, [&](Stream& connection) {
                serve(connection);
                if(peerClose == PeerClose::finishWhenDrained && connection.peerClosed()
                   && connection.available() == 0 && !connection.closed())
                {
                    connection.close();
                }
                if(connection.closed()) { connection.reset(); }
            });
        }

        // Drop every connection on this port (teardown after a link loss).
        void closeAll() {
            if(pool_ != nullptr) {
                pool_->forEachOn(port_, [](Stream& connection) { connection.reset(); });
            }
        }

        [[nodiscard]] std::size_t active() const {
            std::size_t engaged = 0;
            if(pool_ != nullptr) {
                pool_->forEachOn(port_, [&](Stream&) { ++engaged; });
            }
            return engaged;
        }

    private:
        Eth*               eth_{};
        TcpConnectionPool* pool_{};
        std::uint16_t      port_{};
        PortClass          class_{PortClass::bulk};
        BindReporter       report_{nullptr};
        std::size_t        begin_{0};   // the slot the next serveAll() begins at
        bool               listenedOnce_{false};
        bool               failing_{false};

        // A bare stack (the host tests' link) has no driver and no ready();
        // it is always up.
        [[nodiscard]] bool driverReady() const {
            if constexpr(requires {
                             { eth_->ready() } -> std::convertible_to<bool>;
                         })
            {
                return eth_->ready();
            } else {
                return true;
            }
        }
    };

    // Hand a service its port. Listening starts here so that the caller cannot
    // forget, and is retried by Port::open() while the link is coming up.
    // `which` says what the connections on this port are for; a service
    // listener's connections take no place among those that reserve from the
    // shared arena.
    [[nodiscard]] Port open(Eth&          eth,
                            std::uint16_t port,
                            PortClass     which  = PortClass::bulk,
                            BindReporter  report = nullptr) {
        Port opened{eth, *this, port, which, report};
        (void)opened.open();
        return opened;
    }

    [[nodiscard]] std::size_t activeCount() const {
        return static_cast<std::size_t>(std::ranges::count_if(slots_, [](Stream const& slot) {
            return static_cast<bool>(slot);
        }));
    }

    [[nodiscard]] bool empty() const { return activeCount() == 0; }

    [[nodiscard]] bool full() const { return activeCount() == MaxConnections; }

    // Release everything, regardless of port.
    void closeAll() {
        for(auto& slot : slots_) { slot.reset(); }
    }

private:
    [[NET_HOT]] Stream* freeSlot() {
        auto const found = std::ranges::find_if(slots_, [](Stream const& slot) { return !slot; });
        return found == slots_.end() ? nullptr : &*found;
    }

    template<typename Visitor>
    void forEachOn(std::uint16_t port,
                   Visitor&&     visit) {
        for(auto& slot : slots_) {
            if(slot && slot.localPort() == port) { visit(slot); }
        }
    }

    // The same from the slot `begin` on and round; the next time begins behind the first one of this.
    template<typename Visitor>
    void forEachFrom(std::size_t&  begin,
                     std::uint16_t port,
                     Visitor&&     visit) {
        std::size_t at    = begin;
        bool        first = true;
        for(std::size_t unvisited = MaxConnections; unvisited != 0; --unvisited) {
            auto& slot = slots_[at];
            at         = at + 1 == MaxConnections ? 0 : at + 1;
            if(!slot || slot.localPort() != port) { continue; }
            if(std::exchange(first, false)) { begin = at; }
            visit(slot);
        }
    }

    std::array<Stream, MaxConnections> slots_{};
};

// What node.tcp() hands out, nameable without spelling the pool: the TCP
// twin of UdpPort<Eth>.
template<typename Eth, std::size_t N>
using TcpPort = typename TcpConnectionPool<Eth, N>::Port;

}   // namespace Kvasir::Net

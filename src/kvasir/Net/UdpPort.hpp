#pragma once
// UdpPort<Eth> - a UDP port a service owns, that opens itself.
//
// The UDP analogue of TcpConnectionPool::Port: a service holds one of these
// instead of a bare socket handle and never has to think about *when* the port
// gets bound. Every pass it calls service(handler) - which opens, then drains
// - or open() and then uses the socket through operator->; either way it gets
// a bound socket or nothing.
//
// Retrying every pass rather than binding once is the whole point. The socket
// table is a shared, bounded resource - DNS and SNTP hold ephemeral sockets
// around an exchange - so a bind can fail for a few hundred milliseconds at
// start-up and succeed immediately afterwards. Code that bound once and
// latched a "listening" flag left that port dead until the next reboot, which
// from the outside is indistinguishable from a firewall.
//
// Re-binding a port that is already bound returns an empty handle, and
// assigning that over a working one would close the socket that was serving.
// So the open is guarded, and reset() is the only way to give the port up.

#include "kvasir/Net/Hot.hpp"
#include "kvasir/Net/NetTraits.hpp"

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>

namespace Kvasir::Net {

// BindEvent and BindReporter live beside BindFailure in NetTraits.hpp: the
// TCP listener path reports through the same hook, and a shared event type
// is what lets Node supply one log line for both.

template<typename Eth>
class UdpPort {
public:
    using Socket = typename Eth::UdpSocket;
    using Clock  = typename Eth::Clock;

    // `which` says what the port is for, which is what decides how deep its
    // receive queue is. A command or discovery port that answers one request
    // at a time is `service`; a port that carries a stream is `bulk`.
    UdpPort(Eth&                   eth,
            std::uint16_t          port,
            Kvasir::Net::PortClass which  = Kvasir::Net::PortClass::bulk,
            BindReporter           report = nullptr)
      : eth_{&eth}
      , port_{port}
      , class_{which}
      , report_{report} {}

    UdpPort(UdpPort&&)                 = default;
    UdpPort& operator=(UdpPort&&)      = default;
    UdpPort(UdpPort const&)            = delete;
    UdpPort& operator=(UdpPort const&) = delete;
    ~UdpPort()                         = default;

    [[nodiscard]] std::uint16_t number() const { return port_; }

    // What this port is for - see TcpConnectionPool::Port::portClass().
    [[nodiscard]] Kvasir::Net::PortClass portClass() const { return class_; }

    // Bind if not bound. Returns whether the port is usable afterwards.
    // `recovered` is reported through the return of wasRecovered() rather
    // than logged here, so the log line names the service rather than this
    // helper.
    [[NET_HOT]] bool open() {
        recovered_  = false;
        justFailed_ = false;
        if(!socket_) {
            socket_ = eth_->openUdp(port_, class_);
            if(socket_) {
                recovered_ = openedOnce_;
            } else {
                justFailed_ = !failing_;
            }
            openedOnce_ = openedOnce_ || static_cast<bool>(socket_);
            failing_    = !socket_;
            if(report_ != nullptr && recovered_) {
                report_(BindEvent{.port  = port_,
                                  .kind  = BindEvent::Kind::recovered,
                                  .proto = BindEvent::Proto::udp});
            }
            if(report_ != nullptr && justFailed_) {
                report_(BindEvent{.port    = port_,
                                  .kind    = BindEvent::Kind::failed,
                                  .failure = socket_.failure(),
                                  .proto   = BindEvent::Proto::udp});
            }
        }
        return static_cast<bool>(socket_);
    }

    // True for exactly one open() call: the one that re-bound a port which had
    // been bound before and was lost. Start-up binds are not "recovered".
    [[nodiscard]] bool wasRecovered() const { return recovered_; }

    // True for the FIRST open() of a failing streak, so the caller can report
    // it once instead of once per poll.
    [[nodiscard]] bool justFailed() const { return justFailed_; }

    // Why the last open() failed - see BindFailure. `none` while bound.
    [[nodiscard]] BindFailure failure() const { return socket_.failure(); }

    [[nodiscard]] explicit operator bool() const { return static_cast<bool>(socket_); }

    // The whole of a service's pass: bind if needed, then `handle(Datagram&)`
    // for every waiting datagram - the mirror of TcpConnectionPool::Port::
    // service(). A service written against this cannot forget open(): every
    // one of the five UDP services used to carry `if(!port_.open()) return;`
    // by hand, and a sixth that forgot would have been silently deaf, which is
    // the bug class this type exists to end. `service<N>` is the copying form
    // (a stack buffer of N bytes; see UdpSocket::drain).
    template<typename Handler>
    void service(Handler&& handle) {
        if(!open()) { return; }
        socket_.drain(handle);
    }

    template<std::size_t BufferBytes,
             typename Handler>
    void service(Handler&& handle) {
        if(!open()) { return; }
        socket_.template drain<BufferBytes>(handle);
    }

    // service() for one that answers each datagram, an echo: hands a datagram over only while the driver's staging
    // ring has room for the answer, the others wait in the queue for the next pass. With service() a burst longer than
    // the room lost its last answers.
    //
    // It is the link that is waited for, not a destination: an answer to a neighbour whose hardware address is not
    // known yet waits in the neighbour cache, not in the ring, and holds back none behind it. Services take their
    // turns as with service(): one before this one may fill the ring in every pass. So the wait has an end
    // (answerWithin).
    template<typename Handler>
    void answer(Handler&& handle) {
        if(!open()) { return; }
        while(mayAnswer()) {
            if(auto received = socket_.receive()) { handle(*received); }
        }
    }

    template<std::size_t BufferBytes,
             typename Handler>
    void answer(Handler&& handle) {
        // Asked first: zeroing the buffer is the costly part of a pass with nothing to answer (UdpSocket::drain).
        if(!open() || !mayAnswer()) { return; }
        std::array<std::byte, BufferBytes> buffer{};
        do {
            if(auto received = socket_.receive(std::span<std::byte>{buffer})) { handle(*received); }
        } while(mayAnswer());
    }

    // Found no room for one answer in this time, the port gives up what waits (`udp_send_refused`): who asked may
    // have asked again by then - an application without a measured round trip waits 1 s, RFC 8085 section 3.1.1.
    static constexpr std::chrono::seconds answerWithin{1};

    // The socket itself, for a service that sends outside a drain (a source
    // that emits unsolicited). Does NOT open - a side effect in an accessor
    // would hide the bind; call open() or service() first.
    Socket* operator->() { return &socket_; }

    Socket const* operator->() const { return &socket_; }

    // Give the socket back (link lost, role switch). The next open() re-binds.
    void reset() {
        socket_ = Socket{};
        // Deliberately keeps `opened_once_`: a port that comes back after a
        // teardown IS a recovery, and saying so is how a silently unbound
        // service gets noticed.
    }

private:
    // A datagram waits and there is room for its answer.
    [[nodiscard]] [[NET_HOT]] bool mayAnswer() {
        if(!socket_.pending()) { return false; }
        if(socket_.roomToSend()) { return true; }
        socket_.waitForRoom(Clock::now(), answerWithin);
        return false;
    }

    Eth*                   eth_{};
    std::uint16_t          port_{};
    Kvasir::Net::PortClass class_{Kvasir::Net::PortClass::bulk};
    BindReporter           report_{nullptr};
    Socket                 socket_{};
    bool                   openedOnce_{false};
    bool                   recovered_{false};
    bool                   failing_{false};
    bool                   justFailed_{false};
};

}   // namespace Kvasir::Net

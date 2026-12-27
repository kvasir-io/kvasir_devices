#pragma once
// UdpClient<Eth> - datagrams to a name or an address, with the resolution and
// the ephemeral socket handled once, here.
//
//   UdpClient<Eth> telemetry{eth, node.host().dns()};
//   telemetry.open("collector.example", 9999);
//   ...
//   telemetry.service(tick);                     // every pass
//   if(telemetry) { telemetry.send(payload); }
//
// The TCP half of this existed (TcpClient); the UDP half was assembled
// privately by every component that sends datagrams by name - SNTP and slook
// each carry their own resolve-then-send state machine, and an application
// wanting the same thing would have copied one of them. This is that state
// machine with its phases and failures named, in TcpClient's exact shape, so
// knowing one is knowing both.
//
// What it deliberately is NOT: a connection. UDP has no handshake, so `ready`
// means "the name resolved and a socket is held", not "the peer exists" -
// nothing here can know that. Replies, if the protocol has them, arrive on
// socket() and are the application's to read; a datagram service that BINDS a
// known port wants UdpPort instead.

#include "kvasir/Net/Dns.hpp"
#include "kvasir/Net/EphemeralPort.hpp"
#include "kvasir/Net/Handles.hpp"
#include "kvasir/Net/NetStack.hpp"
#include "kvasir/Net/NetTraits.hpp"
#include "kvasir/Net/Tick.hpp"
#include "kvasir/Net/Udp.hpp"

#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>
#include <utility>

namespace Kvasir::Net {

template<typename Eth>
class UdpClient {
public:
    using Clock      = typename Eth::Clock;
    using Stack      = typename Eth::Stack;
    using Traits     = typename Eth::Traits;
    using time_point = typename Clock::time_point;
    using Resolver   = DnsClient<Stack, Clock, Traits>;
    using Lookup     = DnsLookup<Resolver>;
    // Derived from the stack rather than asking Eth for an alias, so the
    // class is usable against anything that has one (the host tests hand it
    // a bare stack wrapper).
    using Socket = decltype(std::declval<Stack&>().openUdp(std::uint16_t{}, PortClass::service));

    enum class State : std::uint8_t {
        idle,        // nothing asked for, or reset()
        resolving,   // open(name): waiting for the resolver
        ready,       // send() works; socket() carries any replies
        failed,      // failure() says why
    };

    // Shared with TcpClient (NetTraits.hpp): `connection` never occurs here,
    // UDP has nothing to end.
    using Failure = ClientFailure;

    UdpClient(Eth&      eth,
              Resolver& dns)
      : eth_{eth}
      , dns_{dns} {}

    UdpClient(UdpClient const&)            = delete;
    UdpClient& operator=(UdpClient const&) = delete;
    // Movable so a factory (Node::udpClient) can hand one out; the
    // references it holds move with it.
    UdpClient(UdpClient&&) noexcept            = default;
    UdpClient& operator=(UdpClient&&) noexcept = delete;

    // Aim at `ip:port`. Returns whether the client is ready afterwards -
    // false means failure() already says why. Anything in progress is
    // dropped first.
    bool open(IpAddr        ip,
              std::uint16_t port) {
        reset();
        return acquire(ip, port);
    }

    // The same, by name. `resolving` until the resolver answers.
    bool open(std::string_view name,
              std::uint16_t    port,
              NameOptions      options = {}) {
        reset();
        lookup_ = dns_.lookup(name, options.wantV6);
        if(!lookup_) {
            // As in TcpClient: no name, or no room for another question right now.
            fail(DnsName::fromText(name) ? Failure::resolverBusy : Failure::notResolved);
            return false;
        }
        port_  = port;
        state_ = State::resolving;
        return true;
    }

    // Tick, not now: see Tick.hpp.
    void service(Tick<Clock> const& tick) {
        (void)tick;
        if(epoch_.changed(eth_) && state_ != State::idle) {
            // The address, the lookup and the socket were all learned or
            // held on a link that is gone.
            drop();
            fail(Failure::linkLost);
            return;
        }
        if(state_ != State::resolving || !lookup_.done()) { return; }
        auto const address = lookup_.address();
        lookup_.reset();
        if(!address) {
            fail(Failure::notResolved);
            return;
        }
        (void)acquire(*address, port_);
    }

    // One datagram to the destination. `not_open` while not ready; otherwise
    // whatever the socket says (no packet, refused by the IP layer) - UDP's
    // contract is that the caller tolerates that, and now can say which.
    SendResult send(std::span<std::byte const> payload) {
        if(state_ != State::ready) { return SendResult::notOpen; }
        return socket_.sendTo(UdpEndpoint{destination_, port_}, payload);
    }

    SendResult send(std::string_view text) { return send(bytesOf(text)); }

    // Back to idle, giving back the lookup slot and the socket.
    void reset() {
        drop();
        state_   = State::idle;
        failure_ = Failure::none;
    }

    [[nodiscard]] State state() const { return state_; }

    [[nodiscard]] Failure failure() const { return failure_; }

    [[nodiscard]] explicit operator bool() const { return state_ == State::ready; }

    // Where the datagrams go, once known.
    [[nodiscard]] IpAddr destination() const { return destination_; }

    [[nodiscard]] std::uint16_t destinationPort() const { return port_; }

    // The ephemeral socket, for whatever answers. Empty outside `ready`.
    [[nodiscard]] Socket& socket() { return socket_; }

    [[nodiscard]] Socket const& socket() const { return socket_; }

private:
    bool acquire(IpAddr        ip,
                 std::uint16_t port) {
        socket_ = openEphemeralUdp(eth_.stack, 0x5543 /* 'UC' */);
        if(!socket_) {
            fail(Failure::noSocket);
            return false;
        }
        destination_ = ip;
        port_        = port;
        state_       = State::ready;
        return true;
    }

    void drop() {
        lookup_.reset();
        socket_ = Socket{};
    }

    void fail(Failure why) {
        state_   = State::failed;
        failure_ = why;
    }

    Eth&           eth_;
    Resolver&      dns_;
    Lookup         lookup_{};
    Socket         socket_{};
    IpAddr         destination_{};
    std::uint16_t  port_{0};
    State          state_{State::idle};
    Failure        failure_{Failure::none};
    LinkEpoch<Eth> epoch_{};
};

}   // namespace Kvasir::Net

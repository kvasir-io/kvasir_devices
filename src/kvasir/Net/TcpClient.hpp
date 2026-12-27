#pragma once
// TcpClient<Eth> - one outbound TCP connection, from a name or an address,
// with every phase named and every failure named.
//
//   TcpClient<Eth> client{eth, node.host().dns()};
//   client.connect("broker.example", 1883);
//   ...
//   client.service(tick);                      // every pass
//   if(client) { client.stream().send("..."); }
//   if(client.state() == TcpClient<Eth>::State::failed) {
//       log(describe(client.failure()), describe(client.reason()));
//   }
//
// What a client has to do on this stack, and what every application used to
// spell out for itself: resolve the name first and hold the lookup slot until
// it answers; start the connect once the address is known, with a timeout on
// the handshake; give the pool slot back the moment the connection ends,
// whichever way it ended; finish the close when the peer has finished and
// everything it sent has been read; and notice a link loss in any of those
// phases rather than waiting for a timeout to find out. ControlService did
// all of that in four members and a deadline and still got the CloseWait
// half wrong the first time. A second client would have copied it.
//
// The stream is the application's to read and write; this object only says
// where in its life the connection is. It is a component, not a layer: the
// stack's own connect and the handles it is built from are unchanged.

#include "kvasir/Net/Dns.hpp"
#include "kvasir/Net/Handles.hpp"
#include "kvasir/Net/NetStack.hpp"
#include "kvasir/Net/NetTraits.hpp"
#include "kvasir/Net/TcpConnectionPool.hpp"
#include "kvasir/Net/TcpTypes.hpp"
#include "kvasir/Net/Tick.hpp"

#include <chrono>
#include <cstdint>
#include <string_view>

namespace Kvasir::Net {

template<typename Eth>
class TcpClient {
public:
    using Clock      = typename Eth::Clock;
    using Stack      = typename Eth::Stack;
    using Traits     = typename Eth::Traits;
    using Stream     = typename Eth::TcpStream;
    using time_point = typename Clock::time_point;
    using Resolver   = DnsClient<Stack, Clock, Traits>;
    using Lookup     = DnsLookup<Resolver>;

    enum class State : std::uint8_t {
        idle,          // nothing asked for, or reset()
        resolving,     // connect(name): waiting for the resolver
        connecting,    // SYN sent, waiting for the handshake
        established,   // stream() is usable
        closing,       // our FIN is out (close(), or the peer finished first);
                       // waiting for the stack to complete the close
        closed,        // ended in order; reason() says how
        failed,        // did not get there; failure() says why
    };

    // Two questions, two enums (NetTraits.hpp, ClientFailure): failure()
    // answers whether the stack ever held a connection for us - it did not
    // (`not_resolved`, `no_slot`, `no_address`, `link_lost` while resolving) or it did and
    // the connection ended abnormally (`connection`) - and reason() says how
    // that connection ended: refused, connect_timeout, link_lost, peer_rst...
    // The two enums used to share three values, and a caller had to know
    // which one to ask.
    using Failure = ClientFailure;

    struct Config {
        // Bounds the handshake; zero leaves it to the retransmission budget
        // (243 s with the default traits), which is too long for anything a user is waiting on.
        std::chrono::milliseconds connectTimeout{std::chrono::seconds{10}};
        PortClass                 which{PortClass::bulk};
        // What happens when the peer sends its FIN: see TcpConnectionPool.
        PeerClose peerClose{PeerClose::finishWhenDrained};
    };

    TcpClient(Eth&      eth,
              Resolver& dns,
              Config    config = {})
      : eth_{eth}
      , dns_{dns}
      , config_{config} {}

    TcpClient(TcpClient const&)            = delete;
    TcpClient& operator=(TcpClient const&) = delete;
    // Movable so a factory (Node::tcpClient) can hand one out and a service
    // can keep it as a member; the references it holds move with it.
    TcpClient(TcpClient&&) noexcept            = default;
    TcpClient& operator=(TcpClient&&) noexcept = delete;

    // Start a connection to `ip:port`. Returns whether the attempt could be
    // started - false means failure() already says why. Any connection in
    // progress is dropped first.
    bool connect(IpAddr        ip,
                 std::uint16_t port) {
        reset();
        return open(ip, port);
    }

    // The same, by name. `resolving` until the resolver answers.
    // `{.want_v6 = true}` asks for an AAAA record instead of an A.
    bool connect(std::string_view name,
                 std::uint16_t    port,
                 NameOptions      options = {}) {
        reset();
        lookup_ = dns_.lookup(name, options.wantV6);
        if(!lookup_) {
            // A lookup that could not start: the name is no name (an answer), or the resolver has no room for
            // another question right now (not one).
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
            // Whatever was learned or held was on a link that is gone. With
            // a connection in hand this is a connection failure whose reason
            // is the link; before one exists it is the client's own failure.
            bool const hadConnection = static_cast<bool>(stream_);
            drop();
            reason_ = TcpCloseReason::linkLost;
            fail(hadConnection ? Failure::connection : Failure::linkLost);
            return;
        }

        switch(state_) {
        case State::resolving:   serviceResolving(); break;
        case State::connecting:
        case State::established:
        case State::closing:     serviceConnection(); break;
        case State::idle:
        case State::closed:
        case State::failed:      break;
        }
    }

    // Back to idle, giving back whatever is held.
    void reset() {
        drop();
        state_   = State::idle;
        failure_ = Failure::none;
        reason_  = TcpCloseReason::none;
    }

    // Close our side. The client goes to `closed` once the stack has finished.
    void close() {
        if(stream_) { stream_.close(); }
        if(state_ == State::established) { state_ = State::closing; }
    }

    [[nodiscard]] State state() const { return state_; }

    [[nodiscard]] Failure failure() const { return failure_; }

    // How the connection ended (`failed` and `closed` both set it).
    [[nodiscard]] TcpCloseReason reason() const { return reason_; }

    [[nodiscard]] explicit operator bool() const { return state_ == State::established; }

    // The connection, for reading and writing. Empty outside connecting /
    // established, and every operation on an empty stream is a no-op.
    [[nodiscard]] Stream& stream() { return stream_; }

    [[nodiscard]] Stream const& stream() const { return stream_; }

private:
    bool open(IpAddr        ip,
              std::uint16_t port) {
        stream_ = eth_.connectTcp(ip, port, config_.which, config_.connectTimeout);
        if(!stream_) {
            // Refused before it cost a connection: no address of ours to open from (Tcp::connect asks the same),
            // else no connection free.
            fail(eth_.stack.host.hasSourceFor(ip) ? Failure::noSlot : Failure::noAddress);
            return false;
        }
        state_ = State::connecting;
        return true;
    }

    void serviceResolving() {
        if(!lookup_.done()) { return; }
        auto const address = lookup_.address();
        lookup_.reset();
        if(!address) {
            fail(Failure::notResolved);
            return;
        }
        (void)open(*address, port_);
    }

    void serviceConnection() {
        if(stream_.established() && state_ == State::connecting) { state_ = State::established; }

        if(config_.peerClose == PeerClose::finishWhenDrained && stream_.peerClosed()
           && stream_.available() == 0 && !stream_.closed())
        {
            stream_.close();
        }
        // Our FIN is out, whoever asked for it: the stream is not writable
        // any more and the client must not say it is.
        if(state_ == State::established && !stream_.established() && !stream_.closed()) {
            state_ = State::closing;
        }

        if(!stream_.closed()) { return; }

        // Over, one way or the other. The reason comes from the stream before
        // the slot goes back; the slot goes back NOW, not when the
        // application next looks - a finished connection holding a pool slot
        // and its arena blocks is the failure the pool's own service() pass
        // exists to prevent.
        reason_            = stream_.reason();
        auto const aborted = stream_.aborted();
        stream_.reset();
        if(!aborted) {
            state_ = State::closed;
            return;
        }
        // Whatever ended it - refused, connect_timeout, peer_rst, the link -
        // the stack held a connection, so it is `connection`; reason_ says how.
        fail(Failure::connection);
    }

    void fail(Failure why) {
        state_   = State::failed;
        failure_ = why;
    }

    void drop() {
        lookup_.reset();
        stream_.reset();
    }

    Eth&           eth_;
    Resolver&      dns_;
    Config         config_;
    LinkEpoch<Eth> epoch_{};
    Lookup         lookup_{};
    Stream         stream_{};
    std::uint16_t  port_{0};
    State          state_{State::idle};
    Failure        failure_{Failure::none};
    TcpCloseReason reason_{TcpCloseReason::none};
};

}   // namespace Kvasir::Net

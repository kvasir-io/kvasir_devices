#pragma once
// Move-only RAII handles over the stack's socket and connection pools -
// object interfaces instead of raw pointers and manual release calls.
//
// A handle owns its pool slot: destroying (or reset()ing) the handle returns
// the slot to the stack. Releasing an open TCP connection asks the engine to
// close it and lets it drain; to observe the shutdown completing, call
// close() and keep the handle alive until closed() reports true (that is what
// TcpConnectionPool does).
//
// The empty state is a first-class value: a default-constructed handle is
// falsy and all operations on it are harmless no-ops, so "no connection" and
// "pool exhausted" need no separate error channel.

#include "kvasir/Net/Hot.hpp"
#include "kvasir/Net/NetTraits.hpp"
#include "kvasir/Net/Tcp.hpp"
#include "kvasir/Net/Udp.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string_view>
#include <utility>

namespace Kvasir::Net {

// Text on the wire. A line-oriented service spends its life turning
// string_views into byte spans and back, and the two spellings it used for
// that - `std::as_bytes(std::span{text.data(), text.size()})` and a
// `reinterpret_cast<char const*>` on the receive side - are the only
// reinterpret_casts an application on this stack should ever need. These are
// them, once.
[[nodiscard]] inline std::span<std::byte const> bytesOf(std::string_view text) {
    return std::as_bytes(std::span<char const>{text.data(), text.size()});
}

[[nodiscard]] inline std::string_view asText(std::span<std::byte const> bytes) {
    // char may alias anything, so this is the one direction that is defined.
    return {reinterpret_cast<char const*>(bytes.data()), bytes.size()};
}

template<typename Stack>
class [[nodiscard]] UdpSocket {
public:
    using Clock    = typename Stack::Clock;
    using Traits   = typename Stack::Traits;
    using Socket   = typename Stack::UdpSocketRef;
    using Datagram = typename Socket::Datagram;

    UdpSocket() = default;

    UdpSocket(Stack&  stack,
              Socket* socket)
      : stack_{&stack}
      , socket_{socket} {}

    // An empty handle that knows why it is empty.
    explicit UdpSocket(BindFailure failure) : failure_{failure} {}

    UdpSocket(UdpSocket&& other) noexcept
      : stack_{std::exchange(other.stack_,
                             nullptr)}
      , socket_{std::exchange(other.socket_,
                              nullptr)}
      , failure_{std::exchange(other.failure_,
                               BindFailure::none)} {}

    UdpSocket& operator=(UdpSocket&& other) noexcept {
        if(this != &other) {
            reset();
            stack_   = std::exchange(other.stack_, nullptr);
            socket_  = std::exchange(other.socket_, nullptr);
            failure_ = std::exchange(other.failure_, BindFailure::none);
        }
        return *this;
    }

    UdpSocket(UdpSocket const&)            = delete;
    UdpSocket& operator=(UdpSocket const&) = delete;

    ~UdpSocket() { reset(); }

    void reset() {
        if(socket_ != nullptr) {
            stack_->udpRelease(socket_);
            socket_ = nullptr;
        }
        stack_   = nullptr;
        failure_ = BindFailure::none;
    }

    [[nodiscard]] explicit operator bool() const { return socket_ != nullptr; }

    // Why openUdp() handed out an empty handle; `none` on a bound one and on
    // a default-constructed one (which never tried).
    [[nodiscard]] BindFailure failure() const { return failure_; }

    // Which port this actually bound. `TcpStream` has always had the same
    // accessor; this one was missing, and it matters most for a socket opened
    // with `openEphemeralUdp`, where the whole point is that the caller does
    // NOT choose the port and so has no other way to learn what it got. Zero
    // on an empty handle, like every other observer here.
    [[nodiscard]] std::uint16_t localPort() const {
        return socket_ != nullptr ? socket_->localPort : 0;
    }

    [[nodiscard]] [[NET_HOT]] std::optional<Datagram> receive() {
        return socket_ != nullptr ? socket_->receive() : std::nullopt;
    }

    // A datagram is waiting (false on an empty handle).
    [[nodiscard]] bool pending() const { return socket_ != nullptr && socket_->pending(); }

    // Copying variant: pop the oldest datagram into `buffer`; the returned
    // result's span aliases buffer. Same verb as the owning form above - it
    // was `receive_into` over `recv_from`, two names for one act across two
    // layers.
    [[nodiscard]] std::optional<Datagram> receive(std::span<std::byte> buffer) {
        return socket_ != nullptr ? socket_->receive(buffer) : std::nullopt;
    }

    // Hand every waiting datagram to `handle(Datagram&)`, then return. The
    // owning form hands out the pool packet; the copying form (`drain<N>`)
    // copies into a stack buffer of N bytes - anything larger than the
    // protocol's longest message is headroom for oversized junk, which is
    // truncated (Datagram::truncated) and which the handler then rejects. One
    // Datagram type for both, so a handler serves either. Members rather than
    // the free `drain_udp` they replace, so the socket and the port spell the
    // loop the same way.
    template<typename Handler>
    void drain(Handler&& handle) {
        while(auto received = receive()) { handle(*received); }
    }

    template<std::size_t BufferBytes,
             typename Handler>
    void drain(Handler&& handle) {
        // Asked first: zeroing the buffer is the costly part of a pass with
        // nothing to read (idle profile).
        if(!pending()) { return; }
        std::array<std::byte, BufferBytes> buffer{};
        // Mutable, like the owning drain: one handler serves both paths, and
        // `std::move(d.pkt)` must compile on the copying one too (where it
        // moves an empty packet and the handler falls back to the span).
        while(auto received = receive(std::span<std::byte>{buffer})) { handle(*received); }
    }

    // The driver's staging ring takes a datagram from this port now (false on an empty handle).
    [[nodiscard]] bool roomToSend() const { return socket_ != nullptr && socket_->roomToSend(); }

    // There is no room, and a datagram waits for its answer: given up after `limit` (UdpPort::answer).
    void waitForRoom(typename Clock::time_point now,
                     typename Clock::duration   limit) {
        if(socket_ != nullptr) { socket_->waitForRoom(now, limit); }
    }

    // A pool packet with UDP/IP/Ethernet headroom, ready to be filled and
    // handed to sendTo - the zero-copy transmit path.
    [[nodiscard]] Packet<Traits> allocate(std::size_t size) {
        return socket_ != nullptr ? socket_->allocate(size) : Packet<Traits>{};
    }

    // Zeroed payload; see UdpSocketBase::allocate for why it exists.
    [[nodiscard]] Packet<Traits> allocateZeroed(std::size_t size) {
        return socket_ != nullptr ? socket_->allocateZeroed(size) : Packet<Traits>{};
    }

    // No `now` parameter: the handle reads the clock itself. Every caller
    // used to thread a time_point through for this alone - one of them cached
    // it in a member between service() and the send - and the stack's own
    // clock is the right one regardless.
    // Returns SendResult (Udp.hpp) rather than bool: `ok(r)` for the yes/no,
    // `describe(r)` for the log line that says why not.
    SendResult sendTo(UdpEndpoint      to,
                      Packet<Traits>&& payload) {
        return socket_ != nullptr ? socket_->sendTo(to, std::move(payload), Clock::now())
                                  : SendResult::notOpen;
    }

    SendResult sendTo(UdpEndpoint                to,
                      std::span<std::byte const> payload) {
        return socket_ != nullptr ? socket_->sendTo(to, payload, Clock::now())
                                  : SendResult::notOpen;
    }

    SendResult sendTo(UdpEndpoint      to,
                      std::string_view text) {
        return sendTo(to, bytesOf(text));
    }

    // An answer to a datagram received: to its sender, from the address it was sent to (UdpSocketBase::reply).
    // What a service that answers calls - sendTo(request.from, ...) lets source selection choose, and that is
    // another address whenever the peer reached us at one selection would not pick for it.
    SendResult reply(Datagram const&  request,
                     Packet<Traits>&& payload) {
        return socket_ != nullptr ? socket_->reply(request, std::move(payload), Clock::now())
                                  : SendResult::notOpen;
    }

    SendResult reply(Datagram const&            request,
                     std::span<std::byte const> payload) {
        return socket_ != nullptr ? socket_->reply(request, payload, Clock::now())
                                  : SendResult::notOpen;
    }

    SendResult reply(Datagram const&  request,
                     std::string_view text) {
        return reply(request, bytesOf(text));
    }

private:
    Stack*      stack_{};
    Socket*     socket_{};
    BindFailure failure_{BindFailure::none};
};

template<typename Stack>
class [[nodiscard]] TcpStream {
public:
    using Clock      = typename Stack::Clock;
    using Traits     = typename Stack::Traits;
    using Connection = typename Stack::TcpConn;

    TcpStream() = default;

    TcpStream(Stack&      stack,
              Connection* connection)
      : stack_{&stack}
      , connection_{connection} {}

    TcpStream(TcpStream&& other) noexcept
      : stack_{std::exchange(other.stack_,
                             nullptr)}
      , connection_{std::exchange(other.connection_,
                                  nullptr)} {}

    [[NET_WARM]]
    TcpStream& operator=(TcpStream&& other) noexcept {
        if(this != &other) {
            reset();
            stack_      = std::exchange(other.stack_, nullptr);
            connection_ = std::exchange(other.connection_, nullptr);
        }
        return *this;
    }

    TcpStream(TcpStream const&)            = delete;
    TcpStream& operator=(TcpStream const&) = delete;

    ~TcpStream() { reset(); }

    void reset() {
        if(connection_ != nullptr) { stack_->tcpRelease(connection_); }
        connection_ = nullptr;
        stack_      = nullptr;
    }

    [[nodiscard]] explicit operator bool() const { return connection_ != nullptr; }

    // In-order received bytes are copied into `into`; the returned span views
    // the filled prefix.
    [[nodiscard]] std::span<std::byte> receive(std::span<std::byte> into) {
        return connection_ != nullptr ? connection_->receive(into) : std::span<std::byte>{};
    }

    // Bytes accepted into the transmit ring (may be short when it is full).
    // Borrow the received bytes where they already are, instead of copying
    // them into a buffer of your own. The view consumes what you commit when
    // it goes out of scope; see TcpConnection for the lifetime rules.
    //
    //   while(auto received = conn.receiveView()) {
    //       process(received.bytes());
    //       received.commit();
    //   }
    [[NET_WARM]] [[nodiscard]] auto receiveView() {
        using View = typename Connection::ReadView;
        return connection_ != nullptr ? connection_->receiveView() : View{};
    }

    // Assemble your data directly in the send queue rather than building it
    // elsewhere and handing it over to be copied.
    //
    //   if(auto out = conn.sendView()) {
    //       auto const n = format_into(out.bytes());
    //       out.commit(n);
    //   }
    [[NET_WARM]] [[nodiscard]] auto sendView() {
        using View = typename Connection::WriteView;
        return connection_ != nullptr ? connection_->sendView() : View{};
    }

    std::size_t send(std::span<std::byte const> data) {
        return connection_ != nullptr ? connection_->send(data) : 0;
    }

    // Same contract, for text: the count is bytes accepted, which may be
    // short - send the rest on a later pass.
    std::size_t send(std::string_view text) { return send(bytesOf(text)); }

    void close() {
        if(connection_ != nullptr) { connection_->close(); }
    }

    [[nodiscard]] bool established() const {
        return connection_ != nullptr && connection_->established();
    }

    // The server-loop predicate: our side can still send. True in Established
    // AND in CloseWait, which `established()` is not - and Port::take() hands
    // out CloseWait connections, because `echo cmd | nc host port` shuts its
    // send side before the command has even been read. Three services each
    // carried a paragraph explaining why they must not test `established()`
    // here; this is that paragraph, once.
    [[NET_WARM]] [[nodiscard]] bool open() const {
        return connection_ != nullptr && connection_->open();
    }

    [[nodiscard]] bool closed() const { return connection_ == nullptr || connection_->closed(); }

    // Ended abnormally - by a RST, a timeout, a give-up, the link, or
    // abort(). closed() alone cannot distinguish any of them from an
    // orderly close; reason() says which.
    [[nodiscard]] bool aborted() const { return connection_ != nullptr && connection_->aborted(); }

    [[nodiscard]] TcpCloseReason reason() const {
        return connection_ != nullptr ? connection_->reason() : TcpCloseReason::none;
    }

    // The peer has finished sending: read what is queued, then close().
    [[nodiscard]] bool peerClosed() const {
        return connection_ != nullptr && connection_->peerHasClosed();
    }

    // Tear down now with a RST, no FIN handshake.
    void abort() {
        if(connection_ != nullptr) { connection_->abort(); }
    }

    // Nagle off for a request/response service (TCP_NODELAY).
    void setNodelay(bool on) {
        if(connection_ != nullptr) { connection_->setNodelay(on); }
    }

    [[nodiscard]] std::size_t available() const {
        return connection_ != nullptr ? connection_->available() : 0;
    }

    // Room left in the transmit ring - how many bytes send() would accept.
    [[nodiscard]] std::size_t sendSpace() const {
        return connection_ != nullptr ? connection_->sendSpace() : 0;
    }

    // Room left in the receive queue - the window this connection advertises.
    [[nodiscard]] std::size_t receiveSpace() const {
        return connection_ != nullptr ? connection_->receiveSpace() : 0;
    }

    using SendDebug = typename Connection::SendDebug;

    [[nodiscard]] SendDebug sendDebug() const {
        return connection_ != nullptr ? connection_->sendDebug() : SendDebug{};
    }

    [[nodiscard]] IpAddr remoteIp() const {
        return connection_ != nullptr ? connection_->remoteIp : IpAddr{};
    }

    [[nodiscard]] std::uint16_t remotePort() const {
        return connection_ != nullptr ? connection_->remotePort : 0;
    }

    [[nodiscard]] std::uint16_t localPort() const {
        return connection_ != nullptr ? connection_->localPort : 0;
    }

    // The stack's counters, for a service that refuses a connection for a reason of its own (LineCommandServer.hpp):
    // the refusal is then in the same metrics dump as the stack's. Only on a stream that holds a connection.
    [[nodiscard]] auto& counters() const { return stack_->host.stats; }

private:
    Stack*      stack_{};
    Connection* connection_{};
};

// Move bytes from `in`'s receive queue into `out`'s send queue where they
// already sit - the zero-copy echo/proxy loop, packaged. `pipe(conn, conn)`
// is an echo; two different connections are a relay. Returns bytes moved;
// call again next pass for whatever the send window refused.
//
// The acquisition ORDER inside is the entire reason this exists as a
// function. A ReadView consumes what it offered when it dies, so bailing out
// of a hand-written loop with one alive throws those bytes away - received,
// acknowledged to the peer, and never forwarded, which no retransmission
// will ever heal. A WriteView queues nothing unless committed, so bailing
// out with one alive is free. Taking the WRITE view first therefore makes
// every exit safe without a single keep() - and every service that wrote
// this loop for itself had to rediscover that (TcpEchoService's comment was
// where the rule lived until it moved here).
template<typename In,
         typename Out>
std::size_t pipe(In&  in,
                 Out& out) {
    std::size_t moved = 0;
    while(true) {
        auto outgoing = out.sendView();
        if(!outgoing) { break; }   // send queue full: leave the rest queued
        auto incoming = in.receiveView();
        if(!incoming) { break; }
        std::size_t const n = std::min(incoming.bytes().size(), outgoing.bytes().size());
        std::copy_n(incoming.bytes().begin(), n, outgoing.bytes().begin());
        // `n` may be less than the read view offered, when the send window
        // was the smaller of the two - say so, or the remainder would be
        // consumed unsent.
        incoming.commit(n);
        outgoing.commit(n);
        moved += n;
    }
    return moved;
}

}   // namespace Kvasir::Net

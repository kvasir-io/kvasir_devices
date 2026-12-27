#pragma once
// SocksFront: the programs of this machine use the stack's TCP.
//
// A SOCKS5 server (RFC 1928: CONNECT, no authentication) on a kernel socket bound to the loopback address. Each
// session it accepts becomes one connection the STACK opens - by address, or by a name the stack's own resolver
// looks up - and the bytes are carried across in both directions. So `curl --socks5-hostname 127.0.0.1:1080 ...`,
// a browser or a package manager fetch through this stack's TCP and DNS from whatever real servers they name, with
// real round-trip times, real loss and real foreign TCP implementations at the other end.
//
// What goes through is not looked at. TLS passes as payload, which makes it an oracle for nothing extra: one byte
// wrong, lost, doubled or out of order and the page's TLS check fails at the program that asked.
//
// One service like any other: it owns its sockets, service(tick) is its whole pass, and nothing in it blocks. A
// session takes one of the stack's connections; when all `Sessions` are busy, further ones wait in the kernel's
// accept queue.

#include "kvasir/Net/LineCommandServer.hpp"
#include "kvasir/Net/TcpClient.hpp"

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <optional>
#include <span>
#include <string_view>
#include <sys/socket.h>
#include <type_traits>
#include <unistd.h>
#include <utility>

template<typename NodeT, std::size_t Sessions = 8>
class SocksFront {
public:
    using Eth        = std::remove_cvref_t<decltype(std::declval<NodeT&>().eth())>;
    using Client     = Kvasir::Net::TcpClient<Eth>;
    using Clock      = typename Eth::Clock;
    using time_point = typename Clock::time_point;

    struct Totals {
        std::uint32_t accepted{};    // sessions taken from the kernel
        std::uint32_t connected{};   // of them, the stack's connection came up
        std::uint32_t
          refused{};   // answered with a failure: bad request, no address, no connection
        std::uint32_t finished{};    // ended in order, both directions closed
        std::uint32_t broken{};      // ended otherwise: a reset on either side, a socket error
        std::uint64_t bytesUp{};     // from the program into the stack
        std::uint64_t bytesDown{};   // from the stack to the program
    };

    // `port` 0: no front; the service is there and does nothing.
    SocksFront(NodeT&        node,
               std::uint16_t port)
      : node_{node} {
        if(port == 0) { return; }
        listener_ = ::socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        if(listener_ < 0) { return; }
        int const yes = 1;
        (void)::setsockopt(listener_, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
        sockaddr_in address{};
        address.sin_family      = AF_INET;
        address.sin_port        = htons(port);
        address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);   // this machine only
        // sockaddr_in is what bind() takes for an IPv4 socket; the cast is the socket API's.
        if(::bind(listener_, reinterpret_cast<sockaddr const*>(&address), sizeof(address)) != 0
           || ::listen(listener_, 64) != 0)
        {
            (void)::close(listener_);
            listener_ = -1;
        }
    }

    SocksFront(SocksFront const&)            = delete;
    SocksFront& operator=(SocksFront const&) = delete;

    ~SocksFront() {
        for(auto& session : sessions_) {
            if(session.socket >= 0) { (void)::close(session.socket); }
        }
        if(listener_ >= 0) { (void)::close(listener_); }
    }

    [[nodiscard]] bool listening() const { return listener_ >= 0; }

    [[nodiscard]] Totals const& totals() const { return totals_; }

    template<typename Tick>
    void service(Tick const& tick) {
        if(listener_ < 0) { return; }
        for(auto& session : sessions_) {
            if(session.phase == Phase::free) {
                take(session, tick.now);
            } else {
                serve(session, tick);
            }
        }
    }

    // `socks`: what went through, on the admin port.
    template<typename Writer>
    bool command(Kvasir::Net::CommandLine const& line,
                 Writer&                         out) {
        if(!line.is("socks")) { return false; }
        out.kv("listening", listening() ? 1U : 0U);
        out.kv("accepted", totals_.accepted);
        out.kv("connected", totals_.connected);
        out.kv("refused", totals_.refused);
        out.kv("finished", totals_.finished);
        out.kv("broken", totals_.broken);
        // The low 32 bits, as the admin port's numbers are; megabytes say enough beside them.
        out.kv("megabytes_up", static_cast<std::uint32_t>(totals_.bytesUp >> 20));
        out.kv("megabytes_down", static_cast<std::uint32_t>(totals_.bytesDown >> 20));
        return true;
    }

    static constexpr std::string_view usage() { return "socks"; }

private:
    enum class Phase : std::uint8_t { free, greeting, request, connecting, relaying };

    // RFC 1928 section 6, the reply field.
    enum class Reply : std::uint8_t {
        succeeded           = 0,
        generalFailure      = 1,
        hostUnreachable     = 4,
        connectionRefused   = 5,
        commandNotSupported = 7,
        addressNotSupported = 8,
    };

    struct Session {
        int                   socket{-1};
        Phase                 phase{Phase::free};
        time_point            deadline{};
        std::optional<Client> client{};
        // The handshake's bytes as they arrive, and the name of a request by name (the resolver keeps a view).
        std::array<std::byte, 300> head{};
        std::size_t                headBytes{0};
        std::array<char, 256>      name{};
        // Bytes from the stack the program's socket did not take yet.
        std::array<std::byte, 16384> down{};
        std::size_t                  downBytes{0};
        std::size_t                  downSent{0};
        bool upClosed{false};     // the program closed its sending side: our FIN is out, or will be
        bool downClosed{false};   // the far end finished and everything from it is delivered

        // Free again. Member by member: a client is not assignable (it holds references).
        void clear() {
            client.reset();
            socket     = -1;
            phase      = Phase::free;
            headBytes  = 0;
            downBytes  = 0;
            downSent   = 0;
            upClosed   = false;
            downClosed = false;
        }
    };

    static constexpr std::chrono::seconds handshakePatience{10};

    void take(Session&   session,
              time_point now) {
        int const socket = ::accept4(listener_, nullptr, nullptr, SOCK_NONBLOCK | SOCK_CLOEXEC);
        if(socket < 0) { return; }
        // No Nagle on the program's side: what the stack received is written here in the pieces it came in, and a
        // small piece behind an unacknowledged one would wait for the program's kernel to acknowledge - which that
        // delays by 40 ms when the program has nothing to say yet. Seen as two such stalls in one TLS handshake.
        int const yes = 1;
        (void)::setsockopt(socket, IPPROTO_TCP, TCP_NODELAY, &yes, sizeof(yes));
        session.clear();
        session.socket   = socket;
        session.phase    = Phase::greeting;
        session.deadline = now + handshakePatience;
        ++totals_.accepted;
    }

    void release(Session& session,
                 bool     inOrder) {
        if(session.client) { session.client->reset(); }
        if(session.socket >= 0) { (void)::close(session.socket); }
        if(session.phase == Phase::relaying) { ++(inOrder ? totals_.finished : totals_.broken); }
        session.clear();
    }

    // The ten bytes of a reply: version, reply, reserved, address type IPv4, 0.0.0.0, port 0.
    void answer(Session& session,
                Reply    reply) {
        std::array<std::byte, 10> const message{std::byte{5},
                                                static_cast<std::byte>(reply),
                                                std::byte{0},
                                                std::byte{1}};
        (void)::send(session.socket, message.data(), message.size(), MSG_NOSIGNAL);
    }

    void refuse(Session& session,
                Reply    reply) {
        answer(session, reply);
        ++totals_.refused;
        release(session, false);
    }

    // More of the handshake, if the program has sent more. False: the socket is gone.
    [[nodiscard]] bool readHead(Session& session) {
        auto const room  = std::span{session.head}.subspan(session.headBytes);
        auto const count = ::recv(session.socket, room.data(), room.size(), 0);
        if(count > 0) { session.headBytes += static_cast<std::size_t>(count); }
        return count > 0 || (count < 0 && (errno == EAGAIN || errno == EINTR));
    }

    [[nodiscard]] static std::uint8_t at(Session const& session,
                                         std::size_t    index) {
        return std::to_integer<std::uint8_t>(session.head[index]);
    }

    template<typename Tick>
    void serve(Session&    session,
               Tick const& tick) {
        switch(session.phase) {
        case Phase::free:     break;
        case Phase::greeting:
        case Phase::request:
            if(tick.now >= session.deadline) {
                // A request that waited for room and got none: say so. A handshake that never came: just go.
                if(session.phase == Phase::request && session.headBytes >= 5) {
                    refuse(session, Reply::generalFailure);
                } else {
                    release(session, false);
                }
                return;
            }
            // More of the handshake if there is more; a program that has gone while its request waited for room
            // in the stack is gone (the head never fills: the longest request is 262 bytes of its 300).
            if(!readHead(session)) {
                release(session, false);
                return;
            }
            if(session.phase == Phase::greeting) {
                greeting(session);
            } else {
                request(session);
            }
            break;
        case Phase::connecting: connecting(session, tick); break;
        case Phase::relaying:   relaying(session, tick); break;
        }
    }

    // RFC 1928 section 3: version 5, a count of methods, the methods. "No authentication" (0) is the one taken.
    void greeting(Session& session) {
        if(session.headBytes < 2) { return; }
        std::size_t const methods = at(session, 1);
        if(session.headBytes < 2 + methods) { return; }
        bool noAuthentication = false;
        for(std::size_t i = 0; i < methods; ++i) {
            noAuthentication = noAuthentication || at(session, 2 + i) == 0;
        }
        if(at(session, 0) != 5 || !noAuthentication) {
            std::array<std::byte, 2> const none{std::byte{5}, std::byte{0xff}};
            (void)::send(session.socket, none.data(), none.size(), MSG_NOSIGNAL);
            ++totals_.refused;
            release(session, false);
            return;
        }
        std::array<std::byte, 2> const chosen{std::byte{5}, std::byte{0}};
        (void)::send(session.socket, chosen.data(), chosen.size(), MSG_NOSIGNAL);
        // What came behind the greeting already belongs to the request.
        std::size_t const used = 2 + methods;
        std::copy(session.head.begin() + static_cast<std::ptrdiff_t>(used),
                  session.head.begin() + static_cast<std::ptrdiff_t>(session.headBytes),
                  session.head.begin());
        session.headBytes -= used;
        session.phase = Phase::request;
        request(session);
    }

    // RFC 1928 section 4: version, command, reserved, address type, address, port.
    void request(Session& session) {
        if(session.headBytes < 5) { return; }
        std::uint8_t const type         = at(session, 3);
        std::size_t const  addressBytes = type == 1 ? 4U
                                        : type == 4 ? 16U
                                        : type == 3 ? 1U + at(session, 4)
                                                    : 0U;
        if(at(session, 0) != 5 || addressBytes == 0) {
            refuse(session, Reply::addressNotSupported);
            return;
        }
        if(session.headBytes < 4 + addressBytes + 2) { return; }
        if(at(session, 1) != 1) {
            refuse(session, Reply::commandNotSupported);   // BIND and UDP ASSOCIATE are not offered
            return;
        }
        auto const address = std::span<std::byte const>{session.head}.subspan(4, addressBytes);
        std::uint16_t const port = static_cast<std::uint16_t>((at(session, 4 + addressBytes) << 8)
                                                              | at(session, 5 + addressBytes));

        // The far end closing first must not close the program's sending side for it: it says so itself.
        session.client.emplace(
          node_.tcpClient({.connectTimeout = std::chrono::seconds{10},
                           .which          = Kvasir::Net::PortClass::bulk,
                           .peerClose      = Kvasir::Net::PeerClose::leaveToService}));
        bool started = false;
        if(type == 1) {
            Kvasir::Net::Ipv4Address ip{};
            std::ranges::copy(address, ip.octets.begin());
            started = session.client->connect(Kvasir::Net::IpAddr{ip}, port);
        } else if(type == 4) {
            Kvasir::Net::Ipv6Address ip{};
            std::ranges::copy(address, ip.bytes.begin());
            started = session.client->connect(Kvasir::Net::IpAddr{ip}, port);
        } else {
            auto const text = address.subspan(1);
            std::ranges::transform(text, session.name.begin(), [](std::byte octet) {
                return static_cast<char>(octet);
            });
            started
              = session.client->connect(std::string_view{session.name.data(), text.size()}, port);
        }
        if(!started) {
            // No room right now - every lookup the resolver runs at once is running, or every connection the
            // stack has is in use - or no address yet: the request stays as it is and is tried again on the next
            // pass, until the handshake's patience runs out. Anything else is an answer.
            auto const why = session.client->failure();
            if(why == Kvasir::Net::ClientFailure::resolverBusy
               || why == Kvasir::Net::ClientFailure::noSlot
               || why == Kvasir::Net::ClientFailure::noAddress)
            {
                session.client.reset();
                return;
            }
            refuse(session, Reply::hostUnreachable);
            return;
        }
        // The request's bytes stay where they are: if the stack turns out to have no connection free once the
        // name is known, the request is made again (connecting()).
        session.phase = Phase::connecting;
    }

    template<typename Tick>
    void connecting(Session&    session,
                    Tick const& tick) {
        // A session in this phase has its connection (request() made it): one without is over.
        if(!session.client) {
            release(session, false);
            return;
        }
        auto& client = *session.client;
        client.service(tick);
        using State = typename Client::State;
        if(client.state() == State::established) {
            // The program decides when a small write leaves (it has its own Nagle switch on its own socket, and
            // what it wrote is already a segment's worth of its intent): no second Nagle here, or the second small
            // write of a handshake waits one round trip for the first one's acknowledgement.
            client.stream().setNodelay(true);
            answer(session, Reply::succeeded);
            ++totals_.connected;
            session.phase = Phase::relaying;
            return;
        }
        if(client.state() == State::failed || client.state() == State::closed) {
            // No connection free in the stack (the ones just closed linger in TIME-WAIT), or no address to open
            // from: not an answer about the far end. The request waits and is made again, for as long as the
            // handshake's patience lasts.
            auto const why = client.failure();
            if((why == Kvasir::Net::ClientFailure::noSlot
                || why == Kvasir::Net::ClientFailure::noAddress)
               && tick.now < session.deadline)
            {
                session.client.reset();
                session.phase = Phase::request;
                return;
            }
            bool const refused = client.reason() == Kvasir::Net::TcpCloseReason::refused;
            refuse(session, refused ? Reply::connectionRefused : Reply::hostUnreachable);
        }
    }

    template<typename Tick>
    void relaying(Session&    session,
                  Tick const& tick) {
        // A session in this phase has its connection (request() made it): one without is over.
        if(!session.client) {
            release(session, false);
            return;
        }
        auto& client = *session.client;
        auto& stream = client.stream();
        using State  = typename Client::State;

        // From the program into the stack: never more than the stream takes now, so nothing waits in between.
        if(!session.upClosed && stream) {
            std::array<std::byte, 16384> chunk{};
            std::size_t const            room = std::min(stream.sendSpace(), chunk.size());
            if(room != 0) {
                auto const count = ::recv(session.socket, chunk.data(), room, 0);
                if(count > 0) {
                    totals_.bytesUp += stream.send(
                      std::span<std::byte const>{chunk}.first(static_cast<std::size_t>(count)));
                } else if(count == 0) {
                    session.upClosed
                      = true;   // the program is done sending: so are we, once the queue is out
                    client.close();
                } else if(errno != EAGAIN && errno != EINTR) {
                    stream.abort();
                    release(session, false);
                    return;
                }
            }
        }

        // From the stack to the program: what the socket does not take stays here until it does.
        if(session.downSent == session.downBytes && stream) {
            session.downBytes = stream.receive(std::span<std::byte>{session.down}).size();
            session.downSent  = 0;
        }
        if(session.downSent < session.downBytes) {
            auto const count = ::send(session.socket,
                                      session.down.data() + session.downSent,
                                      session.downBytes - session.downSent,
                                      MSG_NOSIGNAL);
            if(count > 0) {
                session.downSent += static_cast<std::size_t>(count);
                totals_.bytesDown += static_cast<std::uint64_t>(count);
            } else if(errno != EAGAIN && errno != EINTR) {
                if(stream) { stream.abort(); }
                release(session, false);
                return;
            }
        }
        bool const delivered = session.downSent == session.downBytes;

        // The client looks at its connection only when nothing received is left unread: it gives a connection that
        // has ended back to the stack at once, and what was still queued in it would go with it.
        if(delivered && (!stream || stream.available() == 0)) { client.service(tick); }

        // The far end finished and everything it sent is with the program: say so on the socket.
        if(!session.downClosed && delivered
           && (!stream || (stream.peerClosed() && stream.available() == 0)))
        {
            (void)::shutdown(session.socket, SHUT_WR);
            session.downClosed = true;
        }
        // Over, in order: both directions are closed and everything is with the program. The stack finishes the
        // close by itself (the connection is given back with our FIN queued); waiting for that here would hold a
        // session for as long as TIME-WAIT lasts, and count as broken a far end that answers the last FIN with a
        // reset - which servers that have already forgotten the connection do.
        if(session.upClosed && session.downClosed && delivered) {
            release(session, true);
            return;
        }
        // Over, otherwise: a reset or a timeout on the stack's side before both directions were closed.
        if(client.state() == State::closed || client.state() == State::failed) {
            if(!delivered) { return; }   // the last bytes first
            release(session, false);
        }
    }

    NodeT&                        node_;
    int                           listener_{-1};
    std::array<Session, Sessions> sessions_{};
    Totals                        totals_{};
};

template<typename NodeT>
SocksFront(NodeT&,
           std::uint16_t) -> SocksFront<NodeT>;

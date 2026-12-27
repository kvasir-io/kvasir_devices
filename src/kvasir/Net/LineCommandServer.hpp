#pragma once
// LineCommandServer - "ask the device a question over TCP, get a machine
// readable answer".
//
// The only network thing it touches is a TcpConnectionPool::Port; everything
// else here is about commands and text. It started life in the application
// and moved here when it became clear every application on this stack wants
// one - the wiring that makes a device inspectable from a script is not
// something to copy.
//
// One command per connection: accept, read a line (behind the token line, if
// the firmware set a token), reply, close. That keeps the parser trivial (no
// session state beyond "token seen", no framing beyond the newline) and
// it is TCP rather than a UDP command because a reply that matters must be
// known to have arrived.
//
// The commands themselves live nowhere near here. service() takes any number
// of *handlers* and offers the line to each in turn:
//
//   struct SomeService {
//       bool command(CommandLine const&, Writer&);   // true: I answered this
//       static constexpr std::string_view usage();   // optional
//   };
//
//   admin.service(tick, metrics, status, sink, slook);
//
// so a service that wants to be inspectable implements `command` and is added
// to the call - no central switch statement, and nothing here has to know what
// any of them do.
//
// Two things in here look like detail and are not:
//
//   * Replies are assembled in full and then streamed out across service
//     passes. A counter table is a couple of KiB, which is more than a send
//     queue is guaranteed to take in one go, and a short write nobody notices
//     is a truncated table that looks like a parse error at the far end.
//
//   * Input is accumulated until a newline (LineReader). TCP is a byte
//     stream: "met" and "rics\n" in two segments is entirely legal, and
//     parsing the first fragment on its own answers "usage" and closes.
//
// Who may ask. The port answers whoever reaches it, and some handlers SET
// things (a role, a DHCP server, a fault), so it is off unless the firmware's
// traits switch it on (`Traits::adminServer`: without it this does not
// compile), and three checks stand in front of the handlers:
//
//   * the source: link-local (fe80::/10, 169.254/16 - never forwarded by a
//     router, so the peer is on this link) or inside a prefix the firmware
//     configured (LineCommandConfig::allowed). Anything else is reset unread
//     (`admin_sessions_refused`);
//   * a rate: Traits::adminSessionRate sessions a second from admitted
//     sources; one over it is reset unread (`admin_sessions_rate_limited`);
//   * an optional token: the firmware's shared secret, sent as the first line
//     (`printf '%s\nmetrics\n' "$token" | nc host 8083`), compared in
//     constant time. A wrong one resets the session (`admin_token_failures`).
//
// None of it is encryption: the token crosses the link in clear, so anyone
// who can watch the link can replay it. It keeps strangers on other networks
// and passers-by on this one out; TLS is out of scope (Security.md).

#include "kvasir/Net/Hot.hpp"
#include "kvasir/Net/IpAddr.hpp"
#include "kvasir/Net/LineReader.hpp"
#include "kvasir/Net/Log.hpp"
#include "kvasir/Net/TcpConnectionPool.hpp"
#include "kvasir/Net/TextWriter.hpp"
#include "kvasir/Net/Tick.hpp"
#include "kvasir/Net/TokenBucket.hpp"

#include <algorithm>
#include <chrono>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string_view>
#include <utility>

namespace Kvasir::Net {

// One received command line, split on spaces on demand.
class CommandLine {
public:
    constexpr explicit CommandLine(std::string_view line) : line_{line} {}

    [[nodiscard]] constexpr std::string_view line() const { return line_; }

    [[nodiscard]] constexpr bool empty() const { return line_.empty(); }

    // Word `n`, counting from zero; empty when there is no such word.
    [[nodiscard]] constexpr std::string_view word(std::size_t n) const {
        std::string_view rest = line_;
        for(std::size_t i = 0; i < n; ++i) {
            auto const space = rest.find(' ');
            if(space == std::string_view::npos) { return {}; }
            rest = rest.substr(space + 1);
        }
        return rest.substr(0, rest.find(' '));
    }

    [[nodiscard]] constexpr std::string_view verb() const { return word(0); }

    [[nodiscard]] constexpr bool is(std::string_view v) const { return verb() == v; }

private:
    std::string_view line_;
};

template<typename H, typename W>
concept CommandHandler = requires(H& h, CommandLine const& c, W& w) {
    { h.command(c, w) } -> std::same_as<bool>;
};

template<typename H>
concept HasUsage = requires {
    { H::usage() } -> std::convertible_to<std::string_view>;
};

// A handler whose reply can get long says how long: `static constexpr std::size_t maxReplyBytes`, the most text
// one command of it writes (its own lines; the `end` line is the server's). The server does not build with less
// room than that (`service`), and `lineReplyBytes` is the size to give it. A table that had outgrown the buffer
// used to arrive cut, marked "truncated" - on the day somebody had added counters to it.
template<typename H>
concept HasReplyBound = requires {
    { H::maxReplyBytes } -> std::convertible_to<std::size_t>;
};

namespace Detail {

    template<typename H>
    inline constexpr std::size_t replyBoundOf = 0;

    template<HasReplyBound H>
    inline constexpr std::size_t replyBoundOf<H> = H::maxReplyBytes;

    // What the server writes itself: "end\n" after a reply, and "truncated\nend\n" in the tail it keeps for that.
    inline constexpr std::size_t lineReplyEndBytes     = 4;
    inline constexpr std::size_t lineReplyTrailerBytes = 14;

}   // namespace Detail

// The reply buffer for a server of these handlers (its OutSize): the longest reply any of them declares, the `end`
// line and the reserved tail - and the default at least.
//
//   LineCommandServer<Port, lineReplyBytes<Metrics>> admin{port, config};
template<typename... Handlers>
inline constexpr std::size_t lineReplyBytes
  = std::max({std::size_t{3072},
              (Detail::replyBoundOf<Handlers>
               + Detail::lineReplyEndBytes + Detail::lineReplyTrailerBytes)...});

// What the admin port lets in. The firmware's own configuration, given at construction - the prefixes and the token
// are its, never the library's.
struct LineCommandConfig {
    // Sources admitted besides the link-local ones (fe80::/10, 169.254/16), which always are: the firmware's LAN, say.
    // A view of the firmware's array, which outlives the server (a static constexpr one). Empty: link-local only.
    std::span<IpPrefix const> allowed{};
    // A shared secret the client sends as its first line, before the command; empty: none is asked for. At most the
    // server's InSize characters - a longer one can never be presented, and no session is admitted (logged at
    // construction).
    std::string_view token{};
    // A client that connects and then says nothing: without it the single slot is held until that client gives up.
    std::chrono::milliseconds idle{std::chrono::seconds{10}};
};

namespace Detail {

    // Whether `presented` equals `expected`, comparing all `Bound` positions whatever the first difference, with a
    // length mismatch one more bit of the result rather than an early return (the shape of BoringSSL's
    // CRYPTO_memcmp). A token check that stopped at the first wrong byte would tell a guesser, by its timing, how
    // much of the token it had right - one byte at a time.
    template<std::size_t Bound>
    [[nodiscard]] constexpr bool equalInConstantTime(std::string_view presented,
                                                     std::string_view expected) {
        unsigned difference
          = (presented.size() != expected.size() || expected.size() > Bound) ? 1U : 0U;
        for(std::size_t i = 0; i < Bound; ++i) {
            unsigned const p = i < presented.size() ? static_cast<unsigned char>(presented[i]) : 0U;
            unsigned const e = i < expected.size() ? static_cast<unsigned char>(expected[i]) : 0U;
            difference |= p ^ e;
        }
        return difference == 0;
    }

}   // namespace Detail

// `Port` is a TcpConnectionPool::Port - the server takes sole ownership of one
// connection at a time from it, and holds no other resource.
template<typename Port, std::size_t OutSize = 3072, std::size_t InSize = 128>
class LineCommandServer {
public:
    using Clock      = typename Port::Clock;
    using Stream     = typename Port::Stream;
    using Traits     = typename Stream::Traits;
    using time_point = typename Clock::time_point;
    // Room for "truncated\nend\n" that the body can never eat into.
    using Writer = TextWriter<OutSize, Detail::lineReplyTrailerBytes>;

    static_assert(Traits::adminServer,
                  "LineCommandServer: the admin port is off (Traits::adminServer is false). A "
                  "firmware that serves one says so in its traits: static constexpr bool "
                  "adminServer = true; (NetTraits.hpp)");

    explicit LineCommandServer(Port              port,
                               LineCommandConfig config = {})
      : port_{port}
      , config_{config} {
        if(config_.token.size() > InSize) {
            NET_LOG_E("admin: the token is longer than the {}-byte line - no session is admitted",
                      InSize);
        }
    }

    template<typename... Handlers>
        requires(CommandHandler<Handlers,
                                Writer>
                 && ...)
    // Tick, not now: see Tick.hpp.
    void service(Tick<Clock> const& tick,
                 Handlers&... handlers) {
        static_assert(
          ((Detail::replyBoundOf<Handlers> + Detail::lineReplyEndBytes <= Writer::capacity) && ...),
          "LineCommandServer: a handler's longest reply (its maxReplyBytes) with the `end` line "
          "does not fit the reply buffer. Size the server for its handlers: "
          "LineCommandServer<Port, lineReplyBytes<Handler...>>");
        auto const now = tick.now;
        if(!conn_) {
            if(auto stream = port_.take()) { admit(std::move(stream), now); }
        }

        if(conn_ && !conn_.closed() && sent_ < out_.size()) {
            drain();
        } else if(conn_.open() && now >= pausedUntil_) {
            // open(), not established(): `echo metrics | nc` arrives in
            // CloseWait - see TcpStream::open().
            auto line = collect();
            if(line && !authenticated_) {
                // The token line; the command may be right behind it in the same segment. No early return: the
                // deadline below must also see a client that sends nothing but empty lines.
                line = authenticate(line->line()) ? collect() : std::optional<CommandLine>{};
            }
            if(line) {
                dispatch(*line, handlers...);
                // Nothing recognised and nothing to say: close now rather than
                // hold the slot until the deadline.
                if(!line->empty() && out_.empty()) { release(); }
            }
        }

        if(conn_ && (conn_.closed() || now >= deadline_)) { release(); }
    }

    // Hold off reading the next command until `until`. For a handler that is
    // about to pull the network out from under this very connection: the reply
    // is already queued, and parsing anything else in the meantime would act on
    // a network that is going away.
    void pauseUntil(time_point until) { pausedUntil_ = until; }

    [[nodiscard]] bool busy() const { return static_cast<bool>(conn_); }

private:
    // Take `stream`, the first pending connection, or reset it and look at the next: every connection from outside
    // the bound or over the rate is reset in this one pass, so a flood from elsewhere cannot hold the accept queue
    // ahead of the operator. Once per session, out of line (Hot.hpp).
    [[NET_COLD]] void admit(Stream     stream,
                            time_point now) {
        for(; stream; stream = port_.take()) {
            auto& counters = stream.counters();
            if(!admitted(stream.remoteIp())) {
                ++counters.adminSessionsRefused;
                stream.abort();
                continue;
            }
            // After the source check: a refused source draws nothing from the budget, so it cannot spend the
            // operator's.
            if(!sessions_.allow(now)) {
                ++counters.adminSessionsRateLimited;
                stream.abort();
                continue;
            }
            conn_          = std::move(stream);
            deadline_      = now + config_.idle;
            authenticated_ = config_.token.empty();
            out_.clear();
            sent_ = 0;
            in_.clear();
            return;
        }
    }

    [[nodiscard]] bool admitted(IpAddr const& from) const {
        return from.isLinkLocal()
            || std::ranges::any_of(config_.allowed,
                                   [&](IpPrefix const& prefix) { return prefix.contains(from); });
    }

    // True once the token is right; false for an empty line (still waiting) and for a wrong token, which resets the
    // session.
    [[NET_COLD]] bool authenticate(std::string_view line) {
        if(line.empty()) { return false; }
        if(Detail::equalInConstantTime<InSize>(line, config_.token)) {
            authenticated_ = true;
            return true;
        }
        ++conn_.counters().adminTokenFailures;
        conn_.abort();
        release();
        return false;
    }

    void drain() {
        auto const remaining = out_.view().substr(sent_);
        sent_ += conn_.send(remaining);
        // The connection is closed only once every byte has been handed to the
        // send queue.
        if(sent_ >= out_.size()) { release(); }
    }

    std::optional<CommandLine> collect() {
        if(auto const line = in_.readLine(conn_)) { return CommandLine{*line}; }
        return std::nullopt;
    }

    // Once per command line, and it inlines every handler's command(): out of line and cold, so it stays out of a
    // NET_HOT service loop that calls service() each pass (Hot.hpp).
    template<typename... Handlers>
    [[NET_COLD]] void dispatch(CommandLine const& cmd,
                               Handlers&... handlers) {
        out_.clear();
        sent_ = 0;

        bool const handled = (handlers.command(cmd, out_) || ...);
        if(!handled && !cmd.empty()) {
            // The usage line is assembled from the handlers themselves, so a
            // command that is added or removed cannot leave a stale usage
            // string behind - which is what a hand-written one always does.
            out_.put("usage:");
            bool       first = true;
            auto const add   = [&]<typename H>() {
                if constexpr(HasUsage<H>) {
                    std::string_view const text{H::usage()};
                    if(!text.empty()) {
                        out_.put(first ? " " : " | ");
                        first = false;
                        out_.put(text);
                    }
                }
            };
            (add.template operator()<Handlers>(), ...);
            out_.put("\n");
        }
        // The `end` line every client reads until is the SERVER's to write,
        // not the handlers': nineteen hand-written copies of it were exactly
        // as forgettable as they sound, and a reply without one holds the
        // client until the idle deadline. Appended after ANY non-empty reply
        // - the usage line included, which used to go out unterminated. The
        // truncation trailer below carries its own `end` and overrides.
        if(!out_.empty()) { out_.put("end\n"); }
        if(out_.truncated()) { out_.putTrailer("truncated\nend\n"); }
    }

    void release() {
        if(conn_ && !conn_.closed()) { conn_.close(); }
        conn_ = Stream{};
        out_.clear();
        sent_ = 0;
        in_.clear();
    }

    Port               port_;
    LineCommandConfig  config_;
    TokenBucket<Clock> sessions_{Traits::adminSessionRate};
    Stream             conn_{};
    Writer             out_{};
    std::size_t        sent_{0};
    // 128 bytes is not arbitrary: the longest command any handler has taken so
    // far is "mode sta <32-char ssid> <63-char passphrase>" at 106, and a
    // 96-byte buffer silently truncated the passphrase and reported success.
    LineReader<InSize> in_{};
    time_point         deadline_{};
    time_point         pausedUntil_{};
    bool               authenticated_{false};
};

template<typename Port>
LineCommandServer(Port) -> LineCommandServer<Port>;

template<typename Port>
LineCommandServer(Port,
                  LineCommandConfig) -> LineCommandServer<Port>;

}   // namespace Kvasir::Net

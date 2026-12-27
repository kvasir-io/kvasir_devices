// Fuzz the admin port: LineCommandServer over the real TCP engine, and LineReader on its own.
//
// The admin server parses text from whoever can open a TCP connection to it, and its handlers SET things. Until this
// target only test_line_server drove it, with the inputs its author thought of. Here the fuzzer is the peer: a script
// of segments (any bytes, any split), time steps, ACKs, FINs, RSTs and new connections from four kinds of source
// (inside the configured prefix, v4 and v6 link-local, outside the bound), against a server with or without a token.
//
// Oracles, besides ASan/UBSan and the library's bounds checks:
//   * a source outside the bound never gets a byte of payload back;
//   * with a token set, no handler runs unless some connection's stream began with the token line;
//   * liveness: once the script is done and the peers acknowledge everything, the server lets go of its slot
//     within its idle deadline - no input wedges it;
//   * LineReader (first byte odd): every line it hands back is the next run of the input up to a terminator, or a
//     full buffer of it, so nothing is lost, duplicated or reordered whatever the chunking.

#include "HostEnvironment.hpp"
#include "TcpTestHelpers.hpp"
#include "kvasir/Net/LineCommandServer.hpp"
#include "kvasir/Net/TcpConnectionPool.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

using namespace Kvasir::Net;
using namespace KvasirTcpTest;
using NetFuzz::FuzzClock;

namespace {

struct Input {
    std::uint8_t const* p;
    std::size_t         n;

    [[nodiscard]] bool empty() const { return n == 0; }

    std::uint8_t u8() {
        if(n == 0) { return 0; }
        --n;
        return *p++;
    }

    std::span<std::uint8_t const> take(std::size_t count) {
        count = std::min(count, n);
        std::span<std::uint8_t const> const out{p, count};
        p += count;
        n -= count;
        return out;
    }
};

[[noreturn]] void violated() { __builtin_trap(); }

// ---- LineReader alone ------------------------------------------------------------------------------------------------

void fuzzLineReader(Input in) {
    constexpr std::size_t capacity = 16;
    // The chunk sizes come first, the text after them.
    auto const chunks = in.take(in.u8() % 16U);
    auto const text   = in.take(in.n);

    struct Feed {
        std::span<std::uint8_t const> data;
        std::span<std::uint8_t const> chunks;
        std::size_t                   at{0};
        std::size_t                   turn{0};

        std::span<std::byte> receive(std::span<std::byte> into) {
            std::size_t limit = into.size();
            if(!chunks.empty()) {
                limit = std::min<std::size_t>(limit, chunks[turn++ % chunks.size()]);
            }
            auto const n = std::min(limit, data.size() - at);
            for(std::size_t i = 0; i < n; ++i) { into[i] = static_cast<std::byte>(data[at + i]); }
            at += n;
            return into.first(n);
        }
    };

    LineReader<capacity> reader;
    Feed                 feed{text, chunks};
    std::size_t          cursor = 0;   // how far the lines handed back have covered the text
    for(std::size_t call = 0; call < 4 * text.size() + 8; ++call) {
        auto const line = reader.readLine(feed);
        if(!line) {
            if(feed.at == text.size()) { break; }
            continue;
        }
        if(line->size() > capacity || cursor + line->size() > text.size()) { violated(); }
        for(std::size_t i = 0; i < line->size(); ++i) {
            if(static_cast<std::uint8_t>((*line)[i]) != text[cursor + i]) { violated(); }
            if((*line)[i] == '\r' || (*line)[i] == '\n') { violated(); }
        }
        cursor += line->size();
        // A full buffer is a line without a terminator: one of `capacity` characters can have none behind it in a
        // buffer of `capacity`, and a terminator that follows comes back as an empty line of its own.
        if(line->size() == capacity) { continue; }
        if(cursor >= text.size()) { violated(); }   // a short line must have ended at a terminator
        bool const cr = text[cursor] == '\r';
        ++cursor;
        if(cr && cursor < feed.at && text[cursor] == '\n') { ++cursor; }
    }
    // What was read and never handed back as a line is what the reader still holds.
    if(feed.at < cursor || feed.at - cursor != reader.pending()) { violated(); }
}

// ---- the server --------------------------------------------------------------------------------------------------------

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

constexpr std::uint16_t    adminPort = 8083;
constexpr std::uint16_t    window    = 4096;
constexpr std::string_view token     = "k3";

constexpr std::array<IpPrefix, 1> inside{IpPrefix::fromText("192.0.2.0/24").value()};
Ipv4Address const                 gateway{"192.0.2.1"};
Ipv4Address const                 v4LinkLocal{"169.254.7.9"};
Ipv4Address const                 outside{"203.0.113.7"};
Ipv6Address const                 v6LinkLocal{"fe80::2"};

struct Peer {
    IpAddr        from{};
    std::uint16_t port{};
    std::uint32_t seq{1001};
    bool          refused{false};   // outside the bound
    std::string   sent{};           // the stream it sent, for the token oracle
};

// Did this stream begin (after empty lines) with the token line?
[[nodiscard]] bool beganWithToken(std::string_view stream) {
    auto const start = stream.find_first_not_of("\r\n");
    if(start == std::string_view::npos) { return false; }
    auto const rest = stream.substr(start);
    return rest.starts_with(token) && rest.size() > token.size()
        && (rest[token.size()] == '\r' || rest[token.size()] == '\n');
}

struct Harness;

// The handlers, in the shape AdminCommands.hpp uses: one that answers, one that echoes words (CommandLine::word over
// fuzzed text), one that overruns the writer, one that pauses the server.
struct Ping {
    Harness* h{};

    template<typename Writer>
    bool command(CommandLine const& cmd,
                 Writer&            out);

    static constexpr std::string_view usage() { return "ping"; }
};

struct Echo {
    Harness* h{};

    template<typename Writer>
    bool command(CommandLine const& cmd,
                 Writer&            out);

    static constexpr std::string_view usage() { return "echo <words>"; }
};

struct Big {
    template<typename Writer>
    bool command(CommandLine const& cmd,
                 Writer&            out) {
        if(!cmd.is("big")) { return false; }
        for(int i = 0; i < 40; ++i) { out.putLine("0123456789"); }
        return true;
    }
};

struct Pause {
    Server* server{};

    template<typename Writer>
    bool command(CommandLine const& cmd,
                 Writer&            out) {
        if(!cmd.is("pause")) { return false; }
        server->pauseUntil(FuzzClock::now() + std::chrono::milliseconds{700});
        out.putLine("paused");
        return true;
    }
};

struct Harness {
    NetFuzz::NullLink link{};
    HostEth           eth{};
    Pool              pool{};
    Server            admin{Pool::Port{}};
    bool              tokenSet{false};
    std::vector<Peer> peers{};
    std::uint16_t     nextPort{40000};
    Ping              ping{this};
    Echo              echo{this};
    Big               big{};
    Pause             pause{&admin};

    Harness(Harness const&)            = delete;
    Harness& operator=(Harness const&) = delete;

    explicit Harness(bool withToken) : tokenSet{withToken} {
        link.keepFrames        = true;
        link.stack.host.secret = NetFuzz::testKey(0x11e5U);
        auto const now         = FuzzClock::now();
        link.stack.arp.insert(peerIp, peerMac, now);
        link.stack.arp.insert(gateway, peerMac, now);
        link.stack.ndp.insert(v6LinkLocal, peerMac, now);
        eth.stack = &link.stack;
        admin     = Server{
          pool.open(eth, adminPort, PortClass::service),
          LineCommandConfig{.allowed = inside,
                            .token   = withToken ? token : std::string_view{},
                            .idle    = std::chrono::seconds{2}}
        };
    }

    // A handler ran: with a token set, some peer must have presented it first.
    void handled() {
        if(!tokenSet) { return; }
        if(std::ranges::none_of(peers, [](Peer const& peer) { return beganWithToken(peer.sent); }))
        {
            violated();
        }
    }

    [[nodiscard]] IpAddr ours(IpAddr const& from) const {
        return from.isV4() ? IpAddr{ourIp} : IpAddr{link.stack.host.v6LinkLocal};
    }

    void deliver(Peer const&             peer,
                 std::vector<std::byte>& seg) {
        IpAddr const dst = ours(peer.from);
        storeBigEndian<std::uint16_t>(seg, 16, 0);
        storeBigEndian<std::uint16_t>(seg,
                                      16,
                                      l4ChecksumIp(peer.from,
                                                   dst,
                                                   std::to_underlying(IpProto::tcp),
                                                   std::span<std::byte const>{seg}));
        link.stack.tcp.onSegment(
          L4In{peer.from, dst, std::to_underlying(IpProto::tcp), std::span<std::byte>{seg}},
          FuzzClock::now());
    }

    void connect(std::uint8_t kind) {
        if(peers.size() >= 16) { return; }
        Peer peer{};
        switch(kind % 4U) {
        case 0: peer.from = IpAddr{peerIp}; break;
        case 1: peer.from = IpAddr{v4LinkLocal}; break;
        case 2:
            peer.from    = IpAddr{outside};
            peer.refused = true;
            break;
        default: peer.from = IpAddr{v6LinkLocal}; break;
        }
        peer.port = nextPort++;
        auto syn  = segment(peer.port, adminPort, 1000, 0, tcp_flag::syn, window);
        deliver(peer, syn);
        // The handshake waits in the listen backlog; the third leg makes the connection.
        if(auto const next = NetFuzz::halfOpenAck(link.stack, peer.port)) {
            auto ack = segment(peer.port, adminPort, 1001, *next, tcp_flag::ack, window);
            deliver(peer, ack);
        }
        peers.push_back(peer);
    }

    void send(Peer&                         peer,
              std::span<std::uint8_t const> bytes) {
        auto const* c = findConn(link.stack, peer.port, adminPort);
        if(c == nullptr) { return; }
        auto seg = segment(peer.port,
                           adminPort,
                           peer.seq,
                           c->sndNxt.value(),
                           tcp_flag::ack | tcp_flag::psh,
                           window,
                           std::as_bytes(bytes));
        deliver(peer, seg);
        peer.seq += static_cast<std::uint32_t>(bytes.size());
        peer.sent.append(reinterpret_cast<char const*>(bytes.data()), bytes.size());
    }

    void control(Peer&        peer,
                 std::uint8_t flags) {
        auto const* c = findConn(link.stack, peer.port, adminPort);
        if(c == nullptr) { return; }
        auto seg = segment(peer.port, adminPort, peer.seq, c->sndNxt.value(), flags, window);
        deliver(peer, seg);
        if((flags & tcp_flag::fin) != 0) { ++peer.seq; }
    }

    void ackAll() {
        for(auto& peer : peers) { control(peer, tcp_flag::ack); }
    }

    // One pass, and what it put on the wire: a refused peer must never be answered.
    void pass() {
        admin.service(NetFuzz::tick(), ping, echo, big, pause);
        link.stack.tcp.service(FuzzClock::now());
        for(auto const& frame : link.frames) {
            auto const seg = lastTcpSegment(frame);
            if(!seg || seg->payloadSize == 0) { continue; }
            for(auto const& peer : peers) {
                if(peer.refused && peer.port == seg->dport) { violated(); }
            }
        }
        link.frames.clear();
    }
};

template<typename Writer>
bool Ping::command(CommandLine const& cmd,
                   Writer&            out) {
    if(!cmd.is("ping")) { return false; }
    h->handled();
    out.putLine("pong");
    return true;
}

template<typename Writer>
bool Echo::command(CommandLine const& cmd,
                   Writer&            out) {
    if(!cmd.is("echo")) { return false; }
    h->handled();
    for(std::size_t i = 1; i < 6; ++i) {
        auto const word = cmd.word(i);
        if(word.empty()) { break; }
        out.putLine(word);
    }
    return true;
}

void fuzzServer(Input in,
                bool  withToken) {
    Harness h{withToken};
    h.connect(in.u8());
    for(std::size_t step = 0; step < 64 && !in.empty(); ++step) {
        auto const op   = in.u8();
        auto const arg  = static_cast<std::uint8_t>(op >> 3);
        Peer*      peer = h.peers.empty() ? nullptr : &h.peers[arg % h.peers.size()];
        switch(op & 7U) {
        case 0:
            if(peer != nullptr) { h.send(*peer, in.take(in.u8() % 48U)); }
            break;
        case 1: FuzzClock::advance(std::chrono::milliseconds{250} * (arg + 1)); break;
        case 2: h.ackAll(); break;
        case 3:
            if(peer != nullptr) { h.control(*peer, tcp_flag::fin | tcp_flag::ack); }
            break;
        case 4:
            if(peer != nullptr) { h.control(*peer, tcp_flag::rst); }
            break;
        case 5: h.connect(arg); break;
        case 6:
            for(int i = 0; i < arg % 4; ++i) { h.pass(); }
            break;
        default:
            {
                // The token line itself, so a run gets past the gate without guessing it - and then a command.
                if(peer != nullptr) {
                    static constexpr std::string_view line = "k3\nping\n";
                    h.send(
                      *peer,
                      std::span{reinterpret_cast<std::uint8_t const*>(line.data()), line.size()});
                }
                break;
            }
        }
        h.pass();
    }
    // Liveness: the peers acknowledge everything, time passes, and the server must let go.
    for(int i = 0; i < 24; ++i) {
        h.ackAll();
        FuzzClock::advance(std::chrono::milliseconds{500});
        h.pass();
    }
    if(h.admin.busy()) { violated(); }
}

}   // namespace

extern "C" int LLVMFuzzerTestOneInput(std::uint8_t const* data,
                                      std::size_t         size) {
    FuzzClock::reset();
    Input      in{data, size};
    auto const mode = in.u8();
    if((mode & 1U) != 0) {
        fuzzLineReader(in);
    } else {
        fuzzServer(in, (mode & 2U) != 0);
    }
    return 0;
}

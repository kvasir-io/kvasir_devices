// Whether a stack's window and ring sizes let TCP actually run.
//
// WHY THIS EXISTS. A 10BASE-T1S configuration shipped with `rxBytes = 4096` and
// `txBytes = 2048`, arrived at by a bandwidth-delay argument that was correct
// about bandwidth-delay and still produced a link running at a tenth of its
// medium: 0.63 Mbit/s upload and 2.67 Mbit/s download against a 7.5 Mbit/s
// UDP ceiling. Both numbers looked reasonable, both were wrong, and NOTHING on
// the host said so - every unit test passed, every fuzz target passed, and the
// defect was only visible as a throughput figure measured against a real peer.
//
// That is the gap these tests close. They do not measure throughput; they
// assert the two structural properties that throughput follows from, using the
// real TCP engine and deliberately-sized traits so the pathology is reproduced
// rather than described:
//
//   1. A SEND RING BELOW TWO MSS ships one segment per round trip. Once one
//      full segment is in flight the remainder is necessarily smaller than a
//      segment, so Nagle holds it - correctly - until the flight is
//      acknowledged. The measured symptom on hardware was an average segment
//      of 1018 bytes against an MSS of 1448, and `tcp_nagle_held` at 19371 in
//      ten seconds.
//
//   2. A RECEIVE WINDOW BELOW THREE MSS stops the ACK clock. The sender needs
//      room for two full segments in flight plus one more arriving while the
//      ACK comes back; below that it runs out of window and stops for the rest
//      of the round trip, after every two segments. Where the second one is not
//      acknowledged at once - timestamps not counted, two segments beside them
//      are less than two MSS - each such stop lasts until the 40 ms timer. The
//      host's own TCP_INFO said it exactly: `rwnd_limited 98.1%`, `snd_wnd
//      4096`, and an RTT of 43.5 ms against a minimum of 1.24.
//
// And the segment that is small because the PEER'S WINDOW truncated it (RFC
// 9293 section 3.8.6.2.1, Tcp::windowCutHolds): sent from half a segment on, held for the override timeout below, or
// a slow reader is sent crumbs. What a peer gets then is counted in
// virtual time against a receiver of each kind (whatAPeerGets).
//
// The sizes here are chosen to straddle the rules, not copied from any board.
// A shipped configuration is guarded where its numbers live: by
// static_asserts beside each traits struct of the firmware that uses it.

#include "HostEnvironment.hpp"
#include "TcpPeerShift.hpp"

#include <chrono>
#include <cstdio>
#include <cstring>
#include <span>
#include <utility>
#include <vector>

using namespace Kvasir::Net;
using NetFuzz::FuzzClock;

namespace {

int failures = 0;

void check(bool        ok,
           char const* what) {
    std::printf("  %-64s %s\n", what, ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

constexpr std::uint16_t serverPort = 8080;
constexpr std::uint16_t peerPort   = 40100;
// The MSS this peer offers. 1460 is the Ethernet figure; the engine subtracts
// its own option bytes from it, so the payload cap is a little under.
constexpr std::uint16_t peerMss = 1460;

Ipv4Address const ourIp{"192.0.2.50"};
Ipv4Address const peerIp{"192.0.2.60"};
MacAddress const  peerMac{"02:00:00:00:00:02"};

// ---------------------------------------------------------------------------
// Traits parameterised by the two sizes under test, so one harness can run the
// same traffic through a tight configuration and a roomy one.
// ---------------------------------------------------------------------------
template<std::size_t Rx, std::size_t Tx>
struct SizedSizing : BaseNetTraits {
    static constexpr TcpSizing     tcp{.connections = 2,
                                       .listeners   = 1,
                                       .rxBytes     = Rx,
                                       .txBytes     = Tx,
                                       .oooBlocks   = 4};
    static constexpr PacketSizing  packets{.count = 16, .largeSlots = 4};
    static constexpr UdpSizing     udp{.sockets = 2, .rxDatagrams = 2};
    static constexpr ServiceSizing services{.txStagingFrames = 8};
};

template<std::size_t Rx, std::size_t Tx>
struct SizedConfig {
    using Traits = ResolvedTraits<SizedSizing<Rx, Tx>>;

    static constexpr MacAddress mac = "02:00:00:00:00:01"_mac;

    static constexpr std::string_view hostname = "sizing";

    static constexpr StaticIpConfig ipConfig{"192.0.2.50"_ip,
                                             "192.0.2.1"_gateway,
                                             "255.255.255.0"_subnet_mask};
};

// A link that keeps every frame it is handed, so a test can look at what
// actually went on the wire rather than at a counter.
template<std::size_t Rx, std::size_t Tx>
class CaptureLink {
public:
    using Config = SizedConfig<Rx, Tx>;
    using Traits = typename Config::Traits;
    using Stack  = NetStack<FuzzClock, Config>;

    CaptureLink() {
        stack.host.packetSink    = PacketSink<Traits>::template bind<&CaptureLink::sink>(*this);
        stack.host.ip            = Config::ipConfig.ownIp;
        stack.host.gateway       = Config::ipConfig.gateway;
        stack.host.subnet        = Config::ipConfig.subnetMask;
        stack.host.mac           = Config::mac;
        stack.host.v6LinkLocal   = linkLocalFromMac(stack.host.mac);
        stack.dhcpClient.enabled = false;
        stack.dhcpv6.enabled     = false;
    }

    CaptureLink(CaptureLink const&)            = delete;
    CaptureLink& operator=(CaptureLink const&) = delete;

    Stack stack{NetFuzz::testKey()};

    // Payload length of every TCP segment we sent that carried data.
    std::vector<std::size_t> payloads;
    // And the sequence number of each.
    std::vector<std::uint32_t> sequences;
    std::size_t                pureAcks{0};

    void forget() {
        payloads.clear();
        sequences.clear();
        pureAcks = 0;
    }

    [[nodiscard]] std::size_t dataBytes() const {
        std::size_t total = 0;
        for(auto const n : payloads) { total += n; }
        return total;
    }

private:
    bool sink(Packet<Traits>&& frame) {
        auto const bytes = frame.data();
        // Ethernet 14, IPv4 20 (no options here), then the TCP header whose
        // length is in the top nibble of byte 12.
        if(bytes.size() >= 14 + 20 + 20 && bytes[12] == std::byte{0x08}
           && bytes[13] == std::byte{0x00})
        {
            auto const ip    = bytes.subspan(14);
            auto const proto = static_cast<std::uint8_t>(ip[9]);
            auto const ihl   = (static_cast<std::uint8_t>(ip[0]) & 0x0FU) * 4U;
            auto const total = loadBigEndian<std::uint16_t>(ip, 2);
            if(proto == std::to_underlying(IpProto::tcp) && total >= ihl) {
                auto const tcp     = ip.subspan(ihl);
                auto const offset  = (static_cast<std::uint8_t>(tcp[12]) >> 4) * 4U;
                auto const payload = static_cast<std::size_t>(total) - ihl - offset;
                if(payload > 0) {
                    payloads.push_back(payload);
                    sequences.push_back(loadBigEndian<std::uint32_t>(tcp, 4));
                } else {
                    ++pureAcks;
                }
            }
        }
        return true;
    }
};

std::vector<std::byte> segment(std::uint32_t              seq,
                               std::uint32_t              ack,
                               std::uint8_t               flags,
                               std::uint16_t              window,
                               std::span<std::byte const> payload = {},
                               std::span<std::byte const> options = {}) {
    std::size_t const      hdr = 20 + options.size();
    std::vector<std::byte> out(hdr + payload.size());
    storeBigEndian<std::uint16_t>(out, 0, peerPort);
    storeBigEndian<std::uint16_t>(out, 2, serverPort);
    storeBigEndian<std::uint32_t>(out, 4, seq + KvasirTcpTest::peerShift);
    storeBigEndian<std::uint32_t>(out, 8, ack);
    out[12] = static_cast<std::byte>((hdr / 4) << 4);
    out[13] = static_cast<std::byte>(flags);
    storeBigEndian<std::uint16_t>(out, 14, window);
    if(!options.empty()) { std::memcpy(out.data() + 20, options.data(), options.size()); }
    if(!payload.empty()) { std::memcpy(out.data() + hdr, payload.data(), payload.size()); }
    return out;
}

template<typename Stack>
void deliver(Stack&                  stack,
             std::vector<std::byte>& seg) {
    IpAddr const src{peerIp};
    IpAddr const dst{ourIp};
    storeBigEndian<std::uint16_t>(seg, 16, 0);
    std::span<std::byte> const view{seg.data(), seg.size()};
    storeBigEndian<std::uint16_t>(
      seg,
      16,
      l4ChecksumIp(src, dst, std::to_underlying(IpProto::tcp), std::span<std::byte const>{view}));
    stack.tcp.onSegment(L4In{src, dst, std::to_underlying(IpProto::tcp), view}, FuzzClock::now());
}

template<typename Stack>
auto* findConn(Stack& stack) {
    for(auto& c : stack.tcp.conns) {
        if(c.state != TcpState::closed && c.remotePort == peerPort) { return &c; }
    }
    return static_cast<decltype(&stack.tcp.conns[0])>(nullptr);
}

// Establish with an explicit MSS option, so the segment size under test is the
// peer's offer and not a default.
template<typename Link>
auto* establish(Link&         link,
                std::uint16_t window) {
    auto&                          stack = link.stack;
    std::array<std::byte, 4> const opts{std::byte{2},
                                        std::byte{4},
                                        static_cast<std::byte>(peerMss >> 8),
                                        static_cast<std::byte>(peerMss & 0xFF)};
    auto                           syn = segment(1000, 0, tcp_flag::syn, window, {}, opts);
    deliver(stack, syn);
    auto const next = NetFuzz::halfOpenAck(stack, peerPort);
    if(next) {
        auto ack = segment(1001, *next, tcp_flag::ack, window);
        deliver(stack, ack);
    }
    return findConn(stack);
}

// Run the connection for a while, acknowledging everything the device sends
// and keeping the peer's window open, so the only thing that can limit the
// transfer is the device's own sizing.
template<typename Link,
         typename Conn>
void pump(Link&         link,
          Conn*         c,
          std::uint16_t peerWindow,
          int           rounds) {
    auto&                        stack = link.stack;
    std::vector<std::byte> const chunk(4096, std::byte{0xAB});
    for(int i = 0; i < rounds; ++i) {
        // Keep the application's side of the send queue topped up.
        (void)c->send(std::span<std::byte const>{chunk});
        stack.serviceFast(FuzzClock::now());
        FuzzClock::advance(std::chrono::milliseconds{1});
        // Acknowledge everything outstanding - a peer with an infinitely fast
        // reader, so nothing here is the peer's fault.
        auto ack = segment(1001, c->sndNxt.value(), tcp_flag::ack, peerWindow);
        deliver(stack, ack);
        stack.serviceFast(FuzzClock::now());
        FuzzClock::advance(std::chrono::milliseconds{1});
    }
}

// A connection to a peer that offers `window`, and `octets` queued on it; the first segments are still to go.
struct Queued {
    using Link       = CaptureLink<16384, 16384>;
    using Connection = std::remove_reference_t<decltype(std::declval<Link&>().stack.tcp.conns[0])>;

    Link        link;
    Connection* connection;

    static Connection* opened(Link&         link,
                              std::uint16_t window) {
        FuzzClock::reset();
        link.stack.host.secret = NetFuzz::testKey(9 + KvasirTcpTest::keySalt);
        (void)link.stack.tcpListen(serverPort);
        link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());
        return establish(link, window);
    }

    explicit Queued(std::uint16_t window,
                    std::size_t   octets,
                    bool          nodelay = false)
      : connection{opened(link,
                          window)} {
        check(connection != nullptr, "precondition: connection established");
        if(connection == nullptr) { return; }
        connection->nodelay = nodelay;
        connection->cwnd    = 65535;   // the peer's window alone limits what goes
        link.forget();
        std::vector<std::byte> const data(octets, std::byte{0xCD});
        check(connection->send(std::span<std::byte const>{data}) == octets,
              "precondition: the ring takes it");
    }

    void pass() { link.stack.serviceFast(FuzzClock::now()); }

    // Everything sent is acknowledged, and `window` offered.
    void acknowledge(std::uint16_t window) {
        auto ack = segment(1001, connection->sndNxt.value(), tcp_flag::ack, window);
        deliver(link.stack, ack);
    }
};

using Sent = std::vector<std::size_t>;

// Between one segment and two: a full one and the rest, in one pass. A receiver acknowledges the second at once.
void aWindowOfLessThanTwoSegments() {
    for(std::uint16_t const window :
        {std::uint16_t{2000}, std::uint16_t{1500}, std::uint16_t{2919}})
    {
        Queued peer{window, 8192};
        if(peer.connection == nullptr) { return; }
        peer.pass();
        check(peer.link.payloads == Sent{peerMss, std::size_t{window} - peerMss},
              "a window of less than two segments is filled by a full one and the rest");
    }
    // Of the 540 octets behind the full segment 300 are taken, and 240 are less than half.
    Queued peer{2000, peerMss + 300U};
    if(peer.connection == nullptr) { return; }
    peer.connection->nodelay = true;
    peer.pass();
    check(peer.link.payloads == Sent{peerMss, 300}, "precondition: all that is queued goes");
    std::vector<std::byte> const more(4096, std::byte{0xCD});
    check(peer.connection->send(std::span<std::byte const>{more}) == more.size(),
          "precondition: the ring takes more");
    peer.pass();
    check(peer.link.payloads == Sent{peerMss, 300}, "less than half of what fits behind it waits");
}

// Below half a segment it waits out the override timeout, whatever is in flight, Nagle or not; from there on it goes.
void lessThanHalfASegmentWaits() {
    using std::chrono::milliseconds;
    constexpr std::uint16_t half = peerMss / 2U;
    for(bool const nodelay : {false, true}) {
        for(std::uint16_t const rest : {half, static_cast<std::uint16_t>(half - 1U)}) {
            Queued peer{static_cast<std::uint16_t>(5U * peerMss + rest), 16384, nodelay};
            if(peer.connection == nullptr) { return; }
            peer.pass();
            Sent expected(5, peerMss);
            if(rest == half) { expected.push_back(rest); }
            check(peer.link.payloads == expected,
                  "behind five segments in flight half a segment goes, an octet less waits");
            check((peer.link.stack.host.stats.tcpSndWndHeld != 0) == (rest != half),
                  "and is counted as held for the window");
        }
        Queued peer{8000, 16384, nodelay};
        if(peer.connection == nullptr) { return; }
        peer.pass();
        auto const offered = [&](std::uint16_t window) {
            peer.acknowledge(window);
            peer.link.forget();
            peer.pass();
            return peer.link.payloads;
        };
        check(offered(half) == Sent{half}, "with nothing in flight half a segment goes too");
        check(offered(half - 1U).empty(), "and an octet less waits");
        FuzzClock::advance(milliseconds{199});
        peer.pass();
        check(peer.link.payloads.empty(), "for the override timeout");
        FuzzClock::advance(milliseconds{1});
        peer.pass();
        check(peer.link.payloads == Sent{half - 1U}, "200 ms");
        check(offered(half - 1U).empty(), "the next waits its own");
        FuzzClock::advance(milliseconds{150});
        check(offered(0).empty(), "precondition: the window is shut");
        FuzzClock::advance(milliseconds{100});
        check(offered(half - 1U).empty(), "which begins again where the window was shut between");
        FuzzClock::advance(milliseconds{150});
        check(offered(2U * peerMss + half - 1U) == Sent(2, peerMss),
              "full segments go, and what is left of the window waits");
        FuzzClock::advance(milliseconds{199});
        peer.pass();
        check(peer.link.payloads == Sent(2, peerMss), "for a time of its own");
        FuzzClock::advance(milliseconds{1});
        peer.pass();
        check(peer.link.payloads.size() == 3, "200 ms again");
    }
    {
        Queued peer{8000, 5U * peerMss + 100U};
        if(peer.connection == nullptr) { return; }
        peer.pass();
        check(peer.link.stack.host.stats.tcpSndWndHeld == 0
                && peer.link.stack.host.stats.tcpNagleHeld != 0,
              "all that is queued, the window has room for: Nagle's, not the window's");
        peer.acknowledge(8000);
        peer.link.forget();
        peer.pass();
        check(peer.link.payloads == Sent{100}, "and goes with nothing in flight, however small");
    }
}

// Of a peer that never offered a whole segment half of the most it did is asked for.
void aPeerWithLessThanASegment() {
    Queued peer{500, 8192};
    if(peer.connection == nullptr) { return; }
    peer.pass();
    check(peer.link.payloads == Sent{500}, "a window of 500 octets is filled at once");
    peer.acknowledge(250);
    peer.pass();
    check(peer.link.payloads == Sent{500, 250}, "and half of it");
    peer.acknowledge(249);
    peer.pass();
    check(peer.link.payloads == Sent{500, 250}, "an octet less waits");
}

// A peer that offered two segments and has 2048 octets since, as a receive ring over a shared arena has while others hold
// the blocks: a full one and the rest go, and what the first one's acknowledgement opens behind them.
void aWindowThatShrinks() {
    Queued peer{2U * peerMss, 16384};
    if(peer.connection == nullptr) { return; }
    peer.pass();
    peer.acknowledge(2048);
    peer.link.forget();
    peer.pass();
    constexpr std::size_t rest = 2048U - peerMss;
    check(peer.link.payloads == Sent{peerMss, rest}, "2048 octets left of 2920 are filled at once");
    auto ack = segment(1001, peer.connection->sndUna.value() + peerMss, tcp_flag::ack, 2048);
    deliver(peer.link.stack, ack);
    peer.pass();
    check(peer.link.payloads == Sent{peerMss, rest, peerMss},
          "and again behind the acknowledgement of the first");
}

// A receiver and its reader.
struct Reader {
    char const*   name;
    std::uint32_t buffer;      // RCV.BUFF
    std::uint16_t handshake;   // the window of its SYN
    bool steps;   // its right edge moves by min(half the buffer, one MSS), else by any octet read
    std::uint32_t reads;   // this many octets, each `every`; 0: all, at once
    int           every;   // ms
    bool
      segments;   // acknowledges every second segment, else every two MSS of octets; else after 40 ms
    double      least;   // octets a second it has to get
    double      most;    // and at most, where a cost is written down
    std::size_t mean;    // octets a segment at least
};

// What `reader` gets in 2 s, 1 ms away in each direction, from a sender that always has more.
void whatOnePeerGets(Reader const& reader) {
    constexpr int runs = 2000;
    Queued        peer{reader.handshake, 0};
    if(peer.connection == nullptr) { return; }
    auto& connection = *peer.connection;

    struct Ack {
        int           at;
        std::uint32_t number;
        std::uint16_t window;
    };

    std::uint32_t const start        = connection.sndNxt.value();
    std::uint32_t       next         = start;
    std::uint32_t       edge         = start + reader.buffer;
    std::uint32_t       acknowledged = start;
    std::uint32_t       unread       = 0;
    std::uint32_t       largest      = 0;
    int                 ackAt        = -1;
    std::vector<Ack>    acks{
      {0, start, static_cast<std::uint16_t>(reader.buffer)}
    };
    std::vector<int>             arrives;
    std::size_t                  taken = 0;
    std::size_t                  heard = 0;
    std::vector<std::byte> const chunk(4096, std::byte{0xCD});

    auto const room = [&] { return next + (reader.buffer > unread ? reader.buffer - unread : 0U); };
    // By how much the right edge may move, and whether the reader lets it.
    auto const opens = [&](bool steps) {
        auto const more = static_cast<std::int32_t>(room() - edge);
        return more > 0
            && (!steps
                || static_cast<std::uint32_t>(more)
                     >= std::min<std::uint32_t>(reader.buffer / 2U, peerMss));
    };
    for(int now = 0; now < runs; ++now) {
        auto const acknowledge = [&] {
            if(opens(reader.steps)) { edge = room(); }
            acks.push_back({now + 1, next, static_cast<std::uint16_t>(edge - next)});
            acknowledged = next;
            ackAt        = -1;
        };
        for(; taken < arrives.size() && arrives[taken] <= now; ++taken) {
            auto const octets
              = std::min<std::uint32_t>(static_cast<std::uint32_t>(peer.link.payloads[taken]),
                                        edge - next);
            if(peer.link.sequences[taken] != next || octets == 0) {
                acknowledge();
                continue;
            }
            next += octets;
            unread  = reader.reads == 0 ? 0U : unread + octets;
            largest = std::max(largest, octets);
            if(reader.segments ? next - acknowledged > largest
                               : next - acknowledged >= 2U * peerMss)
            {
                acknowledge();
            } else if(ackAt < 0) {
                ackAt = now + 40;
            }
        }
        if(reader.reads != 0 && now % reader.every == 0) {
            unread -= std::min(unread, reader.reads);
        }
        // A window update, where the sender has less than a segment of it left.
        if((reader.reads != 0 ? edge - next < peerMss : edge == next) && opens(true)) {
            acknowledge();
        }
        if(ackAt >= 0 && now >= ackAt) { acknowledge(); }
        for(; heard < acks.size() && acks[heard].at <= now; ++heard) {
            auto ack = segment(1001, acks[heard].number, tcp_flag::ack, acks[heard].window);
            deliver(peer.link.stack, ack);
        }
        for(int pass = 0; pass < 4; ++pass) {
            (void)connection.send(std::span<std::byte const>{chunk});
            peer.pass();
        }
        peer.link.stack.serviceSlow(FuzzClock::now());
        arrives.resize(peer.link.payloads.size(), now + 1);
        FuzzClock::advance(std::chrono::milliseconds{1});
    }
    double const      rate = static_cast<double>(next - start) * 1000.0 / runs;
    std::size_t const mean
      = peer.link.payloads.empty() ? 0 : peer.link.dataBytes() / peer.link.payloads.size();
    std::printf("      %s: %.0f octets/s in segments of %zu\n", reader.name, rate, mean);
    check(rate >= reader.least, "it gets what its window allows");
    check(rate <= reader.most, "and no more than is written down");
    check(mean >= reader.mean, "in no smaller segments");
}

void whatAPeerGets() {
    constexpr double        any       = 1e9;
    static constexpr Reader readers[] = {
      // Acknowledged by the peer's delay timer it was 34,821: one full segment, and the rest held behind it.
      {         "2000 octets, ACK every two MSS",2000,  2000,true,    0,1, false,990'000,   any,1000                                                                                                         },
      {  "2000 octets, ACK every second segment",  2000,  2000,  true,    0,  1,  true,   990'000,   any, 1000},
      // A buffer that shrank: with the largest window ever seen for it 35,040, and 4,950.
      {                 "2048 octets after 2920",  2048,  2920,  true,    0,  1, false, 1'000'000,   any, 1000},
      {                "2048 octets after 65535",  2048, 65535,  true,    0,  1, false, 1'000'000,   any, 1000},
      {                "1000 octets after 65535",  1000, 65535,  true,    0,  1,  true,   490'000,   any, 1000},
      {       "1152 octets, 512 read each 50 ms",  1152,  1152,  true,  512, 50,  true,    10'000,   any, 1000},
      {"1152 octets after 65535, 512 each 50 ms",
       1152, 65535,
       true,  512,
       50,  true,
       10'000,   any,
       1000                                                                                                   },
      {           "4096 octets, 1024 each 10 ms",  4096,  4096,  true, 1024, 10,  true,   100'000,   any, 1000},
      // The window follows the reader octet by octet: sent every crumb at once, segments of 180.
      {  "8192 octets, 4 a ms, window in crumbs",  8192,  8192, false,    4,  1,  true,     7'500,   any,  730},
      {  "4096 octets, ACK every second segment",  4096,  4096,  true,    0,  1,  true, 1'380'000,   any, 1300},
      // The rest beside two segments goes too: held, 1,460,000.
      {         "4096 octets, ACK every two MSS",  4096,  4096,  true,    0,  1, false, 1'740'000,   any, 1300},
      {                           "65535 octets", 65535, 65535,  true,    0,  1,  true, 7'250'000,   any, 1450},
      // The cost: a buffer of less than half a segment after a larger one gets one segment in every timeout.
      {      "500 octets after 65535 (the cost)",   500, 65535,  true,    0,  1, false,     2'000, 3'000,  500},
    };
    for(auto const& reader : readers) { whatOnePeerGets(reader); }
}

// Every check of this suite; main() runs it once for each place the peer's sequence numbers may lie.
void everyCheck() {
    // ------------------------------------------------------------------ 1
    // A send ring below two MSS ships one segment per round trip.
    //
    // Same traffic, same peer, same everything except `txBytes`. The tight
    // case is that 10BASE-T1S configuration as it shipped; the roomy case is
    // what it ships with now.
    // ------------------------------------------------------------------
    std::size_t tightAvg   = 0;
    std::size_t roomyAvg   = 0;
    std::size_t tightBytes = 0;
    std::size_t roomyBytes = 0;
    {
        FuzzClock::reset();
        CaptureLink<16384, 2048> link{};   // tx below 2 x MSS
        link.stack.host.secret = NetFuzz::testKey(7 + KvasirTcpTest::keySalt);
        (void)link.stack.tcpListen(serverPort);
        link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());
        auto* c = establish(link, 65535);
        check(c != nullptr, "tight: connection established");
        if(c != nullptr) {
            link.forget();
            pump(link, c, 65535, 40);
            tightBytes = link.dataBytes();
            tightAvg   = link.payloads.empty() ? 0 : tightBytes / link.payloads.size();
            std::printf("      txBytes 2048: %zu segments, %zu bytes, average %zu\n",
                        link.payloads.size(),
                        link.dataBytes(),
                        tightAvg);
        }
    }
    {
        FuzzClock::reset();
        CaptureLink<16384, 8192> link{};   // tx well above 2 x MSS
        link.stack.host.secret = NetFuzz::testKey(7 + KvasirTcpTest::keySalt);
        (void)link.stack.tcpListen(serverPort);
        link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());
        auto* c = establish(link, 65535);
        check(c != nullptr, "roomy: connection established");
        if(c != nullptr) {
            link.forget();
            pump(link, c, 65535, 40);
            roomyBytes = link.dataBytes();
            roomyAvg   = link.payloads.empty() ? 0 : roomyBytes / link.payloads.size();
            std::printf("      txBytes 8192: %zu segments, %zu bytes, average %zu\n",
                        link.payloads.size(),
                        link.dataBytes(),
                        roomyAvg);
        }
    }
    // The rule, stated as the test: a ring of at least two segments must
    // produce close-to-full segments. Nine tenths rather than exactly MSS
    // because the last segment of a burst is legitimately short.
    check(roomyAvg * 10 >= static_cast<std::size_t>(peerMss) * 9,
          "a send ring above 2 x MSS sends close-to-full segments");
    // And the pathology it guards against, so the test cannot pass by measuring
    // nothing. BYTES MOVED in a fixed number of round trips is the right
    // discriminator, not average segment size: the undersized ring's damage is
    // that it ships ONE segment per round trip, so it loses on segment COUNT
    // far more than on segment size. On this harness it moves 70160 bytes
    // against 163840 - the same ~2.3x the board measured (2.67 -> 6.69 Mbit/s).
    check(roomyBytes * 2 >= tightBytes * 3,
          "a send ring below 2 x MSS moves far less per round trip (the defect)");

    // ------------------------------------------------------------------ 2
    // A segment the PEER'S WINDOW cut short.
    // ------------------------------------------------------------------
    aWindowOfLessThanTwoSegments();
    lessThanHalfASegmentWaits();
    aPeerWithLessThanASegment();
    aWindowThatShrinks();
    whatAPeerGets();

    // ------------------------------------------------------------------ 3
    // A receive window must hold three MSS.
    //
    // Two full segments in flight, plus one more arriving while the
    // acknowledgement for the first two is still on the wire. Below that a
    // sender restricted to whole segments runs out of window and stops for the
    // rest of the round trip, after every two segments.
    //
    // Asserted on what the engine actually advertises rather than on the
    // configured number, because with a shared arena those differ.
    // ------------------------------------------------------------------
    {
        FuzzClock::reset();
        CaptureLink<16384, 8192> link{};
        link.stack.host.secret = NetFuzz::testKey(11 + KvasirTcpTest::keySalt);
        (void)link.stack.tcpListen(serverPort);
        link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());
        auto const* c = establish(link, 65535);
        check(c != nullptr, "receive window: connection established");
        if(c != nullptr) {
            auto const advertised = static_cast<std::size_t>(c->lastAdvWnd);
            std::printf("      rxBytes 16384 advertises %zu (3 x MSS = %u)\n",
                        advertised,
                        3U * peerMss);
            check(advertised >= 3U * static_cast<std::size_t>(peerMss),
                  "rxBytes 16384 advertises at least 3 x MSS");
        }
    }
    {
        FuzzClock::reset();
        CaptureLink<4096, 8192> link{};   // the T1S board as it shipped
        link.stack.host.secret = NetFuzz::testKey(11 + KvasirTcpTest::keySalt);
        (void)link.stack.tcpListen(serverPort);
        link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());
        auto const* c = establish(link, 65535);
        if(c != nullptr) {
            auto const advertised = static_cast<std::size_t>(c->lastAdvWnd);
            std::printf("      rxBytes 4096  advertises %zu\n", advertised);
            // The guard on the guard: if this ever stops being too small, the
            // rule above has been silently weakened and test 3 proves nothing.
            check(advertised < 3U * static_cast<std::size_t>(peerMss),
                  "rxBytes 4096 does NOT (the shipped defect, still reproduced)");
        }
    }
}

}   // namespace

int main() {
    std::printf("TCP window and ring sizing\n");
    KvasirTcpTest::forEachPeerShift(everyCheck);

    std::printf(failures == 0 ? "all passed\n" : "%d FAILED\n", failures);
    return failures == 0 ? 0 : 1;
}

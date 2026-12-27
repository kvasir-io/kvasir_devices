// Tests for TCP timestamps (RFC 7323 sections 3-5) and SACK (RFC 2018 /
// RFC 6675), and for the compile-time switches that turn them off.
//
// Both features are negotiated in the handshake and then change what every
// subsequent segment looks like, which makes them unusually easy to get subtly
// wrong: a stack that mis-sizes the option area corrupts every segment, one
// that mis-applies the RFC 7323 section 4.3 rule echoes timestamps that measure
// nothing, and one that trusts SACK blocks from the peer can be talked into
// reading past the end of its own send ring.
//
// So these tests are as much about the negotiation and the hostile inputs as
// about the happy path. The headline claim - that SACK repairs several holes
// from one acknowledgement where NewReno needs a round trip each - is measured
// by running the same loss pattern through both and counting.

#include "HostEnvironment.hpp"
#include "TcpPeerShift.hpp"

#include <algorithm>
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
    std::printf("  %-68s %s\n", what, ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

constexpr std::uint16_t serverPort = 8080;
Ipv4Address const       ourIp{"192.0.2.50"};
Ipv4Address const       peerIp{"192.0.2.60"};
MacAddress const        peerMac{"02:00:00:00:00:02"};

// TCP option kinds, so the tests read like the RFCs.
constexpr std::uint8_t optEol      = 0;
constexpr std::uint8_t optNop      = 1;
constexpr std::uint8_t optMss      = 2;
constexpr std::uint8_t optWscale   = 3;
constexpr std::uint8_t optSackPerm = 4;
constexpr std::uint8_t optSack     = 5;
constexpr std::uint8_t optTs       = 8;

// ---------------------------------------------------------------------------
// Two configurations that differ ONLY in the feature switches, so any
// behavioural difference between them is attributable to the features and
// nothing else.
// ---------------------------------------------------------------------------

struct OptSizingBase : BaseNetTraits {
    // Room for eight full segments in flight, which is what a multi-hole loss
    // pattern needs to be expressible at all.
    static constexpr TcpSizing     tcp{.connections       = 4,
                                       .listeners         = 2,
                                       .rxBytes           = 32768,
                                       .txBytes           = 32768,
                                       .rxKeepPacketBytes = 0,
                                       .oooBlocks         = 8,
                                       .arenaBlocks       = 96,
                                       .arenaBlockBytes   = 1024};
    static constexpr PacketSizing  packets{.count = 24, .largeSlots = 1};
    static constexpr UdpSizing     udp{.sockets = 4, .rxDatagrams = 4};
    static constexpr ServiceSizing services{.txStagingFrames = 8};
};

struct FullSizing : OptSizingBase {
    static constexpr TcpFeatures features{.windowScaling = true,
                                          .timestamps    = true,
                                          .paws          = true,
                                          .sack          = true,
                                          .sackBlocks    = 4};
};

// Timestamps without PAWS: what R3 asks of a timestamp itself, with nothing in front of it.
struct TsNoPawsSizing : OptSizingBase {
    static constexpr TcpFeatures features{.windowScaling = true,
                                          .timestamps    = true,
                                          .paws          = false,
                                          .sack          = true,
                                          .sackBlocks    = 4};
};

// Everything off. Same buffers, same everything else.
struct PlainSizing : OptSizingBase {
    static constexpr TcpFeatures features{.windowScaling = false,
                                          .timestamps    = false,
                                          .paws          = false,
                                          .sack          = false};
};

// SACK without timestamps, so the option-area arithmetic is exercised in the
// arrangement where four blocks fit rather than three.
struct SackOnlySizing : OptSizingBase {
    static constexpr TcpFeatures features{.windowScaling = true,
                                          .timestamps    = false,
                                          .paws          = false,
                                          .sack          = true,
                                          .sackBlocks    = 4};
};

// PAWS asked for without timestamps: the resolver must fold it to off.
struct PawsNoTsSizing : OptSizingBase {
    static constexpr TcpFeatures features{.timestamps = false, .paws = true};
};

// Everything on, PLUS the hybrid keep-packet receive queue every real board
// runs (rxKeepPacketBytes = 512). No TCP test enabled it, and out-of-order
// data on it reset the connection on the radio.
struct KeepSizing : BaseNetTraits {
    static constexpr TcpSizing     tcp{.connections       = 4,
                                       .listeners         = 2,
                                       .rxBytes           = 32768,
                                       .txBytes           = 32768,
                                       .rxKeepPacketBytes = 512,
                                       .rxChunks          = 5,
                                       .oooBlocks         = 8,
                                       .arenaBlocks       = 64,
                                       .arenaBlockBytes   = 2048};
    static constexpr TcpFeatures   features{.windowScaling = true,
                                            .timestamps    = true,
                                            .paws          = true,
                                            .sack          = true,
                                            .sackBlocks    = 4};
    static constexpr PacketSizing  packets{.count = 24, .largeSlots = 2};
    static constexpr UdpSizing     udp{.sockets = 4, .rxDatagrams = 4};
    static constexpr ServiceSizing services{.txStagingFrames = 8};
};

using FullTraits     = ResolvedTraits<FullSizing>;
using TsNoPawsTraits = ResolvedTraits<TsNoPawsSizing>;
using PlainTraits    = ResolvedTraits<PlainSizing>;
using SackOnlyTraits = ResolvedTraits<SackOnlySizing>;
using KeepTraits     = ResolvedTraits<KeepSizing>;

template<typename T, char const* Name>
struct OptConfig {
    using Traits = T;

    static constexpr MacAddress mac = "02:00:00:00:00:01"_mac;

    static constexpr std::string_view hostname = std::string_view{Name};

    static constexpr StaticIpConfig ipConfig{"192.0.2.50"_ip,
                                             "192.0.2.1"_gateway,
                                             "255.255.255.0"_subnet_mask};
};

constexpr char fullName[]  = "full";
constexpr char plainName[] = "plain";
constexpr char sackName[]  = "sackonly";
constexpr char keepName[]  = "keep";
constexpr char tsNoPaws[]  = "tsnopaws";

using KeepConfig     = OptConfig<KeepTraits, keepName>;
using FullConfig     = OptConfig<FullTraits, fullName>;
using TsNoPawsConfig = OptConfig<TsNoPawsTraits, tsNoPaws>;
using PlainConfig    = OptConfig<PlainTraits, plainName>;
using SackConfig     = OptConfig<SackOnlyTraits, sackName>;

// A link that keeps EVERY frame, not just the last. Counting retransmissions
// per acknowledgement is the whole measurement in the SACK tests, and the last
// frame alone cannot express it.
template<typename Config>
class RecordingLink {
public:
    using Traits = typename Config::Traits;
    using Stack  = NetStack<FuzzClock, Config>;

    RecordingLink() {
        stack.host.packetSink    = PacketSink<Traits>::template bind<&RecordingLink::sink>(*this);
        stack.host.ip            = Config::ipConfig.ownIp;
        stack.host.gateway       = Config::ipConfig.gateway;
        stack.host.subnet        = Config::ipConfig.subnetMask;
        stack.host.mac           = Config::mac;
        stack.host.v6LinkLocal   = linkLocalFromMac(stack.host.mac);
        stack.dhcpClient.enabled = false;
        stack.dhcpv6.enabled     = false;
    }

    RecordingLink(RecordingLink const&)            = delete;
    RecordingLink& operator=(RecordingLink const&) = delete;

    Stack                               stack{NetFuzz::testKey()};
    std::vector<std::vector<std::byte>> frames;

    bool sink(Packet<Traits>&& frame) {
        auto const d = frame.data();
        frames.emplace_back(d.begin(), d.end());
        return true;
    }

    void clear() { frames.clear(); }

    [[nodiscard]] std::size_t count() const { return frames.size(); }

    void tick(std::chrono::milliseconds by) {
        FuzzClock::advance(by);
        stack.serviceFast(FuzzClock::now());
        stack.serviceSlow(FuzzClock::now());
    }
};

// ---------------------------------------------------------------------------
// Wire helpers
// ---------------------------------------------------------------------------

// What we can put on a segment we send *to* the stack.
struct Options {
    int                                                  wscale   = -1;   // >= 0 to include
    bool                                                 sackPerm = false;
    bool                                                 ts       = false;
    std::uint32_t                                        tsVal    = 0;
    std::uint32_t                                        tsEcr    = 0;
    std::vector<std::pair<std::uint32_t, std::uint32_t>> sack;
};

// The options of a segment under construction, appended in wire order.
struct OptionBytes {
    std::vector<std::byte> bytes{};

    void put8(std::uint8_t v) { bytes.push_back(static_cast<std::byte>(v)); }

    void put16(std::uint16_t v) {
        bytes.resize(bytes.size() + 2);
        storeBigEndian<std::uint16_t>(bytes, bytes.size() - 2, v);
    }

    void put32(std::uint32_t v) {
        bytes.resize(bytes.size() + 4);
        storeBigEndian<std::uint32_t>(bytes, bytes.size() - 4, v);
    }
};

std::vector<std::byte> segment(std::uint16_t              sport,
                               std::uint32_t              seq,
                               std::uint32_t              acknowledgment,
                               std::uint8_t               flags,
                               std::uint16_t              window,
                               Options const&             opt     = {},
                               std::span<std::byte const> payload = {}) {
    OptionBytes o{};

    if(flags & tcp_flag::syn) {
        o.put8(optMss);
        o.put8(4);
        o.put16(1460);
    }
    if(opt.sackPerm) {
        o.put8(optSackPerm);
        o.put8(2);
    }
    if(opt.ts) {
        if(!(flags & tcp_flag::syn)) {
            o.put8(optNop);
            o.put8(optNop);
        }
        o.put8(optTs);
        o.put8(10);
        o.put32(opt.tsVal);
        o.put32(opt.tsEcr);
    }
    if(opt.wscale >= 0) {
        o.put8(optNop);
        o.put8(optWscale);
        o.put8(3);
        o.put8(static_cast<std::uint8_t>(opt.wscale));
    }
    if(!opt.sack.empty()) {
        o.put8(optNop);
        o.put8(optNop);
        o.put8(optSack);
        o.put8(static_cast<std::uint8_t>(2 + 8 * opt.sack.size()));
        for(auto const& [l, r] : opt.sack) {
            o.put32(l);
            o.put32(r);
        }
    }
    while((o.bytes.size() % 4) != 0) { o.put8(optEol); }

    std::vector<std::byte> out(20 + o.bytes.size() + payload.size());
    storeBigEndian<std::uint16_t>(out, 0, sport);
    storeBigEndian<std::uint16_t>(out, 2, serverPort);
    storeBigEndian<std::uint32_t>(out, 4, seq + KvasirTcpTest::peerShift);
    storeBigEndian<std::uint32_t>(out, 8, acknowledgment);
    out[12] = static_cast<std::byte>(((20 + o.bytes.size()) / 4) << 4);
    out[13] = static_cast<std::byte>(flags);
    storeBigEndian<std::uint16_t>(out, 14, window);
    storeBigEndian<std::uint16_t>(out, 16, 0);
    storeBigEndian<std::uint16_t>(out, 18, 0);
    std::ranges::copy(o.bytes, out.begin() + 20);
    std::ranges::copy(payload, out.begin() + 20 + static_cast<std::ptrdiff_t>(o.bytes.size()));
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
    stack.tcp.onSegment(L4In{src, dst, std::to_underlying(IpProto::tcp), view},
                        FuzzClock::now(),
                        nullptr);
}

// What we read back out of a frame the stack emitted.
struct Emitted {
    bool                                                 found{false};
    std::size_t                                          doff{};
    std::uint8_t                                         flags{};
    std::uint32_t                                        seq{};
    std::uint32_t                                        ack{};
    std::uint16_t                                        window{};
    std::size_t                                          payload{};
    int                                                  wscale{-1};
    bool                                                 sackPerm{false};
    bool                                                 ts{false};
    std::uint32_t                                        tsVal{};
    std::uint32_t                                        tsEcr{};
    std::vector<std::pair<std::uint32_t, std::uint32_t>> sack;
    std::size_t totalLen{};   // IP payload length, for MTU checks
};

Emitted parseTcp(std::vector<std::byte> const& frame) {
    Emitted e{};
    if(frame.size() < 14 + 20 + 20) { return e; }
    // The stack also emits ARP and IPv6 neighbour traffic. Without checking the
    // ethertype and the IP protocol those parse as a TCP segment full of zeroes
    // - which is exactly how a "wait until a retransmission appears" loop ends
    // up waiting for something that already happened to be an ARP request.
    if(loadBigEndian<std::uint16_t>(frame, 12) != 0x0800) { return e; }
    if(std::to_integer<std::uint8_t>(frame[14 + 9]) != std::to_underlying(IpProto::tcp)) {
        return e;
    }
    std::size_t const ihl    = (std::to_integer<std::uint8_t>(frame[14]) & 0x0f) * 4UZ;
    auto const        t      = std::span<std::byte const>{frame}.subspan(14 + ihl);
    std::size_t const tcplen = frame.size() - 14 - ihl;
    e.doff                   = (std::to_integer<std::uint8_t>(t[12]) >> 4) * 4UZ;
    if(e.doff < 20 || e.doff > tcplen) { return e; }
    e.found = true;
    e.seq   = loadBigEndian<std::uint32_t>(t, 4);
    e.ack   = loadBigEndian<std::uint32_t>(t, 8);
    e.flags = std::to_integer<std::uint8_t>(t[13]);
    // The acknowledgement number is one of the peer's: as the test counts them (TcpPeerShift.hpp).
    if((e.flags & tcp_flag::ack) != 0) { e.ack -= KvasirTcpTest::peerShift; }
    e.window   = loadBigEndian<std::uint16_t>(t, 14);
    e.payload  = tcplen - e.doff;
    e.totalLen = frame.size() - 14;   // IP header + TCP, i.e. the IP datagram

    for(std::size_t i = 20; i + 1 < e.doff;) {
        auto const kind = std::to_integer<std::uint8_t>(t[i]);
        if(kind == optEol) { break; }
        if(kind == optNop) {
            ++i;
            continue;
        }
        auto const len = std::to_integer<std::uint8_t>(t[i + 1]);
        if(len < 2 || i + len > e.doff) { break; }
        if(kind == optWscale && len == 3) { e.wscale = std::to_integer<std::uint8_t>(t[i + 2]); }
        if(kind == optSackPerm && len == 2) { e.sackPerm = true; }
        if(kind == optTs && len == 10) {
            e.ts    = true;
            e.tsVal = loadBigEndian<std::uint32_t>(t, i + 2);
            e.tsEcr = loadBigEndian<std::uint32_t>(t, i + 6);
        }
        if(kind == optSack && len >= 10) {
            for(std::size_t b = 0; b + 8 <= static_cast<std::size_t>(len) - 2U; b += 8) {
                // What we report as received are the peer's numbers too.
                e.sack.emplace_back(
                  loadBigEndian<std::uint32_t>(t, i + 2 + b) - KvasirTcpTest::peerShift,
                  loadBigEndian<std::uint32_t>(t, i + 6 + b) - KvasirTcpTest::peerShift);
            }
        }
        i += len;
    }
    return e;
}

// The last frame that actually carried a TCP segment.
template<typename Link>
Emitted lastTcp(Link const& link) {
    for(std::size_t i = link.frames.size(); i > 0; --i) {
        auto const e = parseTcp(link.frames[i - 1]);
        if(e.found) { return e; }
    }
    return Emitted{};
}

// How many of the recorded frames are actually TCP segments.
template<typename Link>
std::size_t tcpCount(Link const& link) {
    std::size_t n = 0;
    for(auto const& f : link.frames) {
        if(parseTcp(f).found) { ++n; }
    }
    return n;
}

// Every TCP segment recorded, in order.
template<typename Link>
std::vector<Emitted> tcpSegments(Link const& link) {
    std::vector<Emitted> out{};
    for(auto const& f : link.frames) {
        auto const e = parseTcp(f);
        if(e.found) { out.push_back(e); }
    }
    return out;
}

template<typename Stack>
auto* findConn(Stack&        stack,
               std::uint16_t sport) {
    for(auto& c : stack.tcp.conns) {
        if(c.state != TcpState::closed && c.remotePort == sport) { return &c; }
    }
    return static_cast<decltype(&stack.tcp.conns[0])>(nullptr);
}

// Bring a connection up as a server, with whatever the peer offers.
template<typename Link>
auto* handshake(Link&          link,
                std::uint16_t  sport,
                std::uint32_t  iseq,
                Options const& synOpts) {
    auto& stack = link.stack;
    auto  syn   = segment(sport, iseq, 0, tcp_flag::syn, 8192, synOpts);
    deliver(stack, syn);
    auto const next = NetFuzz::halfOpenAck(stack, sport);
    if(!next) { return findConn(stack, sport); }

    Options ackOpts{};
    ackOpts.ts    = synOpts.ts;
    ackOpts.tsVal = synOpts.tsVal + 1;
    ackOpts.tsEcr = lastTcp(link).tsVal;
    auto ack      = segment(sport, iseq + 1, *next, tcp_flag::ack, 8192, ackOpts);
    deliver(stack, ack);
    return findConn(stack, sport);
}

std::vector<std::byte> pattern(std::size_t  n,
                               std::uint8_t seed = 0) {
    std::vector<std::byte> v(n);
    for(std::size_t i = 0; i < n; ++i) { v[i] = static_cast<std::byte>((i * 31 + seed) & 0xff); }
    return v;
}

// ===========================================================================

// Every check of this suite; main() runs it once for each place the peer's sequence numbers may lie.
void everyCheck() {
    // ================================================== compile-time switches
    std::printf("\n-- feature switches --\n");
    {
        static_assert(FullTraits::tcpTimestamps && FullTraits::tcpSack && FullTraits::tcpPaws
                        && FullTraits::tcpWindowScaling,
                      "the 'full' configuration must have everything on");
        static_assert(!PlainTraits::tcpTimestamps && !PlainTraits::tcpSack && !PlainTraits::tcpPaws
                        && !PlainTraits::tcpWindowScaling,
                      "the 'plain' configuration must have everything off");
        check(true, "the two configurations differ only in the feature switches");

        // PAWS without timestamps is meaningless, and the resolver folds it
        // away rather than leaving a half-enabled path.
        static_assert(!ResolvedTraits<PawsNoTsSizing>::tcpPaws,
                      "PAWS must fold to off without timestamps");
        check(true, "PAWS without timestamps resolves to off, not to a broken half-state");

        // The point of the switches: disabled state costs nothing.
        using FullConn  = TcpConnection<FuzzClock, FullTraits>;
        using PlainConn = TcpConnection<FuzzClock, PlainTraits>;
        check(sizeof(PlainConn) < sizeof(FullConn),
              "a connection with the features off is smaller than one with them on");

        // And the per-segment cost is accounted for where a configuration can
        // be checked against a budget.
        constexpr auto full  = footprint<FullTraits>();
        constexpr auto plain = footprint<PlainTraits>();
        check(full.tcpState > plain.tcpState,
              "footprint() reports the optional state rather than hiding it");
        static_assert(FullTraits::tcpDataOptionBytes == 12 && PlainTraits::tcpDataOptionBytes == 0,
                      "per-segment option overhead is a compile-time constant either way");
    }

    std::printf("\n-- reset completeness --\n");
    {
        // REGRESSION: reset_state() used to zero ~40 fields by hand, and the
        // delayed-ACK fields were forgotten within a week of being added - a
        // recycled slot inherited the previous connection's ACK accounting.
        // The reset is now an aggregate assignment of the protocol-state base,
        // so a field can no longer be missed; this pins the fields the old
        // list forgot, plus one from each group it remembered.
        TcpConnection<FuzzClock, FullTraits> connection{};
        connection.state          = TcpState::established;
        connection.sndUna         = Seq{1000};
        connection.rcvNxt         = Seq{2000};
        connection.mss            = 1400;
        connection.mssFromPeer    = true;
        connection.ackDueAt       = FuzzClock::now() + std::chrono::milliseconds{40};
        connection.unackedBytes   = 2900;
        connection.ackImmediately = true;
        connection.cwnd           = 4380;
        connection.keepalives     = 3;
        connection.portClass      = PortClass::service;

        connection.resetState();

        check(connection.state == TcpState::closed && connection.sndUna.value() == 0
                && connection.rcvNxt.value() == 0,
              "reset returns the sequence spaces and state to idle");
        check(connection.mss == defaultIpv4Mss && !connection.mssFromPeer,
              "reset forgets the negotiated MSS");
        check(!connection.ackDueAt.set() && connection.unackedBytes == 0
                && !connection.ackImmediately,
              "reset clears the delayed-ACK state the hand-written list forgot");
        check(connection.cwnd == 0 && connection.keepalives == 0,
              "reset covers congestion and keepalive state");
        check(connection.portClass == PortClass::service,
              "the slot's role deliberately survives a reset - the pool owns it");
    }

    std::printf("\n-- a slot freed and re-taken within one receive batch --\n");
    {
        // service() resets a closed, released slot once (Tcp::alloc() clears
        // `pristine`), not on every pass. A handshake nobody accepted is freed
        // by toClosed() in the middle of a receive batch, though, and a SYN
        // later in the same batch takes that slot before any service() runs.
        // alloc() must reset it then: the stale RCV.ADV of A's SYN-ACK, 40000
        // above B's RCV.NXT, made B's SYN-ACK offer 65535 instead of the ring.
        FuzzClock::reset();
        RecordingLink<PlainConfig> link{};
        link.stack.host.secret = NetFuzz::testKey(0x5107 + KvasirTcpTest::keySalt);
        (void)link.stack.tcpListen(serverPort);
        link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());
        Options const plain{};

        std::uint32_t const aIss = 0x50000;
        auto                aSyn = segment(40100, aIss, 0, tcp_flag::syn, 8192, plain);
        deliver(link.stack, aSyn);
        auto const aSynAck = lastTcp(link);
        check(NetFuzz::halfOpenAck(link.stack, 40100).has_value() && aSynAck.found,
              "A's SYN is answered, from the listen backlog");
        auto aRst = segment(40100, aIss + 1, 0, tcp_flag::rst, 0, plain);
        deliver(link.stack, aRst);
        check(!NetFuzz::halfOpenAck(link.stack, 40100), "A's RST frees its half-open");

        // B's handshake completes into a slot A's connection left free and
        // unreset (no service() between): it must not inherit A's promise.
        auto a = handshake(link, 40150, aIss + 7, plain);
        check(a == link.stack.tcp.conns.data(), "A's connection is in the first slot");
        auto aEnd = segment(40150, aIss + 8, 0, tcp_flag::rst, 0, plain);
        deliver(link.stack, aEnd);
        check(!link.stack.tcp.conns[0].used && !link.stack.tcp.conns[0].pristine,
              "the slot is free and not yet reset (no service() between)");

        auto bSyn = segment(40200, aIss - 40000, 0, tcp_flag::syn, 8192, plain);
        deliver(link.stack, bSyn);
        auto const bSynAck = lastTcp(link);
        std::printf("    A's SYN-ACK window %u, B's %u\n",
                    static_cast<unsigned>(aSynAck.window),
                    static_cast<unsigned>(bSynAck.window));
        check(bSynAck.found && bSynAck.window == aSynAck.window,
              "B's SYN-ACK offers the ring, not A's stale promise");
        auto bAck = segment(40200,
                            aIss - 40000 + 1,
                            NetFuzz::halfOpenAck(link.stack, 40200).value_or(0),
                            tcp_flag::ack,
                            8192,
                            plain);
        deliver(link.stack, bAck);
        auto const* b = findConn(link.stack, 40200);
        check(b == link.stack.tcp.conns.data(), "B took the slot A left");
        check(b != nullptr && b->rcvAdv == b->rcvNxt + bSynAck.window,
              "and promises what its own SYN-ACK did");

        // And service() then leaves a clean idle slot alone.
        link.stack.tcp.conns[1].pristine = true;
        link.stack.tcp.service(FuzzClock::now());
        check(link.stack.tcp.conns[1].pristine && !link.stack.tcp.conns[1].used,
              "an idle slot stays as it was");
    }

    std::printf("\n-- accept() after a sweep that found nothing --\n");
    {
        // accept() skips its sweep until a handshake completes; a sweep that
        // finds a connection for ANOTHER port must not end the skip.
        FuzzClock::reset();
        RecordingLink<PlainConfig> link{};
        link.stack.host.secret            = NetFuzz::testKey(0xacce + KvasirTcpTest::keySalt);
        constexpr std::uint16_t otherPort = 8081;
        (void)link.stack.tcpListen(serverPort);
        (void)link.stack.tcpListen(otherPort);
        link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());
        auto& tcp = link.stack.tcp;
        check(tcp.accept(serverPort) == nullptr, "nothing to accept before any handshake");

        // A connection to otherPort: segment() addresses serverPort, so move it.
        auto toOther = [](std::vector<std::byte> seg) {
            storeBigEndian<std::uint16_t>(seg, 2, otherPort);
            return seg;
        };
        auto syn = toOther(segment(40300, 0x9000, 0, tcp_flag::syn, 8192, Options{}));
        deliver(link.stack, syn);
        auto const next = NetFuzz::halfOpenAck(link.stack, 40300);
        check(next.has_value(), "a handshake on the other port starts");
        if(next) {
            auto ack = toOther(segment(40300, 0x9001, *next, tcp_flag::ack, 8192, Options{}));
            deliver(link.stack, ack);
        }
        auto* c = findConn(link.stack, 40300);
        check(tcp.accept(serverPort) == nullptr, "a sweep for this port finds nothing");
        check(tcp.accept(otherPort) == c && c != nullptr,
              "and the other port's connection is still handed out");
        check(tcp.accept(otherPort) == nullptr, "once");

        auto* d = handshake(link, 40400, 0xa000, Options{});
        check(d != nullptr && tcp.accept(serverPort) == d,
              "a handshake after an empty sweep is accepted");
    }

    // ================================================== timestamp negotiation
    std::printf("\n-- out of order 3-1-2 with every feature on --\n");
    {
        // A reorder test over the radio failed while the same case under
        // the plain fuzz traits passed: 600 bytes
        // delivered as 3, 1, 2 were parked, drained, and then the echo of
        // them was held by Nagle - tcp_nagle_held climbed - as if something
        // were in flight. Reproduce with SACK + timestamps + window scaling.
        FuzzClock::reset();
        RecordingLink<KeepConfig> link{};
        link.stack.host.secret = NetFuzz::testKey(0x3120 + KvasirTcpTest::keySalt);
        (void)link.stack.tcpListen(serverPort);
        link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());
        // A plain SYN, exactly like the raw suite's ghost handshake: no
        // window scale, no SACK, no timestamps. The keep-packet queue is what
        // this exercises.
        Options const syn{};
        auto*         c = handshake(link, 41231, 0x30000, syn);
        check(c != nullptr && c->state == TcpState::established,
              "established plain over the keep-packet queue");
        Options const       data{};
        auto const          a    = pattern(200, 1);
        auto const          b    = pattern(200, 2);
        auto const          cc   = pattern(200, 3);
        std::uint32_t const base = 0x30001;
        auto                s3   = segment(41231,
                                           base + 400,
                                           c->sndNxt.value(),
                                           tcp_flag::ack | tcp_flag::psh,
                                           8192,
                                           data,
                                           cc);
        deliver(link.stack, s3);
        auto s1
          = segment(41231, base, c->sndNxt.value(), tcp_flag::ack | tcp_flag::psh, 8192, data, a);
        deliver(link.stack, s1);
        auto s2 = segment(41231,
                          base + 200,
                          c->sndNxt.value(),
                          tcp_flag::ack | tcp_flag::psh,
                          8192,
                          data,
                          b);
        deliver(link.stack, s2);
        std::printf("    available %zu\n", c->available());
        check(c->available() == 600, "all 600 bytes deliverable");
        // Echo them, as the service would.
        std::array<std::byte, 600> buf{};
        auto const                 got = c->receive(std::span<std::byte>{buf});
        (void)c->send(std::span<std::byte const>{got});
        link.frames.clear();
        link.stack.tcp.service(FuzzClock::now());
        auto const echoed = lastTcp(link);
        std::printf("    in flight %u, nagle_held %u, echoed payload %zu\n",
                    c->sndNxt - c->sndUna,
                    static_cast<unsigned>(link.stack.host.stats.tcpNagleHeld),
                    echoed.payload);
        check(echoed.found && echoed.payload == 600, "the echo goes out at once");
    }

    std::printf("\n-- timestamps: negotiation --\n");
    {
        FuzzClock::reset();
        RecordingLink<FullConfig> link{};
        link.stack.host.secret = NetFuzz::testKey(0x7301 + KvasirTcpTest::keySalt);
        (void)link.stack.tcpListen(serverPort);
        link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());

        // A peer that offers timestamps gets them back.
        Options syn{};
        syn.ts    = true;
        syn.tsVal = 111000;
        auto s    = segment(40000, 1000, 0, tcp_flag::syn, 8192, syn);
        deliver(link.stack, s);

        auto const synack = lastTcp(link);
        check(synack.found && ((synack.flags & tcp_flag::syn) != 0), "a SYN-ACK was emitted");
        check(synack.ts, "the SYN-ACK carries a timestamp option");
        check(synack.tsEcr == 111000, "echoing the TSval from the peer's SYN");
        check(synack.doff % 4 == 0 && synack.doff <= 60,
              "and its header is a legal length: a multiple of four, at most 60");

        auto ack = segment(40000,
                           1001,
                           NetFuzz::halfOpenAck(link.stack, 40000).value_or(0),
                           tcp_flag::ack,
                           8192);
        deliver(link.stack, ack);
        auto const* c = findConn(link.stack, 40000);
        check(c != nullptr && c->ts.ok, "timestamps are agreed on the connection");
    }
    {
        FuzzClock::reset();
        RecordingLink<FullConfig> link{};
        link.stack.host.secret = NetFuzz::testKey(0x7302 + KvasirTcpTest::keySalt);
        (void)link.stack.tcpListen(serverPort);
        link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());

        // A peer that stays silent must not be sent the option. Offering it
        // unilaterally would put 12 bytes on every segment for nothing.
        auto s = segment(40001, 2000, 0, tcp_flag::syn, 8192, Options{});
        deliver(link.stack, s);

        auto const synack = lastTcp(link);
        check(!synack.ts, "no timestamp option is offered to a peer that did not ask");
        auto ack = segment(40001,
                           2001,
                           NetFuzz::halfOpenAck(link.stack, 40001).value_or(0),
                           tcp_flag::ack,
                           8192);
        deliver(link.stack, ack);
        auto* c = findConn(link.stack, 40001);
        check(c != nullptr && !c->ts.ok, "and the connection runs without them");

        if(c != nullptr) {
            (void)c->send(std::span<std::byte const>{pattern(100)});
            link.clear();
            link.tick(std::chrono::milliseconds{10});
            auto const data = lastTcp(link);
            check(data.found && !data.ts, "nor do its data segments carry one");
            check(data.doff == 20, "whose headers stay at the bare 20 bytes");
        }
    }

    // ================================================== timestamps on the wire
    std::printf("\n-- timestamps: what goes on the wire --\n");
    {
        FuzzClock::reset();
        RecordingLink<FullConfig> link{};
        link.stack.host.secret = NetFuzz::testKey(0x7303 + KvasirTcpTest::keySalt);
        (void)link.stack.tcpListen(serverPort);
        link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());

        Options syn{};
        syn.ts    = true;
        syn.tsVal = 500000;
        auto* c   = handshake(link, 40010, 3000, syn);
        check(c != nullptr && c->established(), "a timestamped connection is established");

        if(c != nullptr) {
            // Every data segment carries the option, and the echo is the most
            // recent acceptable TSval from the peer.
            (void)c->send(std::span<std::byte const>{pattern(200, 5)});
            link.clear();
            link.tick(std::chrono::milliseconds{10});
            auto const d = lastTcp(link);
            check(d.found && d.ts, "a data segment carries a timestamp option");
            check(d.tsEcr == 500001, "echoing the peer's newest acceptable TSval");
            check(d.doff == 32, "the header is 32 bytes: 20 plus NOP NOP and the option");

            // RFC 7323 section 5.4: the value on the wire must not be the raw
            // uptime clock, which is exactly what `nmap -O` reads to report how
            // long a device has been running.
            auto const raw
              = static_cast<std::uint32_t>(std::chrono::duration_cast<std::chrono::milliseconds>(
                                             FuzzClock::now().time_since_epoch())
                                             .count());
            check(d.tsVal != raw, "our TSval is offset, so it does not publish uptime");
        }
    }
    {
        // Two connections must not share an offset, or one reveals the other.
        FuzzClock::reset();
        RecordingLink<FullConfig> link{};
        link.stack.host.secret = NetFuzz::testKey(0x7304 + KvasirTcpTest::keySalt);
        (void)link.stack.tcpListen(serverPort);
        link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());

        Options syn{};
        syn.ts          = true;
        syn.tsVal       = 900;
        auto const* a   = handshake(link, 40020, 4000, syn);
        auto        tsA = lastTcp(link).tsVal;
        auto const* b   = handshake(link, 40021, 5000, syn);
        auto        tsB = lastTcp(link).tsVal;
        check(a != nullptr && b != nullptr, "two connections are up");
        check(tsA != tsB, "each connection has its own timestamp offset");
    }

    // ======================================== timestamps: RTT through loss
    std::printf("\n-- timestamps: round-trip measurement --\n");
    {
        // The reason to carry the option at all. Karn's algorithm must discard
        // any sample that spans a retransmission, so without timestamps the
        // estimator is blind for exactly as long as the path is losing - the
        // moment a good RTO matters most.
        FuzzClock::reset();
        RecordingLink<FullConfig> link{};
        link.stack.host.secret = NetFuzz::testKey(0x7305 + KvasirTcpTest::keySalt);
        (void)link.stack.tcpListen(serverPort);
        link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());

        Options syn{};
        syn.ts    = true;
        syn.tsVal = 10000;
        auto* c   = handshake(link, 40030, 6000, syn);
        check(c != nullptr, "connection up");

        if(c != nullptr) {
            auto const data = pattern(400, 7);
            (void)c->send(std::span<std::byte const>{data});
            link.clear();
            link.tick(std::chrono::milliseconds{1});
            auto const sent = lastTcp(link);
            check(sent.found && sent.payload > 0, "a data segment went out");

            // Let it time out, so the segment is retransmitted and Karn's
            // algorithm would refuse to measure anything from the ACK.
            for(int i = 0; i < 40 && tcpCount(link) < 2; ++i) {
                link.tick(std::chrono::milliseconds{100});
            }
            check(tcpCount(link) >= 2, "the segment was retransmitted after a timeout");
            auto const retx = lastTcp(link);
            check(retx.payload == sent.payload && retx.seq == sent.seq,
                  "the retransmission carries the same bytes at the same sequence");
            check(!c->rttTiming, "Karn's sampler has given up on this segment");

            auto const before = link.stack.host.stats.tcpTimestampRttSamples;

            // The peer acknowledges, echoing the RETRANSMISSION's timestamp.
            // Karn cannot use this; the echo says exactly which copy it was.
            FuzzClock::advance(std::chrono::milliseconds{20});
            Options ack{};
            ack.ts    = true;
            ack.tsVal = 10500;
            ack.tsEcr = retx.tsVal;
            auto a    = segment(40030,
                                6001,
                                (c->sndUna + static_cast<std::uint32_t>(data.size())).value(),
                                tcp_flag::ack,
                                8192,
                                ack);
            deliver(link.stack, a);

            check(link.stack.host.stats.tcpTimestampRttSamples > before,
                  "a round trip is measured across a retransmission, which Karn cannot do");
            check(c->rtt.smoothed() > Millis32{0},
                  "and the estimator has a smoothed value from it");
        }
    }
    {
        // A hostile or broken echo must not reach the estimator. Driving the
        // RTO to its ceiling is a cheap way to make every retransmission slow.
        FuzzClock::reset();
        RecordingLink<FullConfig> link{};
        link.stack.host.secret = NetFuzz::testKey(0x7306 + KvasirTcpTest::keySalt);
        (void)link.stack.tcpListen(serverPort);
        link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());

        Options syn{};
        syn.ts    = true;
        syn.tsVal = 20000;
        auto* c   = handshake(link, 40040, 7000, syn);
        check(c != nullptr, "connection up");

        if(c != nullptr) {
            auto const data = pattern(100, 9);
            (void)c->send(std::span<std::byte const>{data});
            link.tick(std::chrono::milliseconds{5});
            auto const sent = lastTcp(link);

            auto const before = link.stack.host.stats.tcpTimestampRttSamples;

            // An echo from the future.
            Options bad{};
            bad.ts    = true;
            bad.tsVal = 20500;
            bad.tsEcr = sent.tsVal + 1'000'000;
            auto b1   = segment(40040, 7001, (c->sndUna + 1).value(), tcp_flag::ack, 8192, bad);
            deliver(link.stack, b1);
            check(link.stack.host.stats.tcpTimestampRttSamples == before,
                  "an echo from the future is not treated as a measurement");

            // An echo far older than any plausible round trip.
            bad.tsVal = 20600;
            bad.tsEcr = sent.tsVal - 5'000'000;
            auto b2   = segment(40040, 7001, (c->sndUna + 2).value(), tcp_flag::ack, 8192, bad);
            deliver(link.stack, b2);
            check(link.stack.host.stats.tcpTimestampRttSamples == before,
                  "nor is an echo older than the RTO ceiling");
            check(c->rtt.smoothed() == Millis32{0} || c->rtt.smoothed() < FullTraits::tcpRtoMax,
                  "so the retransmission timeout is not driven to its maximum");
        }
    }

    // ======================================================= timestamps: PAWS
    std::printf("\n-- timestamps: PAWS --\n");
    {
        FuzzClock::reset();
        RecordingLink<FullConfig> link{};
        link.stack.host.secret = NetFuzz::testKey(0x7307 + KvasirTcpTest::keySalt);
        (void)link.stack.tcpListen(serverPort);
        link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());

        Options syn{};
        syn.ts        = true;
        syn.tsVal     = 30000;
        auto const* c = handshake(link, 40050, 8000, syn);
        check(c != nullptr, "connection up");

        if(c != nullptr) {
            auto const payload = pattern(50, 11);

            // A segment with a current timestamp is accepted.
            Options good{};
            good.ts    = true;
            good.tsVal = 30100;
            auto g     = segment(40050,
                                 8001,
                                 c->sndNxt.value(),
                                 tcp_flag::ack | tcp_flag::psh,
                                 8192,
                                 good,
                                 std::span<std::byte const>{payload});
            deliver(link.stack, g);
            check(c->available() == payload.size(), "a segment with a fresh timestamp is accepted");
            check(c->ts.recent.value() == 30100, "and advances TS.Recent");

            // The same shape of segment, but with a timestamp from before what
            // we last accepted, cannot belong to this incarnation.
            auto const droppedBefore = link.stack.host.stats.tcpPawsDropped;
            Options    old{};
            old.ts    = true;
            old.tsVal = 29000;
            auto o    = segment(40050,
                                8001 + static_cast<std::uint32_t>(payload.size()),
                                c->sndNxt.value(),
                                tcp_flag::ack | tcp_flag::psh,
                                8192,
                                old,
                                std::span<std::byte const>{payload});
            deliver(link.stack, o);
            check(link.stack.host.stats.tcpPawsDropped == droppedBefore + 1,
                  "a segment whose timestamp went backwards is rejected by PAWS");
            check(c->available() == payload.size(), "and none of its data reaches the application");
            check(c->ts.recent.value() == 30100, "TS.Recent is unmoved by the rejected segment");

            // RFC 7323 section 5.5 is explicit that a RST is never discarded on
            // timestamp grounds - a peer whose clock is confused must still be
            // able to tear the connection down.
            Options rstOpt{};
            rstOpt.ts    = true;
            rstOpt.tsVal = 1000;   // ancient
            auto r       = segment(40050,
                                   KvasirTcpTest::asPeerCounts(c->rcvNxt),
                                   c->sndNxt.value(),
                                   tcp_flag::rst,
                                   8192,
                                   rstOpt);
            deliver(link.stack, r);
            check(c->state == TcpState::closed || c->aborted(),
                  "a RST is honoured whatever its timestamp says");
        }
    }
    {
        // RFC 7323 section 5.5: a peer's timestamp clock may tick every
        // millisecond, and then wraps its sign bit in 24.8 days. On a connection
        // idle that long TS.Recent is "too old", every new segment looks older
        // than it, and PAWS would refuse them all - the connection freezes. So
        // TS.Recent is invalid after more than 24 days without a segment, and
        // "the segment is accepted, regardless of the failure of the timestamp
        // check, and rule R3 updates TS.Recent with the TSval from the new
        // segment".
        FuzzClock::reset();
        RecordingLink<FullConfig> link{};
        link.stack.host.secret = NetFuzz::testKey(0x7309 + KvasirTcpTest::keySalt);
        (void)link.stack.tcpListen(serverPort);
        link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());

        Options syn{};
        syn.ts        = true;
        syn.tsVal     = 50000;
        auto const* c = handshake(link, 40065, 10000, syn);
        check(c != nullptr, "connection up");

        if(c != nullptr) {
            auto const payload = pattern(30, 17);
            auto       seq     = std::uint32_t{10001};
            auto const send    = [&](std::uint32_t tsVal) {
                Options stamped{};
                stamped.ts    = true;
                stamped.tsVal = tsVal;
                auto s        = segment(40065,
                                        seq,
                                        c->sndNxt.value(),
                                        tcp_flag::ack | tcp_flag::psh,
                                        8192,
                                        stamped,
                                        std::span<std::byte const>{payload});
                deliver(link.stack, s);
            };
            send(50100);
            seq += static_cast<std::uint32_t>(payload.size());
            check(c->available() == payload.size() && c->ts.recent.value() == 50100,
                  "a segment sets TS.Recent");

            // The peer's clock past its sign bit: newer to the peer, older by
            // the 32-bit comparison PAWS makes.
            std::uint32_t const wrapped = 50100U + 0x8000'0000U + 1000U;

            // Exactly 24 days is not "more than 24 days": still refused.
            FuzzClock::advance(std::chrono::days{24});
            auto const droppedBefore = link.stack.host.stats.tcpPawsDropped;
            send(wrapped);
            check(link.stack.host.stats.tcpPawsDropped == droppedBefore + 1,
                  "after 24 days idle an older timestamp is still refused by PAWS");
            check(c->available() == payload.size(), "and its data is not taken");

            // That segment was heard; 25 days more without one.
            FuzzClock::advance(std::chrono::days{25});
            send(wrapped + 1000U);
            check(link.stack.host.stats.tcpPawsDropped == droppedBefore + 1,
                  "after 25 days idle TS.Recent is invalid: the segment is not refused");
            check(c->available() == 2 * payload.size(), "its data is taken");
            check(c->ts.recent.value() == wrapped + 1000U, "and TS.Recent is the segment's TSval");

            // And PAWS judges by the new value from here on.
            seq += static_cast<std::uint32_t>(payload.size());
            send(wrapped);
            check(link.stack.host.stats.tcpPawsDropped == droppedBefore + 2,
                  "a segment older than the new TS.Recent is refused again");
        }
    }
    {
        // RFC 7323 section 4.3: TS.Recent may only advance for a segment at or
        // below what we have already acknowledged. A segment from ahead of the
        // stream setting it would make us echo a value measuring nothing - and
        // would hand a peer a way to poison our own PAWS threshold.
        FuzzClock::reset();
        RecordingLink<FullConfig> link{};
        link.stack.host.secret = NetFuzz::testKey(0x7308 + KvasirTcpTest::keySalt);
        (void)link.stack.tcpListen(serverPort);
        link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());

        Options syn{};
        syn.ts        = true;
        syn.tsVal     = 40000;
        auto const* c = handshake(link, 40060, 9000, syn);
        check(c != nullptr, "connection up");

        if(c != nullptr) {
            auto const recentBefore = c->ts.recent;
            auto const payload      = pattern(40, 13);

            // Well ahead of rcv_nxt: this lands out of order.
            Options ahead{};
            ahead.ts    = true;
            ahead.tsVal = 41000;
            auto a      = segment(40060,
                                  9001 + 800,
                                  c->sndNxt.value(),
                                  tcp_flag::ack | tcp_flag::psh,
                                  8192,
                                  ahead,
                                  std::span<std::byte const>{payload});
            deliver(link.stack, a);
            check(c->ts.recent == recentBefore,
                  "a segment beyond what we have acknowledged does not advance TS.Recent");
        }
    }
    {
        // RFC 7323 section 5.3: R2, "If the segment is outside the window, reject it", comes before R3 records
        // its timestamp. SEG.SEQ =< Last.ACK.sent alone is a comparison modulo 2^32, which a segment 2^30 behind
        // RCV.NXT passes as well: a sender who knew the four-tuple and nothing else set TS.Recent to a TSval 2^30
        // ahead of the peer's clock, and PAWS dropped the peer's next real segment as old. Recorded is a segment that
        // reaches Last.ACK.sent - SEG.SEQ =< Last.ACK.sent =< SEG.SEQ + SEG.LEN, Linux's rcv_wup form - or a repeat
        // that starts at most one segment behind it (appendix H (f)(1); the block after this one).
        FuzzClock::reset();
        RecordingLink<FullConfig> link{};
        link.stack.host.secret = NetFuzz::testKey(0x730a + KvasirTcpTest::keySalt);
        (void)link.stack.tcpListen(serverPort);
        link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());

        Options syn{};
        syn.ts        = true;
        syn.tsVal     = 60000;
        auto const* c = handshake(link, 40061, 12000, syn);
        check(c != nullptr && c->ts.recent.value() == 60001,
              "connection up, TS.Recent from the third leg of the handshake");

        if(c != nullptr) {
            auto const stamped = [](std::uint32_t tsVal) {
                Options o{};
                o.ts    = true;
                o.tsVal = tsVal;
                return o;
            };
            auto const          payload  = pattern(40, 19);
            std::uint32_t const behind   = 12001U - 0x4000'0000U;
            auto                blindAck = segment(40061,
                                                   behind,
                                                   c->sndNxt.value(),
                                                   tcp_flag::ack,
                                                   8192,
                                                   stamped(60001U + 0x4000'0000U));
            deliver(link.stack, blindAck);
            check(c->ts.recent.value() == 60001,
                  "a pure ACK 2^30 behind RCV.NXT does not set TS.Recent");
            auto blindData = segment(40061,
                                     behind,
                                     c->sndNxt.value(),
                                     tcp_flag::ack | tcp_flag::psh,
                                     8192,
                                     stamped(60001U + 0x4000'0000U),
                                     std::span<std::byte const>{payload});
            deliver(link.stack, blindData);
            check(c->ts.recent.value() == 60001, "nor does data 2^30 behind it");

            auto const dropped = link.stack.host.stats.tcpPawsDropped;
            auto       real    = segment(40061,
                                         12001,
                                         c->sndNxt.value(),
                                         tcp_flag::ack | tcp_flag::psh,
                                         8192,
                                         stamped(60100),
                                         std::span<std::byte const>{payload});
            deliver(link.stack, real);
            check(link.stack.host.stats.tcpPawsDropped == dropped
                    && c->available() == payload.size(),
                  "the peer's next real segment is taken, not dropped by PAWS");
            check(c->ts.recent.value() == 60100, "and its timestamp is TS.Recent");

            // Acknowledged (the delayed ACK runs out): Last.ACK.sent is 12041.
            link.tick(std::chrono::milliseconds{100});
            auto pureAck
              = segment(40061, 12041, c->sndNxt.value(), tcp_flag::ack, 8192, stamped(60200));
            deliver(link.stack, pureAck);
            check(c->ts.recent.value() == 60200, "a pure ACK at Last.ACK.sent sets TS.Recent");

            // A retransmission that reaches over Last.ACK.sent: 12031-12051, ten octets old and ten new.
            auto overlap = segment(40061,
                                   12031,
                                   c->sndNxt.value(),
                                   tcp_flag::ack | tcp_flag::psh,
                                   8192,
                                   stamped(60300),
                                   std::span<std::byte const>{payload}.first(20));
            deliver(link.stack, overlap);
            check(c->available() == payload.size() + 10 && c->ts.recent.value() == 60300,
                  "a segment from behind Last.ACK.sent that reaches over it sets TS.Recent");

            // Acknowledged: Last.ACK.sent is 12051. Data wholly behind it is a duplicate, outside the window - a
            // repeat fifty octets behind Last.ACK.sent, within a segment of it.
            link.tick(std::chrono::milliseconds{100});
            auto duplicate = segment(40061,
                                     12001,
                                     c->sndNxt.value(),
                                     tcp_flag::ack | tcp_flag::psh,
                                     8192,
                                     stamped(60400),
                                     std::span<std::byte const>{payload});
            deliver(link.stack, duplicate);
            check(
              c->ts.recent.value() == 60400 && c->available() == payload.size() + 10,
              "a repeat wholly behind Last.ACK.sent, within a segment of it, sets TS.Recent; its "
              "octets are not taken twice");
        }
    }
    {
        // RFC 7323 section 4.3 rule (2) and appendix H (f)(1): a repeat the peer sends because our acknowledgement of
        // the original was lost records its TSval, and the acknowledgement it draws echoes the repeat - also a repeat
        // cut shorter than the original, which ends behind Last.ACK.sent and is refused (Tcp::recordRepeat). A peer
        // whose black-hole detection halved its segments after three timeouts sends the first half of the one it
        // lost; answered with the original's TSval, it measured a round trip as long as all its retransmission
        // timeouts together, and a first sample like that made its RTO three times as long (RFC 6298 (2.2)): its
        // FIN, lost twice, came after our FIN-WAIT-2 had given up. Recorded only where a segment that reaches
        // Last.ACK.sent records already: at most one segment (the MSS our SYN offered) behind it, with the ACK bit
        // and an acceptable acknowledgement (RFC 5961 section 5.2), carrying octets, its TSval not older than
        // TS.Recent - which PAWS asks before, where there is PAWS (R1), and R3 itself where there is none.
        auto const repeats = [&]<typename Cfg>(char const* what) {
            std::printf("  %s:\n", what);
            FuzzClock::reset();
            RecordingLink<Cfg> link{};
            link.stack.host.secret = NetFuzz::testKey(0x7311 + KvasirTcpTest::keySalt);
            (void)link.stack.tcpListen(serverPort);
            link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());

            Options syn{};
            syn.ts        = true;
            syn.tsVal     = 90000;
            auto const* c = handshake(link, 40068, 19000, syn);
            check(c != nullptr, "connection up");
            if(c == nullptr) { return; }

            auto const stamped = [](std::uint32_t tsVal) {
                Options o{};
                o.ts    = true;
                o.tsVal = tsVal;
                return o;
            };
            auto const whole = pattern(1000, 43);
            auto const piece = std::span<std::byte const>{whole}.first(100);
            auto const sent  = [&](std::uint32_t              seq,
                                   std::uint32_t              tsVal,
                                   std::span<std::byte const> data,
                                   std::uint8_t flags = tcp_flag::ack | tcp_flag::psh) {
                return segment(40068, seq, c->sndNxt.value(), flags, 8192, stamped(tsVal), data);
            };
            auto first = sent(19001, 90100, whole);
            deliver(link.stack, first);
            auto second = sent(20001, 90110, whole);
            deliver(link.stack, second);
            link.tick(std::chrono::milliseconds{300});
            auto const acknowledged = lastTcp(link);
            auto const recent       = c->ts.recent.value();
            check(
              c->available() == 2 * whole.size() && acknowledged.found && acknowledged.ack == 21001
                && acknowledged.tsEcr == recent,
              "precondition: two thousand octets in and acknowledged - Last.ACK.sent 21001 - an "
              "acknowledgement the peer never hears");

            // Three seconds of timeouts later, the first half of the second segment again.
            link.tick(std::chrono::seconds{3});
            link.clear();
            auto repeat = sent(20001, 93110, std::span<std::byte const>{whole}.first(500));
            deliver(link.stack, repeat);
            auto const answer = lastTcp(link);
            check(
              c->ts.recent.value() == 93110 && c->available() == 2 * whole.size(),
              "a repeat cut short, behind Last.ACK.sent: its TSval recorded, its octets not taken "
              "twice");
            check(answer.found && answer.ack == 21001 && answer.tsEcr == 93110,
                  "the acknowledgement it draws at once echoes the repeat, not the original");

            // Where a segment that reaches Last.ACK.sent does not record, a repeat does not either.
            std::uint32_t const band = Cfg::Traits::tcpMss;
            auto                past = sent(21001 - band - 1, 93200, piece);
            deliver(link.stack, past);
            check(c->ts.recent.value() == 93110,
                  "a repeat that starts more than a segment behind Last.ACK.sent records nothing");
            auto older = sent(20001, 93100, piece);
            deliver(link.stack, older);
            check(c->ts.recent.value() == 93110, "nor one older than TS.Recent");
            auto bare = sent(20001, 93300, piece, tcp_flag::psh);
            deliver(link.stack, bare);
            check(c->ts.recent.value() == 93110, "nor one without the ACK bit");
            auto blind = segment(40068,
                                 20001,
                                 c->sndNxt.value() + 0x4000'0000U,
                                 tcp_flag::ack | tcp_flag::psh,
                                 8192,
                                 stamped(93400),
                                 piece);
            deliver(link.stack, blind);
            check(c->ts.recent.value() == 93110,
                  "nor one whose acknowledgement nobody sent (RFC 5961 section 5.2)");
            auto empty = sent(20001, 93500, {}, tcp_flag::ack);
            deliver(link.stack, empty);
            check(c->ts.recent.value() == 93110, "nor an acknowledgement alone from behind it");
            auto edge = sent(21001 - band, 93600, piece);
            deliver(link.stack, edge);
            check(c->ts.recent.value() == 93600,
                  "one that starts a segment behind Last.ACK.sent records its TSval");

            // The band is measured from Last.ACK.sent, not from RCV.NXT: while our acknowledgement of newer octets
            // is delayed, a repeat cut short records as a whole repeat that reaches Last.ACK.sent does, and the
            // acknowledgement it draws - of the newer octets too - echoes it (rule (2): SEG.SEQ <= Last.ACK.sent).
            auto third = sent(21001, 93700, whole);
            deliver(link.stack, third);
            check(
              KvasirTcpTest::asPeerCounts(c->rcvWup) == 21001
                && KvasirTcpTest::asPeerCounts(c->rcvNxt) == 22001 && c->ts.recent.value() == 93700
                && band >= whole.size() && band < 2 * whole.size(),
              "precondition: a thousand octets more, their acknowledgement delayed - Last.ACK.sent "
              "21001, RCV.NXT 22001, and 20001 within a segment of the one, not of the other");
            link.clear();
            auto delayed = sent(20001, 93800, std::span<std::byte const>{whole}.first(500));
            deliver(link.stack, delayed);
            auto const delayedAnswer = lastTcp(link);
            check(c->ts.recent.value() == 93800 && c->available() == 3 * whole.size(),
                  "a repeat cut short while an acknowledgement is delayed: its TSval recorded, its "
                  "octets not taken twice");
            check(delayedAnswer.found && delayedAnswer.ack == 22001 && delayedAnswer.tsEcr == 93800,
                  "the acknowledgement it draws covers the delayed octets and echoes the repeat");
        };
        repeats.template operator()<FullConfig>("with PAWS");
        repeats.template operator()<TsNoPawsConfig>("timestamps without PAWS");
    }
    {
        // A SYN repeated to a handshake in the backlog with a TSval older than the first SYN's: PAWS refuses it -
        // an ACK, not the SYN-ACK (Tcp::olderThanTheSyn, as Linux's tcp_check_req asks tcp_paws_reject) - only where
        // PAWS is on. With timestamps but `paws` off it is the peer's SYN repeated, as a connection's segments are
        // not judged by PAWS there either (pawsReject).
        auto const olderSyn = [&]<typename Cfg>(char const* what, bool paws) {
            std::printf("  a SYN repeated to a handshake with an older TSval, %s:\n", what);
            FuzzClock::reset();
            RecordingLink<Cfg> link{};
            link.stack.host.secret = NetFuzz::testKey(0x7315 + KvasirTcpTest::keySalt);
            (void)link.stack.tcpListen(serverPort);
            link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());
            Options first{};
            first.ts    = true;
            first.tsVal = 70000;
            auto syn    = segment(40071, 31000, 0, tcp_flag::syn, 8192, first);
            deliver(link.stack, syn);
            check(lastTcp(link).flags == (tcp_flag::syn | tcp_flag::ack) && lastTcp(link).ts,
                  "precondition: a handshake that agreed timestamps");
            link.tick(std::chrono::milliseconds{600});
            link.clear();
            auto const& stats   = link.stack.host.stats;
            auto const  dropped = stats.tcpPawsDropped;
            auto const  again   = stats.tcpSynAcksRepeated;
            Options     older   = first;
            older.tsVal         = 69999;
            auto repeat         = segment(40071, 31000, 0, tcp_flag::syn, 8192, older);
            deliver(link.stack, repeat);
            auto const answer = lastTcp(link);
            if(paws) {
                check(tcpCount(link) == 1 && answer.flags == tcp_flag::ack && answer.ack == 31001
                        && answer.tsEcr == 70000 && stats.tcpPawsDropped == dropped + 1
                        && stats.tcpSynAcksRepeated == again,
                      "refused by PAWS: an ACK echoing the first SYN's TSval, counted");
            } else {
                check(tcpCount(link) == 1 && answer.flags == (tcp_flag::syn | tcp_flag::ack)
                        && answer.ack == 31001 && stats.tcpPawsDropped == dropped
                        && stats.tcpSynAcksRepeated == again + 1,
                      "not judged by PAWS: the SYN-ACK again");
            }
        };
        olderSyn.template operator()<FullConfig>("with PAWS", true);
        olderSyn.template operator()<TsNoPawsConfig>("timestamps without PAWS", false);
    }
    {
        // The third step of such a handshake with a TSval older than the SYN's: refused by PAWS where PAWS is on -
        // an ACK, and no connection (Tcp::processHalfOpen judges every segment to a handshake, as Linux's
        // tcp_check_req does) - and with timestamps but `paws` off the step that completes the handshake.
        // Only a TS.Recent of exactly 0 judges nothing: one of 1 does.
        auto const olderThird =
          [&]<typename Cfg>(char const* what, bool paws, std::uint32_t synTsVal) {
              std::printf("  the third step to a handshake with an older TSval than %u, %s:\n",
                          static_cast<unsigned>(synTsVal),
                          what);
              FuzzClock::reset();
              RecordingLink<Cfg> link{};
              link.stack.host.secret = NetFuzz::testKey(0x7316 + KvasirTcpTest::keySalt);
              (void)link.stack.tcpListen(serverPort);
              link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());
              Options first{};
              first.ts    = true;
              first.tsVal = synTsVal;
              auto syn    = segment(40072, 31000, 0, tcp_flag::syn, 8192, first);
              deliver(link.stack, syn);
              auto const next = NetFuzz::halfOpenAck(link.stack, 40072);
              check(next.has_value() && lastTcp(link).ts,
                    "precondition: a handshake that agreed timestamps");
              if(!next) { return; }
              link.tick(std::chrono::milliseconds{600});
              link.clear();
              auto const& stats   = link.stack.host.stats;
              auto const  dropped = stats.tcpPawsDropped;
              Options     older   = first;
              older.tsVal         = synTsVal - 1U;
              older.tsEcr         = 0;
              auto third          = segment(40072, 31001, *next, tcp_flag::ack, 8192, older);
              deliver(link.stack, third);
              auto const* c = findConn(link.stack, 40072);
              if(paws) {
                  auto const answer = lastTcp(link);
                  check(c == nullptr && tcpCount(link) == 1 && answer.flags == tcp_flag::ack
                          && answer.ack == 31001 && answer.tsEcr == synTsVal
                          && stats.tcpPawsDropped == dropped + 1,
                        "refused by PAWS: no connection, an ACK echoing the SYN's TSval, counted");
              } else {
                  check(c != nullptr && c->state == TcpState::established
                          && stats.tcpPawsDropped == dropped,
                        "not judged by PAWS: established");
              }
          };
        olderThird.template operator()<FullConfig>("with PAWS", true, 70000);
        olderThird.template operator()<FullConfig>("with PAWS", true, 1);
        olderThird.template operator()<TsNoPawsConfig>("timestamps without PAWS", false, 70000);
    }
    {
        // A peer whose SYN says TSval 0 and whose clock is past 2^31 in all that follows: Linux's tcp_paws_check takes
        // such a segment, TS.Recent being 0 ("Some OSes send SYN and SYNACK messages with tsval=0 tsecr=0, then
        // following tcp messages have valid values. Ignore 0 value, or else 'negative' tsval might forbid us to
        // accept their packets"), and the connection's TS.Recent is the third step's TSval (tcp_check_req writes it to
        // the request, tcp_create_openreq_child reads it there). From then on it is judged by that. With PAWS off
        // TS.Recent still has to be the third step's: it is what our acknowledgements echo.
        auto const zeroSyn
          = [&]<typename Cfg>(char const* what, std::uint32_t tsVal, bool withData) {
                std::printf("  a SYN with TSval 0, then %08x%s, %s:\n",
                            tsVal,
                            withData ? " on data" : "",
                            what);
                FuzzClock::reset();
                RecordingLink<Cfg> link{};
                link.stack.host.secret = NetFuzz::testKey(0x7317 + KvasirTcpTest::keySalt);
                (void)link.stack.tcpListen(serverPort);
                link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());
                Options stamped{};
                stamped.ts = true;
                auto syn   = segment(40073, 31000, 0, tcp_flag::syn, 8192, stamped);
                deliver(link.stack, syn);
                auto const next = NetFuzz::halfOpenAck(link.stack, 40073);
                check(next.has_value() && lastTcp(link).ts,
                      "precondition: a handshake that agreed timestamps");
                if(!next) { return; }
                auto const& stats   = link.stack.host.stats;
                auto const  dropped = stats.tcpPawsDropped;
                auto const  octets  = pattern(100, 61);
                auto const  piece   = std::span<std::byte const>{octets};
                stamped.tsVal       = tsVal;
                auto third          = segment(40073,
                                              31001,
                                              *next,
                                              tcp_flag::ack,
                                              8192,
                                              stamped,
                                              withData ? piece : piece.first(0));
                deliver(link.stack, third);
                auto const* c = findConn(link.stack, 40073);
                check(c != nullptr && c->state == TcpState::established
                        && stats.tcpPawsDropped == dropped,
                      "the third step is taken: established");
                if(c == nullptr) { return; }
                check(c->ts.haveRecent && c->ts.recent.value() == tsVal,
                      "and TS.Recent is its TSval, not the SYN's 0");
                std::size_t const had = withData ? octets.size() : 0;
                check(c->available() == had, "what it carried is taken");
                auto const send = [&](std::uint32_t stamp) {
                    Options o = stamped;
                    o.tsVal   = stamp;
                    link.clear();
                    auto data = segment(40073,
                                        KvasirTcpTest::asPeerCounts(c->rcvNxt),
                                        *next,
                                        tcp_flag::ack | tcp_flag::psh,
                                        8192,
                                        o,
                                        piece);
                    deliver(link.stack, data);
                    link.tick(std::chrono::milliseconds{300});
                };
                if constexpr(Cfg::Traits::tcpPaws) {
                    send(tsVal - 1U);
                    check(c->available() == had && stats.tcpPawsDropped == dropped + 1,
                          "data one tick older than the third step: refused by PAWS");
                }
                send(tsVal + 5U);
                check(c->available() == had + octets.size() && c->ts.recent.value() == tsVal + 5U
                        && lastTcp(link).found && lastTcp(link).tsEcr == tsVal + 5U,
                      "data five ticks newer: taken, and its TSval echoed");
            };
        zeroSyn.template operator()<FullConfig>("with PAWS", 0xffff'fff0U, false);
        zeroSyn.template operator()<FullConfig>("with PAWS", 0x8000'0001U, false);
        zeroSyn.template operator()<FullConfig>("with PAWS", 0xffff'fff0U, true);
        zeroSyn.template operator()<TsNoPawsConfig>("timestamps without PAWS", 0xffff'fff0U, false);
    }
    {
        // Not from a third step ahead of RCV.NXT - the peer's first octets lost, its second segment completes the
        // handshake: RFC 7323 section 4.3 (2) records from a segment at or before Last.ACK.sent only, and tcp_check_req
        // writes the request's ts_recent only "!after(TCP_SKB_CB(skb)->seq, tcp_rsk(req)->rcv_nxt)". TS.Recent stays
        // the SYN's, 0 or not, and the first octets, stamped before that segment, are taken.
        for(std::uint32_t const synSaid : {0U, 5000U}) {
            std::printf("  a SYN with TSval %u, then a third step ahead of RCV.NXT:\n", synSaid);
            FuzzClock::reset();
            RecordingLink<FullConfig> link{};
            link.stack.host.secret = NetFuzz::testKey(0x731A + KvasirTcpTest::keySalt);
            (void)link.stack.tcpListen(serverPort);
            link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());
            Options stamped{};
            stamped.ts    = true;
            stamped.tsVal = synSaid;
            auto syn      = segment(40076, 34000, 0, tcp_flag::syn, 8192, stamped);
            deliver(link.stack, syn);
            auto const next = NetFuzz::halfOpenAck(link.stack, 40076);
            check(next.has_value(), "precondition: a handshake");
            if(!next) { continue; }
            auto const octets = pattern(100, 73);
            auto const from   = [&](std::uint32_t seq, std::uint32_t tsVal) {
                stamped.tsVal = tsVal;
                auto s        = segment(40076,
                                        seq,
                                        *next,
                                        tcp_flag::ack | tcp_flag::psh,
                                        8192,
                                        stamped,
                                        octets);
                deliver(link.stack, s);
            };
            std::uint32_t const clock = synSaid == 0 ? 0xffff'ff00U : 6000U;
            from(34101, clock + 5U);
            auto const* c = findConn(link.stack, 40076);
            check(c != nullptr && c->state == TcpState::established && c->available() == 0
                    && c->ts.recent.value() == synSaid,
                  "established, TS.Recent still the SYN's TSval");
            if(c == nullptr) { continue; }
            from(34001, clock);
            check(c->available() == 2 * octets.size() && c->ts.recent.value() == clock
                    && link.stack.host.stats.tcpPawsDropped == 0,
                  "the octets before it, stamped earlier: taken, and TS.Recent is theirs");
        }
    }
    {
        // The other way round, the SYN-ACK to our SYN says TSval 0 ("SYN and SYNACK messages with tsval=0"): the
        // peer's data behind it is taken, whatever its clock, and sets TS.Recent.
        std::printf("  a SYN-ACK with TSval 0, then a clock past 2^31:\n");
        FuzzClock::reset();
        RecordingLink<FullConfig> link{};
        link.stack.host.secret = NetFuzz::testKey(0x7318 + KvasirTcpTest::keySalt);
        link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());
        auto* c = link.stack.tcp.connect(IpAddr{peerIp}, 40074, FuzzClock::now());
        check(c != nullptr && c->state == TcpState::synSent, "precondition: our SYN is out");
        if(c != nullptr) {
            Options stamped{};
            stamped.ts      = true;
            stamped.tsEcr   = lastTcp(link).tsVal;
            auto const ours = (c->iss + 1U).value();
            auto const from =
              [&](std::uint32_t seq, std::uint8_t flags, std::span<std::byte const> payload = {}) {
                  auto s = segment(40074, seq, ours, flags, 8192, stamped, payload);
                  storeBigEndian<std::uint16_t>(s, 2, c->localPort);
                  deliver(link.stack, s);
              };
            from(32000, tcp_flag::syn | tcp_flag::ack);
            check(c->state == TcpState::established && c->ts.haveRecent
                    && c->ts.recent.value() == 0,
                  "precondition: established, TS.Recent the SYN-ACK's 0");
            auto const data = pattern(100, 67);
            stamped.tsVal   = 0xffff'fff0U;
            from(32001, tcp_flag::ack | tcp_flag::psh, data);
            check(c->available() == data.size() && c->ts.recent.value() == 0xffff'fff0U
                    && link.stack.host.stats.tcpPawsDropped == 0,
                  "the peer's first data: taken, its TSval is TS.Recent");
        }
    }
    {
        // And the repeat cut short (recordRepeat): the SYN and the data said TSval 0, the repeat a clock past 2^31.
        std::printf("  a repeat cut short over a TS.Recent of 0:\n");
        FuzzClock::reset();
        RecordingLink<FullConfig> link{};
        link.stack.host.secret = NetFuzz::testKey(0x7319 + KvasirTcpTest::keySalt);
        (void)link.stack.tcpListen(serverPort);
        link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());
        Options stamped{};
        stamped.ts = true;
        auto syn   = segment(40075, 33000, 0, tcp_flag::syn, 8192, stamped);
        deliver(link.stack, syn);
        auto const next = NetFuzz::halfOpenAck(link.stack, 40075);
        check(next.has_value(), "precondition: a handshake");
        if(next) {
            auto const whole = pattern(1000, 71);
            auto const data  = std::span<std::byte const>{whole};
            auto const from  = [&](std::span<std::byte const> payload) {
                auto s = segment(40075,
                                 33001,
                                 *next,
                                 tcp_flag::ack | tcp_flag::psh,
                                 8192,
                                 stamped,
                                 payload);
                deliver(link.stack, s);
            };
            from(data);
            link.tick(std::chrono::milliseconds{300});
            auto const* c = findConn(link.stack, 40075);
            check(c != nullptr && c->available() == whole.size() && c->ts.recent.value() == 0,
                  "precondition: a thousand octets in and acknowledged, TS.Recent still 0");
            if(c != nullptr) {
                link.clear();
                stamped.tsVal = 0xffff'fff0U;
                from(data.first(500));
                check(c->ts.recent.value() == 0xffff'fff0U && lastTcp(link).found
                        && lastTcp(link).tsEcr == 0xffff'fff0U,
                      "its TSval is recorded, and the acknowledgement it draws echoes it");
                check(c->available() == whole.size(), "its octets are not taken twice");
            }
        }
    }
    {
        // A segment without the option on a connection that agreed timestamps carries no TSval: neither a repeat cut
        // short (recordRepeat) nor one that reaches Last.ACK.sent (recordTimestamp) sets TS.Recent from it. Asked
        // with the peer's clock just short of the wrap, where the zero an absent TSval reads as is newer than
        // TS.Recent: with TSvals in the lower half, R3's "not older" kept that zero out by itself and stood in for
        // both guards.
        FuzzClock::reset();
        RecordingLink<FullConfig> link{};
        link.stack.host.secret = NetFuzz::testKey(0x7312 + KvasirTcpTest::keySalt);
        (void)link.stack.tcpListen(serverPort);
        link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());

        Options syn{};
        syn.ts        = true;
        syn.tsVal     = 0xffff'0000U;
        auto const* c = handshake(link, 40069, 23000, syn);
        check(c != nullptr && c->ts.recent.value() == 0xffff'0001U,
              "connection up, the peer's clock just short of the wrap");
        if(c != nullptr) {
            Options stamped{};
            stamped.ts       = true;
            stamped.tsVal    = 0xffff'0100U;
            auto const whole = pattern(1000, 47);
            auto       first = segment(40069,
                                       23001,
                                       c->sndNxt.value(),
                                       tcp_flag::ack | tcp_flag::psh,
                                       8192,
                                       stamped,
                                       std::span<std::byte const>{whole});
            deliver(link.stack, first);
            link.tick(std::chrono::milliseconds{300});
            check(c->available() == whole.size() && c->ts.recent.value() == 0xffff'0100U,
                  "precondition: a thousand octets in and acknowledged, TS.Recent from them");

            auto repeat = segment(40069,
                                  23001,
                                  c->sndNxt.value(),
                                  tcp_flag::ack | tcp_flag::psh,
                                  8192,
                                  Options{},
                                  std::span<std::byte const>{whole}.first(500));
            deliver(link.stack, repeat);
            check(c->ts.recent.value() == 0xffff'0100U,
                  "a repeat cut short without a timestamp leaves TS.Recent");
            auto next = segment(40069,
                                24001,
                                c->sndNxt.value(),
                                tcp_flag::ack | tcp_flag::psh,
                                8192,
                                Options{},
                                std::span<std::byte const>{whole});
            deliver(link.stack, next);
            check(c->ts.recent.value() == 0xffff'0100U,
                  "and so does one at Last.ACK.sent without a timestamp");
        }
    }
    {
        // Our FIN went first and is acknowledged (FIN-WAIT-2), the peer still sends: a repeat cut short records its
        // TSval there too. FIN-WAIT-2 is where an echo of the original costs most - the RTO it gives the peer spaces
        // out the FIN this end is waiting for, and FIN-WAIT-2 gives up after tcpFinWait2.
        FuzzClock::reset();
        RecordingLink<FullConfig> link{};
        link.stack.host.secret = NetFuzz::testKey(0x7313 + KvasirTcpTest::keySalt);
        (void)link.stack.tcpListen(serverPort);
        link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());

        Options syn{};
        syn.ts             = true;
        syn.tsVal          = 70000;
        auto const* c      = handshake(link, 40070, 31000, syn);
        auto        stream = link.stack.accept(serverPort);
        check(c != nullptr && static_cast<bool>(stream), "connection up and accepted");
        if(c != nullptr && stream) {
            stream.close();
            link.tick(std::chrono::milliseconds{1});
            Options stamped{};
            stamped.ts       = true;
            stamped.tsVal    = 70100;
            auto const whole = pattern(1000, 53);
            auto       data  = segment(40070,
                                       31001,
                                       c->sndNxt.value(),
                                       tcp_flag::ack | tcp_flag::psh,
                                       8192,
                                       stamped,
                                       std::span<std::byte const>{whole});
            deliver(link.stack, data);
            link.tick(std::chrono::milliseconds{300});
            check(c->state == TcpState::finWait2 && c->available() == whole.size()
                    && c->ts.recent.value() == 70100,
                  "precondition: FIN-WAIT-2, a thousand octets in and acknowledged");

            link.tick(std::chrono::seconds{3});
            link.clear();
            stamped.tsVal = 73100;
            auto repeat   = segment(40070,
                                    31001,
                                    c->sndNxt.value(),
                                    tcp_flag::ack | tcp_flag::psh,
                                    8192,
                                    stamped,
                                    std::span<std::byte const>{whole}.first(500));
            deliver(link.stack, repeat);
            auto const answer = lastTcp(link);
            check(c->state == TcpState::finWait2 && c->ts.recent.value() == 73100 && answer.found
                    && answer.tsEcr == 73100,
                  "in FIN-WAIT-2 a repeat cut short records its TSval, and its acknowledgement "
                  "echoes it");
        }
    }
    {
        // RFC 5961 section 5.2: a segment whose acknowledgement is unacceptable "MUST be discarded and an ACK sent
        // back" - and Linux records TS.Recent only once tcp_ack has found the acknowledgement acceptable ("ts_recent
        // update must be made after we are sure that the packet is in window", tcp_replace_ts_recent). Recorded
        // before the acknowledgement was judged, a segment at RCV.NXT - a guess of the four-tuple and of RCV.NXT
        // within a window, an acknowledgement nobody sent - set TS.Recent to its own TSval, and PAWS then dropped
        // the peer's real segments as old.
        FuzzClock::reset();
        RecordingLink<FullConfig> link{};
        link.stack.host.secret = NetFuzz::testKey(0x730b + KvasirTcpTest::keySalt);
        (void)link.stack.tcpListen(serverPort);
        link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());

        Options syn{};
        syn.ts        = true;
        syn.tsVal     = 70000;
        auto const* c = handshake(link, 40062, 14000, syn);
        check(c != nullptr && c->ts.recent.value() == 70001, "connection up, TS.Recent 70001");

        if(c != nullptr) {
            auto const stamped = [](std::uint32_t tsVal) {
                Options o{};
                o.ts    = true;
                o.tsVal = tsVal;
                return o;
            };
            auto const  payload = pattern(40, 23);
            auto const& stats   = link.stack.host.stats;
            auto const  dropped = stats.tcpBadAckDropped;
            // Above SND.NXT, and more than the largest window (8192) behind SND.UNA.
            for(std::uint32_t const ack : {c->sndNxt.value() + 5000U, c->sndUna.value() - 200'000U})
            {
                auto forged = segment(40062,
                                      14001,
                                      ack,
                                      tcp_flag::ack | tcp_flag::psh,
                                      8192,
                                      stamped(70001U + 0x4000'0000U),
                                      std::span<std::byte const>{payload});
                deliver(link.stack, forged);
            }
            check(stats.tcpBadAckDropped == dropped + 2 && c->available() == 0,
                  "precondition: two segments with a bad ACK at RCV.NXT, dropped");
            check(c->ts.recent.value() == 70001, "neither sets TS.Recent");

            auto const paws = stats.tcpPawsDropped;
            auto       real = segment(40062,
                                      14001,
                                      c->sndNxt.value(),
                                      tcp_flag::ack | tcp_flag::psh,
                                      8192,
                                      stamped(70100),
                                      std::span<std::byte const>{payload});
            deliver(link.stack, real);
            check(stats.tcpPawsDropped == paws && c->available() == payload.size(),
                  "the peer's next real segment is taken, not dropped by PAWS");
            check(c->ts.recent.value() == 70100, "and its timestamp is TS.Recent");
        }
    }
    {
        // RFC 7323 section 5.3: R2, "If the segment is outside the window, reject it", before R3 records. A
        // retransmission that ends before RCV.NXT while our acknowledgement of the original is still delayed ends at
        // RCV.WUP or after it - the left edge for what a segment says besides its octets (Tcp::acceptability, Linux's
        // tcp_sequence) - and reaches Last.ACK.sent: R3's SEG.SEQ =< Last.ACK.sent =< SEG.SEQ + SEG.LEN holds, and
        // section 4.3's rule (1) copies its TSval ("SEG.TSval >= TS.Recent and SEG.SEQ =< Last.ACK.sent"), as Linux's
        // tcp_replace_ts_recent does (its first number not after rcv_wup). Its octets are a duplicate, acknowledged
        // at once, echoing it.
        //
        // One that ends at RCV.NXT is taken for its acknowledgement, its octets trimmed as a duplicate, and R3 (and
        // section 4.3's rule 2, "SEG.SEQ =< Last.ACK.sent") records its TSval - as Linux records it
        // (tcp_replace_ts_recent: the segment's first number not after RCV.WUP, Last.ACK.sent's counterpart) and as
        // the order this stack keeps: TS.Recent after the acknowledgement (processSynchronized).
        FuzzClock::reset();
        RecordingLink<FullConfig> link{};
        link.stack.host.secret = NetFuzz::testKey(0x730c + KvasirTcpTest::keySalt);
        (void)link.stack.tcpListen(serverPort);
        link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());

        Options syn{};
        syn.ts        = true;
        syn.tsVal     = 80000;
        auto const* c = handshake(link, 40063, 15000, syn);
        check(c != nullptr, "connection up");

        if(c != nullptr) {
            auto const stamped = [](std::uint32_t tsVal) {
                Options o{};
                o.ts    = true;
                o.tsVal = tsVal;
                return o;
            };
            auto const payload = pattern(40, 29);
            auto const tail    = pattern(10, 31);
            auto const at
              = [&](std::uint32_t seq, std::uint32_t tsVal, std::vector<std::byte> const& data) {
                    return segment(40063,
                                   seq,
                                   c->sndNxt.value(),
                                   tcp_flag::ack | tcp_flag::psh,
                                   8192,
                                   stamped(tsVal),
                                   std::span<std::byte const>{data});
                };
            link.clear();
            auto first = at(15001, 80100, payload);
            deliver(link.stack, first);
            auto second = at(15041, 80150, tail);
            deliver(link.stack, second);
            check(c->available() == payload.size() + tail.size() && c->ts.recent.value() == 80100
                    && tcpCount(link) == 0,
                  "precondition: fifty octets in, TS.Recent the first segment's, the ACK delayed");
            auto copy = at(15001, 80200, payload);
            deliver(link.stack, copy);
            check(
              c->ts.recent.value() == 80200 && c->available() == payload.size() + tail.size(),
              "a copy that ends before RCV.NXT, at RCV.WUP or after it: its TSval recorded, its "
              "octets not taken twice");
            auto const answer = lastTcp(link);
            check(answer.found && answer.ack == 15051 && answer.tsEcr == 80200,
                  "the ACK it draws at once echoes it");

            link.clear();
            auto third = at(15051, 80300, payload);
            deliver(link.stack, third);
            check(c->ts.recent.value() == 80300 && tcpCount(link) == 0,
                  "precondition: forty octets more, TS.Recent theirs, the ACK delayed");
            auto again = at(15051, 80400, payload);
            deliver(link.stack, again);
            auto const taken = lastTcp(link);
            check(c->ts.recent.value() == 80400
                    && c->available() == 2 * payload.size() + tail.size(),
                  "a copy that ends at RCV.NXT: its octets not taken twice, its TSval recorded");
            check(taken.found && taken.ack == 15091 && taken.tsEcr == 80400,
                  "and answered at once, echoing it");
        }
    }
    {
        // RFC 7323 section 5.5: after more than 24 days idle TS.Recent is invalid, "the segment is accepted,
        // regardless of the failure of the timestamp check, and rule R3 updates TS.Recent with the TSval from the
        // new segment" - R3, which comes after the window (R2) and, with RFC 5961, after the acknowledgement. Linux
        // updates an expired TS.Recent in tcp_replace_ts_recent too (tcp_paws_check passes it), behind tcp_ack.
        // Taken at once, a segment with an acknowledgement nobody sent set it all the same.
        FuzzClock::reset();
        RecordingLink<FullConfig> link{};
        link.stack.host.secret = NetFuzz::testKey(0x730d + KvasirTcpTest::keySalt);
        (void)link.stack.tcpListen(serverPort);
        link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());

        Options syn{};
        syn.ts        = true;
        syn.tsVal     = 90000;
        auto const* c = handshake(link, 40064, 16000, syn);
        check(c != nullptr && c->ts.recent.value() == 90001, "connection up, TS.Recent 90001");

        if(c != nullptr) {
            auto const stamped = [](std::uint32_t tsVal) {
                Options o{};
                o.ts    = true;
                o.tsVal = tsVal;
                return o;
            };
            auto const          payload = pattern(30, 31);
            auto const&         stats   = link.stack.host.stats;
            std::uint32_t const wrapped
              = 90001U + 0x8000'0000U + 1000U;   // older than 90001 to PAWS
            FuzzClock::advance(std::chrono::days{25});
            auto       forged  = segment(40064,
                                         16001,
                                         c->sndNxt.value() + 5000U,
                                         tcp_flag::ack | tcp_flag::psh,
                                         8192,
                                         stamped(wrapped + 0x4000'0000U),
                                         std::span<std::byte const>{payload});
            auto const dropped = stats.tcpBadAckDropped;
            deliver(link.stack, forged);
            check(stats.tcpBadAckDropped == dropped + 1 && c->available() == 0,
                  "precondition: 25 days idle, a segment with a bad ACK: dropped");
            check(!c->ts.haveRecent || c->ts.recent.value() != wrapped + 0x4000'0000U,
                  "its TSval is not TS.Recent");

            auto const paws = stats.tcpPawsDropped;
            auto       real = segment(40064,
                                      16001,
                                      c->sndNxt.value(),
                                      tcp_flag::ack | tcp_flag::psh,
                                      8192,
                                      stamped(wrapped),
                                      std::span<std::byte const>{payload});
            deliver(link.stack, real);
            check(stats.tcpPawsDropped == paws && c->available() == payload.size(),
                  "the peer's next real segment is taken");
            check(c->ts.haveRecent && c->ts.recent.value() == wrapped,
                  "and its TSval is TS.Recent");
        }
    }

    {
        // RFC 9293 section 3.10.7.4, fifth: "if the ACK bit is off, drop the segment and return" - in every
        // synchronized state, before the segment text (seventh) and the FIN (eighth); Linux drops such a segment
        // before tcp_validate_incoming (tcp_rcv_established, tcp_rcv_state_process: "!th->ack && !th->rst &&
        // !th->syn"). Taken, it is the blind injection RFC 5961 section 5.2 closes for a segment WITH an
        // acknowledgement - with the acknowledgement left out, a sender who guessed the four-tuple and RCV.NXT
        // within a window had its TSval recorded as TS.Recent (PAWS then dropped the peer's real segments as
        // old), its octets put into the stream, or its FIN close the connection.
        FuzzClock::reset();
        RecordingLink<FullConfig> link{};
        link.stack.host.secret = NetFuzz::testKey(0x730e + KvasirTcpTest::keySalt);
        (void)link.stack.tcpListen(serverPort);
        link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());

        Options syn{};
        syn.ts        = true;
        syn.tsVal     = 60000;
        auto const* c = handshake(link, 40065, 17000, syn);
        check(c != nullptr && c->ts.recent.value() == 60001, "connection up, TS.Recent 60001");

        if(c != nullptr) {
            auto const stamped = [](std::uint32_t tsVal) {
                Options o{};
                o.ts    = true;
                o.tsVal = tsVal;
                return o;
            };
            auto const          payload = pattern(40, 37);
            auto const&         stats   = link.stack.host.stats;
            std::uint32_t const ahead   = 60001U + 0x4000'0000U;
            auto const          flags   = stats.tcpBadFlagsDropped;
            // At RCV.NXT, no ACK bit: octets, nothing, a FIN.
            auto withData = segment(40065,
                                    17001,
                                    0,
                                    tcp_flag::psh,
                                    8192,
                                    stamped(ahead),
                                    std::span<std::byte const>{payload});
            deliver(link.stack, withData);
            check(c->available() == 0,
                  "a segment at RCV.NXT without the ACK bit: its octets are not taken");
            check(c->ts.recent.value() == 60001, "nor is its TSval TS.Recent");
            auto empty = segment(40065, 17001, 0, 0, 8192, stamped(ahead));
            deliver(link.stack, empty);
            check(c->ts.recent.value() == 60001,
                  "one without octets does not set TS.Recent either");
            auto fin = segment(40065, 17001, 0, tcp_flag::fin, 8192, stamped(ahead));
            deliver(link.stack, fin);
            check(!c->peerClosed && c->state == TcpState::established,
                  "and a FIN without the ACK bit closes nothing");
            check(stats.tcpBadFlagsDropped == flags + 3,
                  "all three counted as flags no state accepts");

            auto const paws = stats.tcpPawsDropped;
            auto       real = segment(40065,
                                      17001,
                                      c->sndNxt.value(),
                                      tcp_flag::ack | tcp_flag::psh,
                                      8192,
                                      stamped(60100),
                                      std::span<std::byte const>{payload});
            deliver(link.stack, real);
            check(stats.tcpPawsDropped == paws && c->available() == payload.size(),
                  "the peer's next real segment is taken, not dropped by PAWS");
            check(c->ts.recent.value() == 60100, "and its timestamp is TS.Recent");
        }
    }
    {
        // RFC 9293 section 3.10.7.4, a zero window: "special allowance should be made to accept valid ACKs". A probe
        // of one octet at RCV.NXT is taken for its acknowledgement, its window and its timestamp, not for its octet
        // (Tcp::acceptability) - it reaches Last.ACK.sent (RFC 7323 section 4.3, R3), and the ACK that answers it
        // echoes its TSval. Not recorded, the answer echoed the last segment before the window shut, and a peer
        // timing on the echo (RFC 7323 section 4.1) measured the whole time the window stayed shut. The allowance is
        // for an acknowledgement: the same probe without the ACK bit is refused whole, its TSval with it, though it
        // reaches Last.ACK.sent (RFC 7323 section 5.3, R2 before R3).
        FuzzClock::reset();
        RecordingLink<FullConfig> link{};
        link.stack.host.secret = NetFuzz::testKey(0x730e + KvasirTcpTest::keySalt);
        (void)link.stack.tcpListen(serverPort);
        link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());

        Options syn{};
        syn.ts        = true;
        syn.tsVal     = 95000;
        auto const* c = handshake(link, 40066, 17000, syn);
        check(c != nullptr && c->ts.recent.value() == 95001, "connection up, TS.Recent 95001");

        if(c != nullptr) {
            auto const stamped = [](std::uint32_t tsVal) {
                Options o{};
                o.ts    = true;
                o.tsVal = tsVal;
                return o;
            };
            std::uint32_t at    = 17001;
            std::uint32_t clock = 95001;
            for(int segments = 0; segments < 128 && c->rx.freeSpace() != 0; ++segments) {
                auto const chunk = pattern(std::min<std::size_t>(1024, c->rx.freeSpace()), 37);
                auto       fill  = segment(40066,
                                           at,
                                           c->sndNxt.value(),
                                           tcp_flag::ack | tcp_flag::psh,
                                           8192,
                                           stamped(++clock),
                                           std::span<std::byte const>{chunk});
                deliver(link.stack, fill);
                at += static_cast<std::uint32_t>(chunk.size());
            }
            link.tick(std::chrono::milliseconds{300});
            check(c->rx.freeSpace() == 0 && c->rcvAdv == c->rcvNxt && lastTcp(link).window == 0,
                  "precondition: the receive window is shut, and the peer was told so");

            auto const next   = c->rcvNxt;
            auto const recent = c->ts.recent.value();
            auto const octet  = pattern(1, 41);
            auto       bare   = segment(40066,
                                        at,
                                        0,
                                        tcp_flag::psh,
                                        8192,
                                        stamped(clock + 20),
                                        std::span<std::byte const>{octet});
            deliver(link.stack, bare);
            check(c->rcvNxt == next && c->ts.recent.value() == recent,
                  "a probe without the ACK bit is refused: neither its octet nor its TSval taken");
            auto probe = segment(40066,
                                 at,
                                 c->sndNxt.value(),
                                 tcp_flag::ack | tcp_flag::psh,
                                 8192,
                                 stamped(clock + 50),
                                 std::span<std::byte const>{octet});
            deliver(link.stack, probe);
            check(c->rcvNxt == next,
                  "precondition: a probe of one octet at RCV.NXT, its octet not taken");
            check(c->ts.recent.value() == clock + 50, "its TSval is TS.Recent");
            check(lastTcp(link).tsEcr == clock + 50, "and the ACK that answers it echoes it");
        }
    }

    // ============================================= timestamps and the send MSS
    std::printf("\n-- timestamps: effective MSS (RFC 6691) --\n");
    {
        // The trap. `tcpMss` advertises what fits after the FIXED 40 bytes of
        // header, as every peer computes it. If the 12 bytes of option are not
        // taken off the payload as well, every full-size segment goes out 12
        // bytes over the path MTU and is fragmented or silently dropped.
        FuzzClock::reset();
        RecordingLink<FullConfig> link{};
        link.stack.host.secret = NetFuzz::testKey(0x7309 + KvasirTcpTest::keySalt);
        (void)link.stack.tcpListen(serverPort);
        link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());

        Options syn{};
        syn.ts    = true;
        syn.tsVal = 50000;
        auto* c   = handshake(link, 40070, 11000, syn);
        check(c != nullptr, "connection up");

        if(c != nullptr) {
            auto const bulk = pattern(8000, 17);
            (void)c->send(std::span<std::byte const>{bulk});
            link.clear();
            for(int i = 0; i < 8; ++i) { link.tick(std::chrono::milliseconds{2}); }

            std::size_t biggestIp = 0;
            std::size_t biggestPl = 0;
            for(auto const& f : link.frames) {
                auto const e = parseTcp(f);
                if(!e.found || e.payload == 0) { continue; }
                biggestIp = std::max(biggestIp, e.totalLen);
                biggestPl = std::max(biggestPl, e.payload);
            }
            check(biggestPl > 0, "full-size segments were emitted");
            check(biggestPl == FullTraits::tcpMss - 12,
                  "payload is the negotiated MSS minus the 12 option bytes");
            check(biggestIp <= FullTraits::ipMtu,
                  "so no datagram exceeds the path MTU - the bug this catches is silent");
        }
    }

    // ================================================== SACK: negotiation
    std::printf("\n-- SACK: negotiation --\n");
    {
        FuzzClock::reset();
        RecordingLink<FullConfig> link{};
        link.stack.host.secret = NetFuzz::testKey(0x5ac1 + KvasirTcpTest::keySalt);
        (void)link.stack.tcpListen(serverPort);
        link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());

        Options syn{};
        syn.sackPerm = true;
        auto s       = segment(40100, 12000, 0, tcp_flag::syn, 8192, syn);
        deliver(link.stack, s);
        auto const synack = lastTcp(link);
        check(synack.sackPerm, "SACK-permitted is returned to a peer that offered it");
        auto ack = segment(40100,
                           12001,
                           NetFuzz::halfOpenAck(link.stack, 40100).value_or(0),
                           tcp_flag::ack,
                           8192);
        deliver(link.stack, ack);
        auto const* c = findConn(link.stack, 40100);
        check(c != nullptr && c->sack.ok, "and the connection records the agreement");
    }
    {
        FuzzClock::reset();
        RecordingLink<FullConfig> link{};
        link.stack.host.secret = NetFuzz::testKey(0x5ac2 + KvasirTcpTest::keySalt);
        (void)link.stack.tcpListen(serverPort);
        link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());

        auto s = segment(40101, 13000, 0, tcp_flag::syn, 8192, Options{});
        deliver(link.stack, s);
        auto const synack = lastTcp(link);
        check(!synack.sackPerm, "and not to a peer that did not");
        auto ack = segment(40101,
                           13001,
                           NetFuzz::halfOpenAck(link.stack, 40101).value_or(0),
                           tcp_flag::ack,
                           8192);
        deliver(link.stack, ack);
        auto const* c = findConn(link.stack, 40101);
        check(c != nullptr && !c->sack.ok, "so the connection runs without it");
    }

    // ============================================= SACK: what the receiver says
    std::printf("\n-- SACK: the receiver reports its holes --\n");
    {
        FuzzClock::reset();
        RecordingLink<FullConfig> link{};
        link.stack.host.secret = NetFuzz::testKey(0x5ac3 + KvasirTcpTest::keySalt);
        (void)link.stack.tcpListen(serverPort);
        link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());

        Options syn{};
        syn.sackPerm = true;
        syn.ts       = true;
        syn.tsVal    = 60000;
        auto* c      = handshake(link, 40110, 14000, syn);
        check(c != nullptr && c->established(), "connection up with SACK and timestamps");

        if(c != nullptr) {
            std::uint32_t const base = 14001;
            auto const          blk  = pattern(100, 19);

            auto const sendAt = [&](std::uint32_t off) {
                Options o{};
                o.ts     = true;
                o.tsVal  = 60000 + off;
                auto seg = segment(40110,
                                   base + off,
                                   c->sndNxt.value(),
                                   tcp_flag::ack | tcp_flag::psh,
                                   8192,
                                   o,
                                   std::span<std::byte const>{blk});
                link.clear();
                deliver(link.stack, seg);
                return lastTcp(link);
            };

            // Leave a hole at [base, base+100) and deliver the block after it.
            auto e1 = sendAt(100);
            check(e1.found && e1.sack.size() == 1, "one SACK block is reported for one hole");
            check(e1.sack[0].first == base + 100 && e1.sack[0].second == base + 200,
                  "and it names exactly the range that arrived");
            check(e1.ack == base, "while the cumulative ACK still points at the hole");

            // A second, separate block.
            auto e2 = sendAt(300);
            check(e2.sack.size() == 2, "a second, non-adjacent block is reported alongside");
            check(e2.sack[0].first == base + 300,
                  "most recently received first, per RFC 2018 section 4");

            // A block adjacent to the first must MERGE, not occupy a second
            // slot - the option only holds three or four of them.
            // The arrival at +200 bridges the two islands, so all three
            // ranges become one. Reporting them separately would waste two of
            // the three slots the option has.
            auto e3 = sendAt(200);
            check(e3.sack.size() == 1, "a bridging arrival coalesces all three into one block");
            check(e3.sack[0].first == base + 100 && e3.sack[0].second == base + 400,
                  "and the single block spans the whole run");

            // Filling the hole retires every block.
            Options o{};
            o.ts        = true;
            o.tsVal     = 61000;
            auto filler = segment(40110,
                                  base,
                                  c->sndNxt.value(),
                                  tcp_flag::ack | tcp_flag::psh,
                                  8192,
                                  o,
                                  std::span<std::byte const>{blk});
            link.clear();
            deliver(link.stack, filler);
            auto const e4 = lastTcp(link);
            check(e4.sack.empty(), "once the hole is filled there is nothing left to report");
            check(e4.ack == base + 400, "and the cumulative ACK jumps over everything parked");
        }
    }
    {
        // The option area is 40 bytes. With timestamps taking 12, only three
        // blocks fit; the header must stay legal whatever the receiver holds.
        FuzzClock::reset();
        RecordingLink<FullConfig> link{};
        link.stack.host.secret = NetFuzz::testKey(0x5ac4 + KvasirTcpTest::keySalt);
        (void)link.stack.tcpListen(serverPort);
        link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());

        Options syn{};
        syn.sackPerm  = true;
        syn.ts        = true;
        syn.tsVal     = 70000;
        auto const* c = handshake(link, 40120, 15000, syn);

        if(c != nullptr) {
            std::uint32_t const base = 15001;
            auto const          blk  = pattern(50, 21);
            Emitted             e{};
            // Six separate islands, far more than any option can carry.
            for(std::uint32_t i = 1; i <= 6; ++i) {
                Options o{};
                o.ts     = true;
                o.tsVal  = 70000 + i;
                auto seg = segment(40120,
                                   base + i * 200,
                                   c->sndNxt.value(),
                                   tcp_flag::ack | tcp_flag::psh,
                                   8192,
                                   o,
                                   std::span<std::byte const>{blk});
                link.clear();
                deliver(link.stack, seg);
                e = lastTcp(link);
            }
            check(e.sack.size() <= 3, "at most three blocks are reported alongside timestamps");
            check(e.doff <= 60,
                  "the header never exceeds the 60 bytes the data offset can express");
            check(e.doff % 4 == 0, "and is always a whole number of 32-bit words");
        }
    }
    {
        // Without timestamps there is room for four.
        FuzzClock::reset();
        RecordingLink<SackConfig> link{};
        link.stack.host.secret = NetFuzz::testKey(0x5ac5 + KvasirTcpTest::keySalt);
        (void)link.stack.tcpListen(serverPort);
        link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());

        Options syn{};
        syn.sackPerm  = true;
        auto const* c = handshake(link, 40130, 16000, syn);

        if(c != nullptr) {
            std::uint32_t const base = 16001;
            auto const          blk  = pattern(50, 23);
            Emitted             e{};
            for(std::uint32_t i = 1; i <= 5; ++i) {
                auto seg = segment(40130,
                                   base + i * 200,
                                   c->sndNxt.value(),
                                   tcp_flag::ack | tcp_flag::psh,
                                   8192,
                                   Options{},
                                   std::span<std::byte const>{blk});
                link.clear();
                deliver(link.stack, seg);
                e = lastTcp(link);
            }
            check(e.sack.size() == 4, "four blocks fit when timestamps are not also present");
            check(e.doff <= 60, "and the header is still legal");
        }
    }

    // ================================================== malformed option areas
    std::printf("\n-- malformed options --\n");
    {
        // The option parser is the first thing a hostile peer reaches, and it
        // walks a length-prefixed list entirely under attacker control. A zero
        // length loops forever; a length that runs past the data offset reads
        // whatever follows the segment; a SACK option whose length is not
        // 2 + 8n indexes past its own end. None of these may do anything worse
        // than stop parsing.
        FuzzClock::reset();
        RecordingLink<FullConfig> link{};
        link.stack.host.secret = NetFuzz::testKey(0xbad0 + KvasirTcpTest::keySalt);
        (void)link.stack.tcpListen(serverPort);
        link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());

        Options syn{};
        syn.sackPerm = true;
        syn.ts       = true;
        syn.tsVal    = 80000;
        auto* c      = handshake(link, 40400, 60000, syn);
        check(c != nullptr && c->established(), "connection up");

        if(c != nullptr) {
            // A segment with a raw option area, bypassing the well-formed
            // builder used everywhere else.
            auto const raw = [&](std::vector<std::uint8_t> const& opts) {
                std::vector<std::byte> out(20 + ((opts.size() + 3) / 4) * 4);
                storeBigEndian<std::uint16_t>(out, 0, 40400);
                storeBigEndian<std::uint16_t>(out, 2, serverPort);
                storeBigEndian<std::uint32_t>(out, 4, c->rcvNxt.value());
                storeBigEndian<std::uint32_t>(out, 8, c->sndNxt.value());
                out[12] = static_cast<std::byte>((out.size() / 4) << 4);
                out[13] = static_cast<std::byte>(tcp_flag::ack);
                storeBigEndian<std::uint16_t>(out, 14, 65535);
                storeBigEndian<std::uint16_t>(out, 16, 0);
                storeBigEndian<std::uint16_t>(out, 18, 0);
                for(std::size_t i = 0; i < opts.size(); ++i) {
                    out[20 + i] = static_cast<std::byte>(opts[i]);
                }
                deliver(link.stack, out);
            };

            raw({optTs, 0, 0, 0});                              // zero length
            raw({optSack, 1, 0, 0});                            // below the minimum
            raw({optTs, 200, 0, 0});                            // length past the header
            raw({optSack, 60, 0, 0});                           // ditto, for SACK
            raw({optSack, 11, 1, 2, 3, 4, 5, 6, 7, 8, 9, 0});   // not 2 + 8n
            raw({optTs, 10, 0, 0, 0, 0});                       // truncated at the data offset
            raw({optWscale, 3, 99, optNop});                    // window scale outside a SYN
            raw({optMss, 4, 0xff, 0xff});                       // absurd MSS outside a SYN
            raw({optSackPerm, 2, optNop, optNop});              // SACK-permitted outside a SYN
            raw({0xfe, 4, 0, 0});                               // a kind nobody defines

            check(c->state == TcpState::established,
                  "every malformed option area is survived without losing the connection");
            check(c->sack.count == 0, "and none of them puts anything in the scoreboard");

            auto const payload = pattern(64, 61);
            Options    good{};
            good.ts    = true;
            good.tsVal = 80500;
            auto g     = segment(40400,
                                 KvasirTcpTest::asPeerCounts(c->rcvNxt),
                                 c->sndNxt.value(),
                                 tcp_flag::ack | tcp_flag::psh,
                                 65535,
                                 good,
                                 std::span<std::byte const>{payload});
            deliver(link.stack, g);
            check(c->available() == payload.size(), "and real data still arrives after them");
        }
    }

    // ======================================== SACK: the sender repairs holes
    std::printf("\n-- SACK: multi-hole recovery --\n");
    {
        // The headline claim, measured rather than asserted.
        //
        // The same loss pattern is run through a SACK connection and through a
        // NewReno one. NewReno can only ever resend the segment at snd_una and
        // must then wait a whole round trip for a partial ACK to reveal the
        // next hole; with a scoreboard every hole is known at once.
        auto const run = [&]<typename Cfg>(bool withSack, char const* what) -> std::size_t {
            FuzzClock::reset();
            RecordingLink<Cfg> link{};
            link.stack.host.secret = NetFuzz::testKey(0x5acc + KvasirTcpTest::keySalt);
            (void)link.stack.tcpListen(serverPort);
            link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());

            Options syn{};
            syn.sackPerm             = withSack;
            std::uint32_t const iseq = 20000;
            auto*               c    = handshake(link, 40200, iseq, syn);
            if(c == nullptr) {
                check(false, "connection up");
                return 0;
            }
            std::uint32_t const peerSeq = iseq + 1;

            // Grow the congestion window over a few acknowledged round trips.
            // At the initial four segments there is not enough in flight for a
            // second hole to exist, so without this the comparison would be
            // between two stacks that each have exactly one thing to repair.
            for(int r = 0; r < 6; ++r) {
                auto const chunk
                  = pattern(std::min<std::size_t>(c->cwnd, 24000), static_cast<std::uint8_t>(r));
                (void)c->send(std::span<std::byte const>{chunk});
                link.clear();
                for(int i = 0; i < 24; ++i) { link.tick(std::chrono::milliseconds{1}); }
                auto a
                  = segment(40200, peerSeq, c->sndNxt.value(), tcp_flag::ack, 65535, Options{});
                deliver(link.stack, a);
            }

            // Now put a full window on the wire and record where each segment
            // landed, so the loss pattern can be described in real sequence
            // numbers rather than guessed at.
            auto const bulk = pattern(std::min<std::size_t>(c->cwnd, 24000), 99);
            (void)c->send(std::span<std::byte const>{bulk});
            link.clear();
            for(int i = 0; i < 24; ++i) { link.tick(std::chrono::milliseconds{1}); }

            std::vector<Emitted> data{};
            for(auto const& e : tcpSegments(link)) {
                if(e.payload > 0) { data.push_back(e); }
            }
            if(data.size() < 6) {
                std::printf("    (only %zu segments in flight for %s)\n", data.size(), what);
                check(false, "enough segments are in flight to lose two of them");
                return 0;
            }

            // Lose the first and the third. Everything else "arrives", so the
            // peer can report it.
            std::vector<std::pair<std::uint32_t, std::uint32_t>> merged{};
            for(std::size_t i = 0; i < data.size(); ++i) {
                if(i == 0 || i == 2) { continue; }
                auto const l = data[i].seq;
                auto const r = data[i].seq + static_cast<std::uint32_t>(data[i].payload);
                if(!merged.empty() && merged.back().second == l) {
                    merged.back().second = r;
                } else {
                    merged.emplace_back(l, r);
                }
            }
            // Most recently received first, and no more than the option holds.
            std::ranges::reverse(merged);
            if(merged.size() > 3) { merged.resize(3); }

            std::uint32_t const stuck = data[0].seq;   // the first hole

            link.clear();
            for(int d = 0; d < FullTraits::tcpDupAckThreshold; ++d) {
                Options o{};
                if(withSack) { o.sack = merged; }
                auto a = segment(40200, peerSeq, stuck, tcp_flag::ack, 65535, o);
                deliver(link.stack, a);
            }

            // Count what the burst of duplicate acknowledgements produced.
            std::size_t retx = 0;
            for(auto const& e : tcpSegments(link)) {
                if(e.payload > 0) { ++retx; }
            }
            std::printf("    %-11s cwnd=%6u  segments in flight=%2zu  repairs from the burst=%zu\n",
                        what,
                        c->cwnd,
                        data.size(),
                        retx);
            return retx;
        };

        std::size_t const sackRetx = run.template operator()<FullConfig>(true, "with SACK");
        std::size_t const renoRetx = run.template operator()<PlainConfig>(false, "NewReno");

        check(renoRetx == 1, "NewReno repairs one hole per round trip - it cannot see the second");
        check(sackRetx >= 2,
              "SACK repairs both holes from the same burst of duplicate acknowledgements");
        check(sackRetx > renoRetx, "which is strictly fewer round trips to full recovery");
    }

    // ==================================== SACK: hostile and malformed blocks
    std::printf("\n-- SACK: what a peer must not be able to do --\n");
    {
        FuzzClock::reset();
        RecordingLink<FullConfig> link{};
        link.stack.host.secret = NetFuzz::testKey(0x5acd + KvasirTcpTest::keySalt);
        (void)link.stack.tcpListen(serverPort);
        link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());

        Options syn{};
        syn.sackPerm = true;
        auto* c      = handshake(link, 40210, 30000, syn);
        check(c != nullptr, "connection up");

        if(c != nullptr) {
            auto const bulk = pattern(4000, 41);
            (void)c->send(std::span<std::byte const>{bulk});
            for(int i = 0; i < 8; ++i) { link.tick(std::chrono::milliseconds{1}); }

            std::uint32_t const una = c->sndUna.value();
            std::uint32_t const nxt = c->sndNxt.value();
            check(nxt != una, "data is in flight");

            auto const report = [&](std::uint32_t l, std::uint32_t r) {
                Options o{};
                o.sack = {
                  {l, r}
                };
                auto a = segment(40210, 30001, una, tcp_flag::ack, 65535, o);
                deliver(link.stack, a);
            };

            // A block claiming data we never sent. Believing it would make the
            // hole walk index past the end of the send ring.
            report(nxt + 1000, nxt + 5000);
            check(c->sack.count == 0, "a block above snd_nxt is refused outright");

            // A reversed block describes nothing, and a hole of negative width
            // is one the retransmit walk would never leave.
            report(nxt, una);
            check(c->sack.count == 0, "a reversed block is refused");

            report(una + 10, una + 10);
            check(c->sack.count == 0, "an empty block is refused");

            report(una - 100, una);
            check(c->sack.count == 0, "a block already covered by the cumulative ACK is dropped");

            // A legitimate one IS recorded, so the checks above are rejecting
            // for the right reason rather than rejecting everything.
            report(una + 1000, una + 1500);
            check(c->sack.count == 1, "while a block inside the flight is accepted");

            // More disjoint blocks than the scoreboard holds must not overrun
            // it, and must keep the ones nearest snd_una - those are what the
            // hole walk needs first.
            for(std::uint32_t k = 0; k < 10; ++k) {
                report(una + 2000 + k * 100, una + 2050 + k * 100);
            }
            check(c->sack.count <= FullTraits::tcpSackBlocks,
                  "the scoreboard never exceeds its configured size");
            bool sorted = true;
            for(std::size_t i = 1; i < c->sack.count; ++i) {
                if(!seqLt(c->sack.blocks[i - 1].left, c->sack.blocks[i].left)) { sorted = false; }
            }
            check(sorted, "and stays sorted, which is what the single-pass hole walk assumes");
            check(c->state == TcpState::established, "the connection survives all of it");
        }
    }

    // ============================================ SACK: a timeout resets it
    std::printf("\n-- SACK: a retransmission timeout --\n");
    {
        // RFC 6675 section 5.1. A timeout means nothing at all is getting
        // through, so what the peer reported before it went quiet is no longer
        // evidence about the network - keeping the scoreboard would make the
        // walk skip ranges that must now be resent from scratch.
        FuzzClock::reset();
        RecordingLink<FullConfig> link{};
        link.stack.host.secret = NetFuzz::testKey(0x5ace + KvasirTcpTest::keySalt);
        (void)link.stack.tcpListen(serverPort);
        link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());

        Options syn{};
        syn.sackPerm = true;
        auto* c      = handshake(link, 40220, 40000, syn);
        check(c != nullptr, "connection up");

        if(c != nullptr) {
            auto const bulk = pattern(4000, 43);
            (void)c->send(std::span<std::byte const>{bulk});
            for(int i = 0; i < 8; ++i) { link.tick(std::chrono::milliseconds{1}); }

            std::uint32_t const una = c->sndUna.value();
            Options             o{};
            o.sack = {
              {una + 1000, una + 1500}
            };
            auto a = segment(40220, 40001, una, tcp_flag::ack, 65535, o);
            deliver(link.stack, a);
            check(c->sack.count == 1, "the peer reported a block");

            for(int i = 0; i < 60 && c->sack.count > 0; ++i) {
                link.tick(std::chrono::milliseconds{200});
            }
            check(c->sack.count == 0, "and a timeout clears the scoreboard entirely");
            check(c->state != TcpState::closed, "without killing the connection");
        }
    }

    // ==================================== interoperability across the switches
    std::printf("\n-- interoperability --\n");
    {
        // The whole point of negotiating rather than assuming: a stack with
        // everything compiled in must still talk to a peer that offers
        // nothing, and one with everything compiled out must still talk to a
        // peer that offers everything. Both directions carry real data.
        auto const transfer = [&]<typename Cfg>(Options const& peerSyn, char const* what) {
            FuzzClock::reset();
            RecordingLink<Cfg> link{};
            link.stack.host.secret = NetFuzz::testKey(0xf00d + KvasirTcpTest::keySalt);
            (void)link.stack.tcpListen(serverPort);
            link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());

            auto* c = handshake(link, 40300, 50000, peerSyn);
            if(c == nullptr || !c->established()) {
                check(false, what);
                return;
            }

            auto const up = pattern(600, 47);
            Options    o{};
            o.ts    = peerSyn.ts;
            o.tsVal = peerSyn.tsVal + 10;
            auto d  = segment(40300,
                              50001,
                              c->sndNxt.value(),
                              tcp_flag::ack | tcp_flag::psh,
                              65535,
                              o,
                              std::span<std::byte const>{up});
            deliver(link.stack, d);

            std::vector<std::byte> got(up.size());
            auto const             n = c->receive(std::span<std::byte>{got});

            auto const down = pattern(900, 53);
            (void)c->send(std::span<std::byte const>{down});
            link.clear();
            for(int i = 0; i < 8; ++i) { link.tick(std::chrono::milliseconds{1}); }
            std::size_t outBytes = 0;
            bool        legal    = true;
            for(auto const& e : tcpSegments(link)) {
                outBytes += e.payload;
                if(e.doff < 20 || e.doff > 60 || (e.doff % 4) != 0) { legal = false; }
                if(e.totalLen > Cfg::Traits::ipMtu) { legal = false; }
            }
            check(n.size() == up.size() && std::equal(n.begin(), n.end(), up.begin()), what);
            check(outBytes == down.size(), "and every byte goes back the other way");
            check(legal, "with every header a legal length inside the path MTU");
        };

        Options everything{};
        everything.sackPerm = true;
        everything.ts       = true;
        everything.tsVal    = 777000;
        everything.wscale   = 7;

        transfer.template operator()<FullConfig>(Options{},
                                                 "a full stack transfers with a bare peer");
        transfer.template operator()<PlainConfig>(everything,
                                                  "a bare stack transfers with a full peer");
        transfer.template operator()<FullConfig>(everything,
                                                 "and two full stacks transfer with each other");
    }
}

}   // namespace

int main() {
    std::printf("TCP timestamp and SACK tests\n");
    KvasirTcpTest::forEachPeerShift(everyCheck);

    std::printf(failures ? "\nFAILED: %d check(s)\n" : "\nall checks passed\n", failures);
    return failures == 0 ? 0 : 1;
}

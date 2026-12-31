// Fuzz the TCP engine as a scripted peer, not as a byte stream.
//
// There used to be no TCP fuzz target. fuzz_frame reached
// Tcp::on_segment incidentally, with a mutator that had no idea which bytes
// were the four-tuple or the sequence numbers - so nearly every input died at
// the checksum or the "no such connection" RST, and the state machine behind
// them (2,600 lines, the largest thing in the stack) was fuzzed to a depth of
// one branch. The note on fuzz_dns says what happens then: the
// corpus stops growing and the target reads as "safe" because it is saturated.
//
// So this target interprets its input as a SCRIPT of peer actions against a
// connection the harness sets up first, in one of several starting states.
// Each action is a short record: flags, sequence and acknowledgement numbers
// expressed RELATIVE to where the connection is (so "RCV.NXT + 3" is
// expressible in one byte and a hole or an overlap is as likely as an
// in-order segment), a window, a payload length, an option block, and a time
// advance so retransmission, persist, keepalive and TIME_WAIT timers fire.
// Now and then the application side acts too - sends, reads, closes - because
// half the engine only runs when it has something to transmit.
//
// The oracles: the sanitizers; a handful of invariants the engine must hold whatever the peer does; and what a peer
// can see from outside. Every octet the application reads is the octet the peer sent at that sequence number, and
// every octet on the wire is the one the application wrote there - both streams are a function of the sequence
// number (streamByte), so an octet stored, skipped or sent at the wrong place has the wrong value. That leaves the
// one thing in the peer's stream that is no octet, its FIN: once everything before a FIN sent in sequence is taken,
// so is the FIN (RFC 9293 section 3.10.7.4, eighth step). And what the stack sends in answer to a segment follows
// the rules it holds itself to (conduct(), below), not all of them MUSTs - among them that no acknowledgement stops at
// or inside data a SACK block reported, as the peer reads the blocks (reneged(): RFC 2018 section 8 permits reneging,
// this stack promises never to). And a close by the user timeout comes no sooner than the timeout after the
// connection last owed the peer nothing (OwedNothing, RFC 9293 section 3.8.3); a close by the keepalive no sooner
// than its probes after the last segment the peer certainly had taken (KeptAlive, section 3.8.4); and an answer of
// the kind RFC 5961 section 7 has limited - a challenge ACK, the acknowledgement of an empty segment that is not
// acceptable - is held back only within the interval after one went out, and never given twice within it by one
// connection or one handshake in the backlog (Limit). With F-RTO on (fuzz_tcp_frto), the acknowledgement that takes
// step 2b sends something in its pass - step 3's new data, which no refused frame excuses, or the retransmission it
// falls back to, unless the link refused frames (ForwardRtoLiveness). A connection that is closed keeps no send queue,
// and an aborted one no reservation and of the arena only the blocks its unread octets lie in, whoever holds its
// handle; one the application has let go of keeps no packet and no block of its receive queue (invariants()).
// RFC 5961's ACK range is one for a stack that implements RFC 5961 (RFC 9293 section 3.10.7.4), and timestamps that
// never go back are what PAWS at the peer assumes (RFC 7323 section 5.4). An acknowledgement for a segment that is
// not acceptable ("should be sent", section 3.10.7.4; for one that carries nothing, one a connection every half
// second, as Linux's tcp_oow_rate_limited), the reset and SYN procedures of RFC 5961 sections 3.2 and 4.2 (SHOULD) -
// with Linux's reset at the right edge of the right-most SACK block beside RCV.NXT (tcp_validate_incoming) - and a
// window edge that never moves left (section 3.8.6, SHLD-14) are what this stack chose: a stack that chose
// otherwise where the RFCs leave it open - BSD takes control information from any duplicate, RFC 7323 section 3.2
// drops a segment without a timestamp silently - breaks these rules and no RFC. A broken rule says which
// on stderr and traps (__builtin_trap), so libFuzzer keeps the input.
//
// THE INPUT (fuzz_tcp_seeds.py writes the hand-made seeds in it):
//
//   start   bit 0: we open (connect), else the peer does; bit 1: the handshake completes; bits 2-4: the peer's SYN
//           offers SACK-permitted, timestamps and window scale (RFC 2018 section 2, RFC 7323 sections 2 and 3) - and
//           the peer's later segments then carry a timestamp; bits 5-7: where the peer's initial sequence number lies,
//           one of the five places of TcpPeerShift.hpp (5-7: the last numbers before the wrap)
//   iss     added to that number; its low four bits are the shift the peer's window scale option offers
//   then up to 64 steps, an op octet and what it takes:
//     0x00-0xbf  a peer segment: flags op & 0x3f (FIN SYN RST PSH ACK URG); 0x40: seq and ack are plain int8
//                offsets, without relative()'s escapes; 0x80 (not with 0x40): no option added on its own. Then seq
//                and ack (relative()), the window (u16), the length (length()), an option selector - 0: none but the
//                agreed timestamp; 1-0x7f: that many octets of raw options (at most 40); 0x80-0xff: SACK blocks,
//                1 + (selector & 3), each a u16 offset from SND.UNA - below it with 0x40, where RFC 2883 reports what
//                came twice - and a u8 length in eighths, less one - and
//                `length` octets of input, consumed, not sent: the payload is the peer's stream at those numbers.
//     0xc0-0xff  by op & 0x0f: 0 the application sends u16 octets, 1 receives up to u8, 2 closes, 3 releases,
//                4 commits up to u8 of a receive view, 5 accepts, 6 a second peer SYNs the listener (u8: bits 0-2
//                which, bit 3: and completes the handshake), 7 the link refuses frames from now on (the next 7: takes
//                them again), 8-13 time passes (u8, graded), 14 a router reports our datagram too big (u8: bits 0-1
//                the sequence number it quotes - SND.UNA, SND.NXT - 1, SND.NXT, SND.UNA - 1 -, bits 2-4 the MTU it
//                names, tooBigMtus), 15 the script ends (u8: bit 0, the peer cooperates in the ending - else it falls
//                silent -, bit 1, it closes first). In the two shapes with other peers (Crowd, below) an op with a bit
//                of 0x30 is theirs instead: op & 0x0f what one of them or its application does, u8 bits 0-2 which,
//                bits 3-7 how much (Crowd::act). In the two with a staging ring (Staging, below) such an op is the
//                driver's: with op & 0x0f 0-7 it takes u8 bits 0-2 frames and then none for the steps bits 3-7 count
//                - else it takes all at the end of a step -, with 8-11 it refuses the next 1 + (u8 & 3) frames though
//                there is room, or, u8 bit 7 set, starts its chip again and what waits is lost; with 12-15 the
//                application opens a connection more, to a peer that never answers.
//
// THE ENDING: the peer cooperates in it (cooperate()) - it answers what the stack sends at once, the application reads
// and closes, and the connection ends as both sides close (RFC 9293 section 3.6), by no timer - or the peer falls
// silent, as it does when the script just runs out. The other peers of the two shapes end first, each in its way, and
// every one still open must get on (Crowd::ending). Then whatever is open: its timers run, the application lets go of
// every handle, and with the link still up every connection and every handshake has a way out within wayOut (no slot
// held for good: a FIN-WAIT-2 without its timer was one, B035); only then is the link lost (requireNothingHeld).

#include "HostEnvironment.hpp"
#include "TcpTestHelpers.hpp"
#include "kvasir/Net/Tcp.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <optional>
#include <span>
#include <utility>
#include <vector>

using namespace Kvasir::Net;
using namespace KvasirTcpTest;
using NetFuzz::FuzzClock;

namespace {

constexpr std::uint16_t listenPort = 8080;
constexpr std::uint16_t peerPort   = 40000;
// How long every connection and handshake has to end by its own timers once the application let go and the peer
// fell silent (the way out, at the end of a run): the longest of them, the retransmission limit's tcpMaxRetries
// timeouts, each at most tcpRtoMax, stays below it from where the run leaves them.
constexpr std::chrono::seconds wayOut{300};

struct Reader {
    std::uint8_t const* p;
    std::size_t         n;

    [[nodiscard]] bool empty() const { return n == 0; }

    std::uint8_t u8() {
        if(n == 0) { return 0; }
        --n;
        return *p++;
    }

    std::uint16_t u16() { return static_cast<std::uint16_t>((u8() << 8) | u8()); }

    std::span<std::uint8_t const> take(std::size_t want) {
        auto const                          got = std::min(want, n);
        std::span<std::uint8_t const> const out{p, got};
        p += got;
        n -= got;
        return out;
    }
};

// A relative number: one byte of offset around an anchor, with a few
// escape values for "very far" so the wraparound and the out-of-window
// rejections are reachable without spending the whole budget on them.
// `plain` takes every code as an offset: -1 to -5 are the escapes' codes, and
// RCV.NXT - 1 is where a keepalive is sent.
std::uint32_t relative(std::uint32_t anchor,
                       std::uint8_t  code,
                       bool          plain) {
    auto const offset = anchor + static_cast<std::uint32_t>(static_cast<std::int8_t>(code));
    if(plain) { return offset; }
    switch(code) {
    case 0xff: return anchor + 0x7fffffff;
    case 0xfe: return anchor - 0x7fffffff;
    case 0xfd: return anchor + 70000;   // just past any window we offer
    case 0xfc: return anchor - 70000;
    case 0xfb: return 0;
    default:   return offset;
    }
}

// A segment's length: the first 224 codes as they are, the rest in steps of 46 octets up to a full segment, so a
// tiny segment and a full one are both one octet of input.
std::size_t length(std::uint8_t code) {
    if(code < 0xe0) { return code; }
    return std::min<std::size_t>(static_cast<std::size_t>(code - 0xdf) * 46U, 1460);
}

// The octet at sequence number `at` of a stream: SplitMix64's finaliser over the number, so that no stretch of a
// stream a script can send repeats, and an octet delivered at the wrong place is an octet of the wrong value.
// `salt` tells the two directions apart.
std::uint8_t streamByte(std::uint32_t at,
                        std::uint64_t salt) {
    std::uint64_t z = (static_cast<std::uint64_t>(at) ^ salt) + 0x9e37'79b9'7f4a'7c15ULL;
    z               = (z ^ (z >> 30U)) * 0xbf58'476d'1ce4'e5b9ULL;
    z               = (z ^ (z >> 27U)) * 0x94d0'49bb'1331'11ebULL;
    return static_cast<std::uint8_t>(z ^ (z >> 31U));
}

constexpr std::uint64_t peerStream = 0x7065'6572U;   // what the peer sends
constexpr std::uint64_t ourStream  = 0x6f75'7273U;   // what our application sends

[[noreturn]] void broken(char const* rule) {
    std::fprintf(stderr, "fuzz_tcp: %s\n", rule);
    __builtin_trap();
}

void put32(std::vector<std::byte>& out,
           std::uint32_t           value) {
    for(int shift = 24; shift >= 0; shift -= 8) {
        out.push_back(static_cast<std::byte>((value >> static_cast<unsigned>(shift)) & 0xffU));
    }
}

// RFC 7323 section 3.2, laid out as most stacks send it: two NOPs, then kind 8, length 10, TSval, TSecr.
void putTimestamps(std::vector<std::byte>& out,
                   std::uint32_t           value,
                   std::uint32_t           echo) {
    out.insert(out.end(), {std::byte{1}, std::byte{1}, std::byte{8}, std::byte{10}});
    put32(out, value);
    put32(out, echo);
}

// What the peer's SYN (or SYN-ACK) offers: start bits 2-4. Nothing at all keeps the plain SYN of the passive
// opens before the options were offered; an MSS goes with any option.
struct Offer {
    bool          sack{false};
    bool          timestamps{false};
    bool          windowScale{false};
    std::uint8_t  shift{0};
    std::uint32_t tsVal{0};
    std::uint32_t tsEcr{0};
};

std::vector<std::byte> synOptions(Offer const& offer,
                                  bool         mss) {
    std::vector<std::byte> out;
    if(mss || offer.sack || offer.timestamps || offer.windowScale) {
        auto const m = mssOption(1460);
        out.insert(out.end(), m.begin(), m.end());
    }
    if(offer.sack) {
        out.insert(out.end(), {std::byte{1}, std::byte{1}, std::byte{4}, std::byte{2}});
    }
    if(offer.timestamps) { putTimestamps(out, offer.tsVal, offer.tsEcr); }
    if(offer.windowScale) {
        out.insert(out.end(), {std::byte{1}, std::byte{3}, std::byte{3}, std::byte{offer.shift}});
    }
    return out;
}

// The MTUs a report names (op 14): none (RFC 1191 section 5: a router that predates the field, read as 576), the
// smallest a host must take (RFC 791: 68), some between, and one larger than the link's, which reduces nothing.
constexpr std::array<std::uint16_t, 8> tooBigMtus{0, 68, 296, 576, 1006, 1280, 1400, 9000};

// The largest datagram of ours a report of `mtu` leaves (RFC 1191 section 6.4: "it should not send datagrams that
// would be larger than this"), as the stack reads one (Tcp::onPathMtu): no MTU, or one below the 68 octets every
// path carries, as 576 (minIpv4Mtu), and never a segment shorter than minProbeMss - a forged report must not
// throttle a connection into uselessness - behind its 40 octets of headers.
[[nodiscard]] std::uint32_t datagramAfter(std::uint16_t mtu) {
    std::uint32_t const path = mtu < 68 ? 576U : mtu;
    return std::max<std::uint32_t>(path, 216U + 40U);
}

// An ICMP Destination Unreachable, Fragmentation Needed and DF Set (RFC 1191 section 4: type 3, code 4, the next-hop
// MTU in octets 6 and 7, then the header of our datagram and the first eight octets of its TCP header), from the
// peer's side of the link to us: the report quotes a segment of ours from `localPort` with `seq`.
std::vector<std::byte> tooBig(std::uint16_t localPort,
                              std::uint32_t seq,
                              std::uint16_t mtu) {
    std::vector<std::byte> icmp(8 + 20 + 8, std::byte{0});
    icmp[0] = std::byte{3};
    icmp[1] = std::byte{4};
    storeBigEndian<std::uint16_t>(icmp, 6, mtu);
    auto const quote = std::span<std::byte>{icmp}.subspan(8);
    quote[0]         = std::byte{0x45};
    storeBigEndian<std::uint16_t>(quote, 2, 1500);
    quote[8] = std::byte{64};
    quote[9] = static_cast<std::byte>(std::to_underlying(IpProto::tcp));
    std::ranges::copy(ourIp.octets, quote.begin() + 12);
    std::ranges::copy(peerIp.octets, quote.begin() + 16);
    storeBigEndian<std::uint16_t>(quote, 20, localPort);
    storeBigEndian<std::uint16_t>(quote, 22, peerPort);
    storeBigEndian<std::uint32_t>(quote, 24, seq);
    storeBigEndian<std::uint16_t>(icmp, 2, ipChecksum(std::span<std::byte const>{icmp}));

    std::vector<std::byte> frame(14 + 20 + icmp.size(), std::byte{0});
    std::ranges::copy(NetFuzz::FuzzConfig::mac.octets, frame.begin());
    std::ranges::copy(peerMac.octets, frame.begin() + 6);
    storeBigEndian<std::uint16_t>(frame, 12, 0x0800);
    auto const ip = std::span<std::byte>{frame}.subspan(14);
    ip[0]         = std::byte{0x45};
    storeBigEndian<std::uint16_t>(ip, 2, static_cast<std::uint16_t>(20 + icmp.size()));
    ip[8] = std::byte{64};
    ip[9] = static_cast<std::byte>(std::to_underlying(IpProto::icmp));
    std::ranges::copy(peerIp.octets, ip.begin() + 12);
    std::ranges::copy(ourIp.octets, ip.begin() + 16);
    storeBigEndian<std::uint16_t>(ip, 10, ipChecksum(std::span<std::byte const>{ip}.first(20)));
    std::ranges::copy(icmp, ip.begin() + 20);
    return frame;
}

template<typename Conn>
void invariants(Conn const& c) {
    // SND.UNA <= SND.NXT always; the send ring holds exactly the unacked bytes
    // plus what has not gone out yet, never fewer than are in flight.
    if(c.state != TcpState::closed) {
        std::uint32_t const inFlight = c.sndNxt - c.sndUna;
        if(inFlight > 0x7fffffffU) { __builtin_trap(); }
        if(c.state != TcpState::synSent && c.state != TcpState::synReceived
           && inFlight > c.tx.size() + 2 /* SYN and FIN */)
        {
            __builtin_trap();
        }
        // Let go of by the application (Tcp::release), it keeps nothing to be read: no packet, no block.
        if(!c.used && (c.rx.retained() != 0 || c.rx.blocksHeld() != 0)) {
            broken("a connection nobody reads kept a packet or a block in its receive queue");
        }
        return;
    }
    // A closed connection keeps nothing of its send queue: an orderly close ends with everything acknowledged, an
    // abort purges it (Tcp::abort -> TcpConnection::abortBuffers, as Linux's tcp_done_with_error purges the write
    // queue), whoever holds the handle. An aborted one keeps no reservation either, and of the arena no more blocks
    // than the octets it received and the application has not read lie in: a run that starts inside its first
    // block. Without an arena the block counts are zero.
    if(!c.tx.empty()) { broken("a closed connection kept octets in its send queue"); }
    if(!c.aborted()) { return; }
    if(c.arenaBlocksHeld() != c.rx.blocksHeld() || c.holdsReservation()) {
        broken("an aborted connection kept send blocks or a reservation");
    }
    constexpr std::size_t block  = NetFuzz::FuzzTraits::tcpArenaBlockBytes;
    std::size_t const     unread = c.rx.size();
    if(c.rx.blocksHeld() > (unread == 0 ? 0 : (unread + 2 * block - 2) / block)) {
        broken("an aborted connection holds arena blocks no unread octet lies in");
    }
}

// RFC 9293 section 3.8.3, the user timeout: it counts from the last moment the watched connection owed the peer
// nothing - established or CLOSE-WAIT, nothing in flight (up to the highest octet sent, which a path-MTU report leaves
// ahead of SND.NXT), nothing queued behind a shut window. A step that ends so had its last service start the clock
// afresh (Tcp::withinUserTimeout); a close by the timeout sooner than the timeout after it came early, a quiet spell
// before the data counted against the data. The close the step's segment is excused for (conduct's `closedByATimer`)
// is judged here.
struct OwedNothing {
    std::uint32_t                        iss{};
    std::optional<FuzzClock::time_point> at{};

    template<typename Conn>
    void note(Conn const&           c,
              FuzzClock::time_point now) {
        if(c.iss.value() != iss) {
            iss = c.iss.value();
            at.reset();
        }
        bool const sending  = c.state == TcpState::established || c.state == TcpState::closeWait;
        bool const inFlight = c.sndNxt != c.sndUna || seqGt(c.sndMax, c.sndUna);
        if(sending && !inFlight && !(c.sndWnd == 0 && c.tx.size() != 0)) { at = now; }
    }

    template<typename Conn>
    void judge(Conn const&           c,
               bool                  closedByTheTimeout,
               FuzzClock::time_point now) const {
        if(closedByTheTimeout && c.iss.value() == iss && at
           && now - *at < NetFuzz::FuzzTraits::tcpUserTimeout)
        {
            broken(
              "the user timeout closed a connection that owed nothing a timeout before (RFC 9293 "
              "section 3.8.3)");
        }
    }
};

// RFC 9293 section 3.8.4: a keepalive gives up on a peer only after its probes went unanswered - here
// tcpKeepaliveIdle of silence, then tcpKeepaliveProbes probes tcpKeepaliveInterval apart (Tcp::keepalive), the
// silence counted from the last segment of the peer the connection took (Tcp::heard). Judged from the wire, not from
// the stack's record of it: the time of the last segment the stack had to take - an acknowledgement alone, at the
// RCV.WUP the wire shows and of everything the wire shows sent (RFC 9293 section 3.10.7.4: acceptable, its
// acknowledgement too), with the peer's own timestamp when they agreed them (never behind TS.Recent while no
// timestamp of the script's raw options was sent: RFC 7323 section 5.3), and every frame of the run on the wire (a
// frame the link refused may have moved SND.NXT past what the wire shows). A close by the keepalive sooner than
// idle + probes x interval after it gave up on a peer that had answered.
struct KeptAlive {
    std::uint32_t                        iss{};
    std::optional<FuzzClock::time_point> takenAt{};

    template<typename Conn>
    void taken(Conn const&           c,
               FuzzClock::time_point now) {
        iss     = c.iss.value();
        takenAt = now;
    }

    template<typename Conn>
    void judge(Conn const&           c,
               bool                  closedByTheKeepalive,
               FuzzClock::time_point now) const {
        using Traits = NetFuzz::FuzzTraits;
        if(closedByTheKeepalive && c.iss.value() == iss && takenAt
           && now - *takenAt < Traits::tcpKeepaliveIdle
                                 + Traits::tcpKeepaliveProbes * Traits::tcpKeepaliveInterval)
        {
            broken("the keepalive gave up before its probes were spent (RFC 9293 section 3.8.4)");
        }
    }
};

// A connection the application let go of, in FIN-WAIT-2: every octet of ours and our FIN are acknowledged, and nobody
// reads what the peer still sends. It holds its slot for Traits::tcpFinWait2 at most, whatever the peer sends
// (Tcp::processSegment) - counted from the end of the step that first shows it so, which is no earlier than its
// wait began - and no longer than until a new connection needs it: none is refused beside one (Tcp::alloc). That takes
// a full table, which only this target's own sizing reaches, four slots: a device's has twenty, more than a script
// opens.
class Deserted {
public:
    using Tcp = decltype(NetFuzz::NullLink{}.stack.tcp);

    template<typename Conn>
    [[nodiscard]] static bool is(Conn const& c) {
        return c.state == TcpState::finWait2 && !c.used;
    }

    // At the end of a step; `refused`: the connections refused so far.
    void judge(Tcp const&            tcp,
               std::size_t           refused,
               FuzzClock::time_point now) {
        for(std::size_t i = 0; i < slots_.size(); ++i) {
            auto const& c    = tcp.conns[i];
            auto&       slot = slots_[i];
            if(!is(c)) {
                slot.since.reset();
            } else if(!slot.since || slot.iss != c.iss.value()) {
                slot = {.iss = c.iss.value(), .since = now};
            } else {
                if(now - *slot.since > NetFuzz::FuzzTraits::tcpFinWait2) {
                    broken("a connection nobody holds stayed in FIN-WAIT-2 past its wait");
                }
                if(refused != refused_) {
                    broken("a connection was refused beside one in FIN-WAIT-2 that nobody holds");
                }
            }
        }
        refused_ = refused;
    }

private:
    struct Slot {
        std::uint32_t                        iss{};
        std::optional<FuzzClock::time_point> since{};
    };

    std::array<Slot, NetFuzz::FuzzTraits::tcpConnections> slots_{};
    std::size_t                                           refused_{};
};

// RFC 5961 section 7 as this stack has it (Tcp::sendChallengeAck, Tcp::answerUnacceptable, Tcp::processHalfOpen):
// one answer of the limited kind - a challenge ACK, or the acknowledgement of a segment that is not acceptable and
// carries nothing (or a SYN) - a connection, and a handshake in the backlog, each tcpOutOfWindowAckInterval: Linux's
// last_oow_ack_time, the request's own in tcp_check_req, never a budget the connections share (CVE-2016-5696). An
// answer held back (tcp_challenge_acks_skipped, tcp_out_of_window_limited) needs one given less than the interval
// before, by the wire's clock: an acknowledgement without octets to the peer's port, or a step whose frames could
// not all go (the link refused them, the pool was empty - the turn spent all the same). And no two given within it to
// one connection or one handshake (by its ISS, as the stack's own counters say what each answer was). An ISS names
// no incarnation: the four-tuple closed and opened again at the same instant has the same one (RFC 6528's clock has
// not moved), and a fresh limit - so what was given is forgotten once a segment finds neither a connection nor a
// handshake. An answer a handshake held back does not leave all the same: it sends nothing else of that shape.
struct Limit {
    std::optional<FuzzClock::time_point> answeredAt{};

    struct Given {
        std::uint32_t         iss{};
        bool                  handshake{false};
        FuzzClock::time_point at{};
    };

    std::optional<Given> given{};

    [[nodiscard]] bool within(std::optional<FuzzClock::time_point> at,
                              FuzzClock::time_point                now) const {
        return at && now - *at < NetFuzz::FuzzTraits::tcpOutOfWindowAckInterval;
    }

    void heldBack(FuzzClock::time_point now) const {
        if(!within(answeredAt, now)) {
            broken(
              "an answer RFC 5961 section 7 limits was held back with none given within "
              "tcpOutOfWindowAckInterval");
        }
    }

    void gave(std::uint32_t         iss,
              bool                  handshake,
              FuzzClock::time_point now) {
        if(given && given->iss == iss && given->handshake == handshake
           && within(std::optional{given->at}, now))
        {
            broken(
              "two answers RFC 5961 section 7 limits to one connection within "
              "tcpOutOfWindowAckInterval");
        }
        given = Given{.iss = iss, .handshake = handshake, .at = now};
    }

    // How many acknowledgements without octets left to the peer's port in the step: the shape of every answer of
    // the limited kind.
    // `probe`: the sequence number of a keepalive probe the step sent (SND.NXT - 1, Tcp::keepalive), which is not
    // an answer of the limited kind although it has the shape.
    [[nodiscard]] static std::ptrdiff_t
    acknowledgements(std::vector<std::vector<std::byte>> const& frames,
                     std::uint16_t                              localPort,
                     std::optional<std::uint32_t>               probe = {}) {
        return std::ranges::count_if(frames, [&](auto const& frame) {
            auto const s = lastTcpSegment(frame);
            return s && s->sport == localPort && s->dport == peerPort
                && (s->flags & tcp_flag::ack) != 0
                && (s->flags & (tcp_flag::syn | tcp_flag::rst)) == 0 && s->payloadSize == 0
                && (!probe || s->seq != *probe);
        });
    }

    [[nodiscard]] static bool acknowledged(std::vector<std::vector<std::byte>> const& frames,
                                           std::uint16_t                              localPort,
                                           std::optional<std::uint32_t>               probe = {}) {
        return acknowledgements(frames, localPort, probe) != 0;
    }

    // After a step: an acknowledgement without octets to the peer's port left, a SYN-ACK sent again for a repeated
    // SYN (counted: the wire does not tell it from the timer's), or a frame could not go.
    void step(std::vector<std::vector<std::byte>> const& frames,
              std::uint16_t                              localPort,
              bool                                       answeredUnseen,
              FuzzClock::time_point                      now) {
        if(acknowledged(frames, localPort) || answeredUnseen) { answeredAt = now; }
    }
};

// F-RTO's liveness (RFC 5682 section 3.1, step 2b; a target built with NET_FUZZ_SHAPE_FRTO): the acknowledgement that
// takes step 2b - it acknowledges new data, the part of the flight the timeout sent again (SND.UNA at or past where
// the repair stands), not all of it (below RecoveryPoint), and the peer's window and the queue have room for new data
// past the flight - "transmit up to two new (previously unsent) segments and proceed to step 3", or, "If the TCP
// sender is not able to transmit any previously unsent data", "refrain from entering step 3 of this algorithm.
// Rather, continue with slow-start retransmissions following the conventional RTO recovery algorithm". So after that
// pass a connection in step 3 has its new data on the wire, past RecoveryPoint, whatever the link did: one that sent
// none waits for an acknowledgement nothing drew and reads the next one of the old flight as its verdict
// (forwardRtoUnlessSent in Tcp.hpp; Linux v6.12 tcp_xmit_recovery). And one that fell back sends its retransmission
// in that pass, unless the link refused frames in it or the pool was empty. The state before the step is the
// connection's (`before`); the decision is read off the state after it.
struct ForwardRtoLiveness {
    struct Before {
        bool          watched{false};
        std::uint32_t iss{};
        std::uint8_t  step{};
        std::uint32_t sndUna{};
        std::uint32_t repairNext{};
        std::uint32_t recover{};
    };

    template<typename Conn>
    [[nodiscard]] static Before note(Conn const& connection) {
        if constexpr(NetFuzz::FuzzTraits::tcpForwardRto) {
            return Before{.watched    = connection.state != TcpState::closed,
                          .iss        = connection.iss.value(),
                          .step       = connection.recovery.forwardStep,
                          .sndUna     = connection.sndUna.value(),
                          .repairNext = connection.repairNext.value(),
                          .recover    = connection.recover.value()};
        } else {
            (void)connection;
            return Before{};
        }
    }

    // After the step: `frames` what it sent, `refused` whether frames could not all go.
    template<typename Conn>
    static void judge(Before const&                              before,
                      Conn const&                                connection,
                      std::vector<std::vector<std::byte>> const& frames,
                      std::uint16_t                              localPort,
                      bool                                       refused) {
        if constexpr(NetFuzz::FuzzTraits::tcpForwardRto) {
            if(!before.watched || before.step != 2 || connection.iss.value() != before.iss) {
                return;
            }
            Seq const  una{connection.sndUna};
            bool const newlyAcked = seqGt(una, Seq{before.sndUna});
            auto const flight     = connection.sndNxt - connection.sndUna;
            bool const roomForNew = connection.tx.size() > flight && connection.sndWnd > flight;
            bool const tookStep3  = connection.recovery.forwardStep == 3;
            bool const fellBack   = connection.recovery.forwardStep == 0 && newlyAcked
                                 && !seqLt(una, Seq{before.repairNext})
                                 && seqLt(una, Seq{before.recover}) && roomForNew;
            if(!tookStep3 && !fellBack) { return; }
            // Step 3's new data starts at RecoveryPoint, SND.NXT when step 2b took the acknowledgement.
            Seq const  newFrom{connection.recover};
            bool const sentNew
              = std::ranges::any_of(frames, [&](std::vector<std::byte> const& frame) {
                    auto const s = lastTcpSegment(frame);
                    return s && s->sport == localPort && s->dport == peerPort && s->payloadSize != 0
                        && !seqLt(Seq{s->seq}, newFrom);
                });
            bool const sent = std::ranges::any_of(frames, [&](std::vector<std::byte> const& frame) {
                auto const s = lastTcpSegment(frame);
                return s && s->sport == localPort && s->dport == peerPort
                    && (s->payloadSize != 0 || (s->flags & tcp_flag::fin) != 0);
            });
            if(tookStep3 && !sentNew) {
                broken(
                  "F-RTO waits in step 3 with no new data sent (RFC 5682 section 3.1, step 2b)");
            }
            if(fellBack && !sent && !refused) {
                broken(
                  "F-RTO step 2b fell back to the repair and sent nothing (RFC 5682 section 3.1)");
            }
        } else {
            (void)before;
            (void)connection;
            (void)frames;
            (void)localPort;
            (void)refused;
        }
    }
};

// The states in which a segment goes through RFC 9293 section 3.10.7.4's sequence check, its RST and SYN checks
// and its ACK check as a synchronized connection - TIME-WAIT has its own handling here and is judged apart.
[[nodiscard]] bool synchronizedState(TcpState state) {
    return state == TcpState::established || state == TcpState::finWait1
        || state == TcpState::finWait2 || state == TcpState::closeWait || state == TcpState::closing
        || state == TcpState::lastAck;
}

// Ranges of sequence numbers, [left, right).
using Ranges = std::vector<std::pair<std::uint32_t, std::uint32_t>>;

// What the wire shows of the connection the script's segments go to (the peer's port to `localPort`): one
// incarnation at a time - our SYN or SYN-ACK starts one, unless it repeats the last (the same ISS answering the same
// SYN: a SYN-ACK for another SYN of the four-tuple may have the same ISS, RFC 6528's clock not having moved). The
// stack says when one ends, and when one began whose SYN the link refused (settle()). Everything else here is read
// off the frames we sent.
struct Wire {
    bool          known{false};
    std::uint32_t iss{};
    std::uint32_t answers{};   // the acknowledgement on that SYN-ACK; nothing on our own SYN
    // Past every octet, SYN and FIN sent: SND.MAX as the wire shows it.
    std::uint32_t highestSent{};
    bool          haveTsVal{false};
    std::uint32_t tsVal{};   // the last TSval sent
    bool          haveEdge{false};
    // The right edge of the receive window as last offered: the acknowledgement plus the scaled window.
    std::uint32_t edge{};
    // The window field last sent (0xffff until one was).
    std::uint16_t window{0xffff};
    // The largest window the stack took from the peer: what RFC 9293 section 3.10.7.4 calls MAX.SND.WND, never
    // more than it (it is read off the stack's SND.WND after every step).
    std::uint32_t mostPeerWindow{};
    // The peer's data SACK blocks reported and no acknowledgement has passed yet: what the peer takes as held
    // (reneged()).
    Ranges told{};
    // The acknowledgement on the last segment with the ACK bit sent for this incarnation (a RST's aside): RCV.NXT as
    // the peer last heard it - RCV.WUP, the first step's left edge (Linux's rcv_wup, Tcp::acceptability), read off
    // the wire and not off the stack, so that a stack that moves its RCV.WUP wrongly is judged by the real one.
    bool          haveAck{false};
    std::uint32_t lastAck{};
    // The largest datagram a path-MTU report this incarnation took leaves it (datagramAfter): none before one.
    std::optional<std::uint32_t> mostDatagram{};
};

// Before a segment of the script: the connection it is addressed to, as the stack has it.
template<typename Stats>
struct Before {
    bool          found{false};
    TcpState      state{};
    std::uint32_t rcvNxt{};
    // RCV.WUP: RCV.NXT as the stack's last acknowledgement had it, the first step's left edge (Tcp::acceptability).
    std::uint32_t rcvWup{};
    std::uint32_t sndUna{};
    // The stack's highest sent: SND.NXT, or SND.MAX above it after a path-MTU rewind.
    std::uint32_t highestSent{};
    bool          timestamps{false};
    std::size_t   room{};
    // RCV.WND as the stack counts it: the room in its ring, or more where the right edge it last offered lies further
    // (RFC 9293 section 3.8.6, SHLD-14; Tcp::receiveWindow).
    std::uint32_t window{};
    std::uint32_t sndWnd{};
    bool          haveRecent{false};
    std::uint32_t tsRecent{};
    // When the peer was last heard, in the clock's ticks: what holds the keepalive back (Tcp::heard).
    std::int64_t lastHeard{};
    // Where SACK is agreed and data is parked beyond RCV.NXT: the right edge of the right-most SACK block, the furthest
    // end of that data (TcpOutOfOrder::collectSackBlocks reports it from there, the newest blocks first) - one past a
    // FIN kept with it, which takes a sequence number (Linux's end_seq).
    std::optional<std::uint32_t> sackEdge{};
    Stats                        stats{};
};

// The application's reading of `c`, and its writing: for one incarnation of the slot at a time (its ISS and
// ports), the sequence number of the next octet it reads and of the next one it queues.
struct Application {
    bool          known{false};
    std::uint32_t iss{};
    std::uint16_t localPort{};
    std::uint16_t remotePort{};
    bool          reading{false};
    std::uint32_t nextRead{};
    std::uint32_t queued{};   // octets the send ring took in this incarnation
};

template<typename Conn>
void follow(Application& app,
            Conn const&  c) {
    if(c.state == TcpState::closed || !app.known || app.iss != c.iss.value()
       || app.localPort != c.localPort || app.remotePort != c.remotePort)
    {
        app = Application{.known      = c.state != TcpState::closed,
                          .iss        = c.iss.value(),
                          .localPort  = c.localPort,
                          .remotePort = c.remotePort};
    }
}

// The octets the application was handed are the peer's, from the sequence number it had read up to. Where the
// receive queue begins is checked too: RCV.NXT less what the queue holds (and less the peer's FIN, which takes a
// number and no octet) is where the application stopped reading, or an octet was lost or invented between them.
template<typename Conn>
void checkRead(Application&               app,
               Conn const&                c,
               std::span<std::byte const> got,
               std::size_t                queuedBefore) {
    // Before the peer's SYN there is no RCV.NXT to say where its stream begins.
    if(!app.known || c.state == TcpState::synSent) { return; }
    std::uint32_t const begins
      = c.rcvNxt.value() - static_cast<std::uint32_t>(queuedBefore) - (c.peerClosed ? 1U : 0U);
    if(!app.reading) {
        app.reading  = true;
        app.nextRead = begins;
    } else if(app.nextRead != begins) {
        broken("the receive queue does not begin where the application stopped");
    }
    for(std::size_t i = 0; i < got.size(); ++i) {
        if(std::to_integer<std::uint8_t>(got[i])
           != streamByte(app.nextRead + static_cast<std::uint32_t>(i), peerStream))
        {
            broken("the application read an octet the peer did not send there");
        }
    }
    app.nextRead += static_cast<std::uint32_t>(got.size());
}

// After a step: the incarnation the stack has for the four-tuple - the connection, or the handshake in the
// backlog - is the one the wire record is about. None: the record ends with it. Another than the record's: it began
// with frames the link refused, and the record starts over from what the stack says it sent.
template<typename Stack>
void settle(Stack&        stack,
            Wire&         wire,
            std::uint16_t localPort) {
    auto const* conn = findConn(stack, peerPort, localPort);
    auto const* half = findHalfOpen(stack, peerPort, localPort);
    if(conn == nullptr && half == nullptr) {
        wire = Wire{};
        return;
    }
    std::uint32_t const iss     = conn != nullptr ? conn->iss.value() : half->iss.value();
    std::uint32_t const answers = conn != nullptr ? wire.answers : (half->irs + 1U).value();
    if(!wire.known || wire.iss != iss || (conn == nullptr && wire.answers != answers)) {
        wire = Wire{.known = true, .iss = iss, .answers = answers, .highestSent = iss + 1U};
    }
}

// The SACK blocks of a segment, in order (RFC 2018 section 3: kind 5, length 2 + 8 a block, the left edge and the one
// past the right).
Ranges sackBlocks(std::vector<std::byte> const& frame,
                  WireSegment const&            s) {
    Ranges                           blocks;
    std::span<std::byte const> const bytes{frame};
    std::size_t const                optionsEnd = s.payloadAt;
    for(std::size_t at = s.payloadAt - (s.dataOffset - 20U); at < optionsEnd;) {
        auto const kind = std::to_integer<std::uint8_t>(bytes[at]);
        if(kind == 0) { break; }
        if(kind == 1) {
            ++at;
            continue;
        }
        if(at + 1 >= optionsEnd) { break; }
        auto const size = std::to_integer<std::size_t>(bytes[at + 1]);
        if(size < 2 || at + size > optionsEnd) { break; }
        if(kind == 5) {
            for(std::size_t edge = at + 2; edge + 8 <= at + size; edge += 8) {
                blocks.emplace_back(loadBigEndian<std::uint32_t>(bytes, edge),
                                    loadBigEndian<std::uint32_t>(bytes, edge + 4));
            }
        }
        at += size;
    }
    return blocks;
}

// RFC 2018 section 8 allows a receiver to give up data a SACK block reported; this stack promises never to
// (TcpOutOfOrder.hpp, OooBlock::told), and the peer pays for it - Linux sees the acknowledgement stop at or inside
// data it marked as held (TcpExt.TCPSACKReneging) and sends all it sent again after a timeout. A block reports data
// held as the peer reads it: Linux takes every block whose left edge lies above SND.UNA - a D-SACK (RFC 2883) too,
// whose octets above SND.UNA it marks as held as well (tcp_sacktag_one) - and none at or below it
// (tcp_is_sackblock_valid). The one exception the stack makes is the end of a hold (Tcp::holdEnds, RFC 6675 section
// 5.1): the step in which it gives in (tcp_rx_hold_abandoned) takes back what was reported before it. Past the
// peer's FIN nothing is data any more. Whether the acknowledgement `s` stops at or inside reported data; the blocks
// it carries are recorded.
[[nodiscard]] bool reneged(Wire&                         wire,
                           std::vector<std::byte> const& frame,
                           WireSegment const&            s) {
    bool stopsInside = false;
    for(auto const& [left, right] : wire.told) {
        stopsInside = stopsInside || s.ack - left < right - left;
    }
    std::erase_if(wire.told,
                  [&](auto const& range) { return seqGeq(Seq{s.ack}, Seq{range.second}); });
    for(auto const& [left, right] : sackBlocks(frame, s)) {
        if(seqGt(Seq{left}, Seq{s.ack}) && seqLt(Seq{left}, Seq{right})) {
            wire.told.emplace_back(left, right);
        }
    }
    return stopsInside;
}

// Every frame of a step, judged and folded into what the wire shows. Returns whether an acknowledgement of the
// watched connection left. `gaveIn`: a hold ended in the step (reneged()).
template<typename Stack>
bool observe(Stack&                                     stack,
             std::vector<std::vector<std::byte>> const& frames,
             Wire&                                      wire,
             std::uint16_t                              localPort,
             bool                                       gaveIn = false) {
    bool        acked = false;
    auto const* conn  = findConn(stack, peerPort, localPort);
    if(gaveIn || (conn != nullptr && conn->peerClosed)) { wire.told.clear(); }
    for(auto const& frame : frames) {
        auto const s = lastTcpSegment(frame);
        if(!s) { continue; }
        bool const syn = (s->flags & tcp_flag::syn) != 0;
        bool const rst = (s->flags & tcp_flag::rst) != 0;
        bool const fin = (s->flags & tcp_flag::fin) != 0;
        bool const ack = (s->flags & tcp_flag::ack) != 0;
        // What our application wrote, on whichever connection it went out: the octet at each sequence number.
        if(!rst) {
            for(std::size_t i = 0; i < s->payloadSize; ++i) {
                if(std::to_integer<std::uint8_t>(frame[s->payloadAt + i])
                   != streamByte(s->seq + static_cast<std::uint32_t>(i), ourStream))
                {
                    broken("an octet sent is not the one the application wrote there");
                }
            }
        }
        if(s->sport != localPort || s->dport != peerPort) { continue; }
        std::uint32_t const answers = ack ? s->ack : 0U;
        if(syn && (!wire.known || s->seq != wire.iss || answers != wire.answers)) {
            wire
              = Wire{.known = true, .iss = s->seq, .answers = answers, .highestSent = s->seq + 1U};
        }
        if(!wire.known) { continue; }
        // RFC 7323 section 5.4: PAWS "puts a strong monotonicity requirement on the sender's timestamp clock" - a
        // segment stamped earlier than the one before it is dropped by the peer as an old duplicate.
        if(s->hasTimestamps) {
            if(wire.haveTsVal && seqLt(Seq{s->tsVal}, Seq{wire.tsVal})) {
                broken("a timestamp went back (RFC 7323 section 5.4)");
            }
            wire.haveTsVal = true;
            wire.tsVal     = s->tsVal;
        }
        // RFC 1191 section 6.4: after a report the connection took, nothing larger than the path carries - the
        // segments sent again from SND.UNA too (Tcp::onPathMtu rewinds; it built them at the old size).
        if(wire.mostDatagram && 20U + s->dataOffset + s->payloadSize > *wire.mostDatagram) {
            broken("a segment larger than the path MTU a report gave (RFC 1191 section 6.4)");
        }
        if(rst) { continue; }
        Seq const end = Seq{s->seq} + static_cast<std::uint32_t>(s->payloadSize) + (syn ? 1U : 0U)
                      + (fin ? 1U : 0U);
        if(seqGt(end, Seq{wire.highestSent})) { wire.highestSent = end.value(); }
        if(!ack) { continue; }
        wire.haveAck = true;
        wire.lastAck = s->ack;
        if(!syn && reneged(wire, frame, *s)) {
            broken("reneging: an acknowledgement at or inside reported data (RFC 2018 section 8)");
        }
        acked       = true;
        wire.window = s->window;
        // A SYN's window is never scaled; after it, the shift the handshake agreed (RFC 7323 section 2.2). A
        // segment of a handshake still in the backlog has no connection to say which: not judged.
        if(!syn && conn == nullptr) { continue; }
        std::uint8_t const shift = syn || !conn->wscaleOk ? std::uint8_t{0} : conn->rcvShift;
        Seq const          edge  = Seq{s->ack} + (static_cast<std::uint32_t>(s->window) << shift);
        // RFC 9293 section 3.8.6 (SHLD-14): the right edge does not move left; this stack holds itself to it
        // (Tcp::receiveWindow). A scaled window is rounded down, which may take back less than one unit of the
        // scale (RFC 7323 section 2.4).
        if(wire.haveEdge && seqLt(edge + ((1U << shift) - 1U), Seq{wire.edge})) {
            broken("the receive window's right edge moved left (RFC 9293 section 3.8.6)");
        }
        if(!wire.haveEdge || seqGt(edge, Seq{wire.edge})) { wire.edge = edge.value(); }
        wire.haveEdge = true;
    }
    if(conn != nullptr) { wire.mostPeerWindow = std::max(wire.mostPeerWindow, conn->sndWnd); }
    // RCV.WUP is the acknowledgement last put on the wire (Tcp::emit), or IRS + 1 the moment the handshake gives it
    // (promote, processSynSent): a segment that ends behind it is refused, one that ends at it or after is taken
    // for its acknowledgement, so one moved where no acknowledgement went refuses what the peer may send, or takes
    // what it may not.
    if(conn != nullptr && wire.known && wire.haveAck && conn->iss.value() == wire.iss
       && conn->state != TcpState::synSent && conn->state != TcpState::closed
       && conn->rcvWup.value() != wire.lastAck)
    {
        broken(
          "RCV.WUP is not the acknowledgement last sent (Linux's rcv_wup, RFC 9293 section "
          "3.10.7.4)");
    }
    settle(stack, wire, localPort);
    return acked;
}

// What a segment of the script draws, judged against the state the stack had before it, and the wire then (RFC 9293
// section 3.10.7.4). `acked`: an acknowledgement left in the step; `excused`: one could not, and the stack said so -
// the link refused it or the pool was empty (tcp_segments_refused, packet_pool_exhausted), or the connection had given
// an answer of the limited kind a moment before (RFC 5961 section 7: tcp_challenge_acks_skipped,
// tcp_out_of_window_limited; whether it had is judged apart, by Limit). `closedByATimer`: the keepalive or the user
// timeout gave up in the step's own service, after the segment - a close the segment is not to be blamed for.
template<typename Stats,
         typename Conn>
void conduct(Before<Stats> const& before,
             Stats const&         after,
             Conn const*          now,
             Wire const&          wire,
             std::uint8_t         flags,
             std::uint32_t        seq,
             std::uint32_t        ack,
             std::size_t          length,
             bool                 timestamped,
             bool                 acked,
             bool                 refusing,
             bool                 closedByATimer) {
    if(!before.found) { return; }
    bool const excused = refusing || after.tcpSegmentsRefused != before.stats.tcpSegmentsRefused
                      || after.packetPoolExhausted != before.stats.packetPoolExhausted
                      || after.tcpChallengeAcksSkipped != before.stats.tcpChallengeAcksSkipped
                      || after.tcpOutOfWindowLimited != before.stats.tcpOutOfWindowLimited;
    bool const rst     = (flags & tcp_flag::rst) != 0;
    bool const syn     = (flags & tcp_flag::syn) != 0;
    bool const fin     = (flags & tcp_flag::fin) != 0;
    bool const open    = now != nullptr && now->state != TcpState::closed;
    Seq const  rcvNxt{before.rcvNxt};
    auto const occupies = static_cast<std::uint32_t>(length) + (fin ? 1U : 0U);
    // RFC 7323 section 5.3, R1, as Linux answers it (tcp_validate_incoming, tcp_disordered_ack_check: "Old ACK are
    // common ... do not send a dupack"): an acknowledgement alone from behind RCV.NXT that PAWS refused goes
    // unanswered (Tcp::pawsReject).
    bool const oldAckByPaws = after.tcpPawsDropped != before.stats.tcpPawsDropped && occupies == 0
                           && (flags & tcp_flag::ack) != 0 && !syn && seqLt(Seq{seq}, rcvNxt);
    bool const answered     = acked || excused || oldAckByPaws;

    if(!synchronizedState(before.state)) { return; }

    if(rst) {
        // The three checks of an RFC 5961 stack: exactly at RCV.NXT the connection MUST be reset; elsewhere in
        // the window it MUST be challenged and dropped; outside it, dropped. And Linux's fourth, which this stack
        // took (tcp_validate_incoming): at the right edge of the right-most SACK block it is reset too, where the first
        // step takes a segment without octets - RCV.NXT + RCV.WND at most (tcp_sequence).
        if(seq == before.rcvNxt) {
            if(open) {
                broken("a reset at RCV.NXT left the connection open (RFC 5961 section 3.2)");
            }
            return;
        }
        if(before.sackEdge && seq == *before.sackEdge && Seq{seq} - rcvNxt <= before.window) {
            if(open) {
                broken(
                  "a reset at the right edge of the right-most SACK block left the connection open "
                  "(Linux's tcp_validate_incoming)");
            }
            return;
        }
        if(!open && !closedByATimer) {
            broken("a reset off RCV.NXT closed the connection (RFC 5961 section 3.2)");
        }
        // The window a reset is challenged in is Linux's tcp_sequence (Tcp::resetInWindow): from RCV.WUP - the
        // acknowledgement last on the wire - to the right edge last offered, both ends in. The wire's edge is no
        // further than the stack's (Tcp::receiveWindow takes the room it has), and once RCV.NXT has passed it the
        // window the wire shows is empty: the bare modular test then spans the whole sequence space less the
        // overrun, and a reset 2^31 - 1 ahead, rightly dropped, read as one in the window.
        Seq const  wup{wire.haveAck ? wire.lastAck : before.rcvWup};
        bool const inWindow = wire.haveEdge && seqLeq(rcvNxt, Seq{wire.edge}) && seqLeq(wup, rcvNxt)
                           && seqGeq(Seq{seq}, wup) && seqLeq(Seq{seq}, Seq{wire.edge});
        if(inWindow && !answered) {
            broken("a reset in the window drew no challenge ACK (RFC 5961 section 3.2)");
        }
        return;
    }
    if(syn) {
        // RFC 5961 section 4.2 as RFC 9293 section 3.10.7.4 has it: a SYN on a synchronized connection, whatever
        // its sequence number, draws a challenge ACK and changes nothing.
        if(!open && !closedByATimer) {
            broken("a SYN closed a synchronized connection (RFC 5961 section 4.2)");
        }
        if(!answered) { broken("a SYN drew no challenge ACK (RFC 5961 section 4.2)"); }
        return;
    }

    // The first step of section 3.10.7.4: a segment none of whose sequence numbers lies in the receive window (table
    // 6) is not acceptable - "an acknowledgment should be sent in reply ... After sending the acknowledgment, drop
    // the unacceptable segment and return": nothing it carries is used, its acknowledgement, its window and its
    // timestamp neither, and it is answered. A segment without any is judged by its SEG.SEQ, and may stand at the
    // right edge itself, as BSD and Linux have it (this stack chose that: Tcp::acceptability). The left edge is
    // Linux's too, RCV.WUP - RCV.NXT as the last acknowledgement sent had it: a segment that ends there or after it
    // (its FIN counted) is a repeat trimmed to nothing, and its acknowledgement is taken (tcp_sequence; one that ends
    // at RCV.NXT judged below). With the window shut the RFC makes "special allowance
    // ... to accept valid ACKs": what reaches RCV.NXT is not judged here, as if the window were one octet. Before the
    // stack asked this, the acknowledgement of a segment far outside the window moved SND.UNA. A timestamp-agreed
    // connection may drop a segment without one silently (RFC 7323 section 3.2).
    {
        std::uint32_t const window = std::max(before.window, 1U);
        Seq const           rcvWup{wire.haveAck ? wire.lastAck : before.rcvWup};
        bool const          inside
          = occupies == 0 ? Seq{seq} - rcvWup <= (rcvNxt - rcvWup) + before.window
                          : seqGeq(Seq{seq} + occupies, rcvWup) && seqLt(Seq{seq}, rcvNxt + window);
        if(!inside && open) {
            if(now->sndUna.value() != before.sndUna || now->sndWnd != before.sndWnd) {
                broken(
                  "a segment outside the receive window moved SND.UNA or SND.WND (RFC 9293 section "
                  "3.10.7.4)");
            }
            if(now->rcvNxt.value() != before.rcvNxt
               || after.tcpOutOfOrderParked != before.stats.tcpOutOfOrderParked)
            {
                broken(
                  "a segment outside the receive window was taken (RFC 9293 section 3.10.7.4)");
            }
            // But a repeat of octets the stack holds, sent again because its acknowledgement was lost, records its
            // TSval though it ends behind RCV.WUP - cut shorter than the original (RFC 7323 section 4.3 rule (2),
            // appendix H (f)(1); Tcp::recordRepeat): with octets, the ACK bit and an acceptable acknowledgement (RFC
            // 5961 section 5.2), SEG.SEQ at most one segment behind RCV.WUP, and not backwards (from a TS.Recent of
            // 0 nothing is: Linux's tcp_paws_check, Tcp::olderThan) - and a timestamp of its own: one without the
            // option has no TSval to record.
            Seq const  lowest{before.sndUna - std::max<std::uint32_t>(now->sndWndMax, 1U)};
            bool const repeatRecords = timestamped && length != 0 && (flags & tcp_flag::ack) != 0
                                    && rcvWup - Seq{seq} <= NetFuzz::FuzzTraits::tcpMss
                                    && Seq{ack} - lowest <= Seq{before.highestSent} - lowest
                                    && (!before.haveRecent || before.tsRecent == 0
                                        || seqGeq(now->ts.recent, Seq{before.tsRecent}));
            if(now->ts.haveRecent
               && (!before.haveRecent || now->ts.recent.value() != before.tsRecent)
               && !repeatRecords)
            {
                broken(
                  "a segment outside the receive window set TS.Recent (RFC 7323 section 5.3, R2)");
            }
            // Nor is it word from the peer: it does not hold the keepalive back. RFC 9293 section 3.8.4 (MUST-26)
            // counts the silence from what was received; this stack from what it took (Tcp::heard), as Linux moves
            // rcv_tstamp in tcp_ack only - a peer answering only with segments it refuses is given up.
            if(now->lastHeard.time_since_epoch().count() != before.lastHeard) {
                broken("a segment outside the receive window held the keepalive back (Tcp::heard)");
            }
            if(!(before.timestamps && !timestamped) && !answered) {
                broken(
                  "a segment outside the receive window was not acknowledged (RFC 9293 section "
                  "3.10.7.4)");
            }
        }
    }
    // The fifth step: "if the ACK bit is off, drop the segment and return" - an acceptable segment without it has
    // nothing used: its octets, its FIN (RCV.NXT stays, nothing is parked) and its timestamp neither. Taken, it was
    // blind injection without even an acknowledgement to guess (RFC 5961 section 5.2 asks one of a segment that has
    // it), and its TSval as TS.Recent made PAWS drop the peer. A RST and a SYN were judged above; a hold-back given
    // in during the step's service moves RCV.NXT by itself.
    if((flags & tcp_flag::ack) == 0 && open
       && after.tcpRxHoldAbandoned == before.stats.tcpRxHoldAbandoned
       && (now->rcvNxt.value() != before.rcvNxt
           || after.tcpOutOfOrderParked != before.stats.tcpOutOfOrderParked
           || (now->ts.haveRecent
               && (!before.haveRecent || now->ts.recent.value() != before.tsRecent))))
    {
        broken("a segment without the ACK bit was taken (RFC 9293 section 3.10.7.4)");
    }
    // RFC 5961 section 5.2: a segment whose acknowledgement is not acceptable is discarded - its timestamp as well
    // (RFC 7323 section 5.3: R3 records what is accepted; Linux's tcp_replace_ts_recent comes after tcp_ack). Section
    // 5.5's TS.Recent made invalid by 24 days of silence may stay so.
    if(open && after.tcpBadAckDropped != before.stats.tcpBadAckDropped && now->ts.haveRecent
       && (!before.haveRecent || now->ts.recent.value() != before.tsRecent))
    {
        broken(
          "a segment with an unacceptable acknowledgement set TS.Recent (RFC 5961 section 5.2)");
    }

    // Not acceptable because it lies wholly behind RCV.WUP: a zero-length segment before it - a keepalive is sent
    // at SND.NXT - 1 to draw exactly this once our acknowledgement is out (RFC 9293 section 3.8.4) - or data and FIN
    // that ended before it. "An acknowledgment should be sent in reply" (section 3.10.7.4), and this stack sends it
    // (Tcp::refuse). A timestamp-agreed connection may drop a segment without one silently (RFC 7323 section 3.2):
    // not judged.
    Seq const  wup{wire.haveAck ? wire.lastAck : before.rcvWup};
    bool const old = occupies == 0 ? seqLt(Seq{seq}, wup) : seqLt(Seq{seq} + occupies, wup);
    if(old && !(before.timestamps && !timestamped) && !answered) {
        broken("a segment behind RCV.WUP was not acknowledged (RFC 9293 section 3.10.7.4)");
    }
    // One that ends at RCV.WUP, at RCV.NXT or between is acceptable (above) and goes on to its acknowledgement;
    // trimmed to nothing, it is a repeat, and answered at once all the same, as Linux and BSD answer a duplicate -
    // unless the ACK bit is off, when the fifth step drops it unanswered, as Linux does.
    bool const repeat = occupies != 0 && seqGeq(Seq{seq} + occupies, wup)
                     && seqLeq(Seq{seq} + occupies, rcvNxt) && (flags & tcp_flag::ack) != 0;
    if(repeat && open && !(before.timestamps && !timestamped) && !answered) {
        broken(
          "a repeat that ends at RCV.WUP or after it, up to RCV.NXT, was not acknowledged (RFC "
          "9293 section "
          "3.10.7.4)");
    }
    // RFC 9293 section 3.8.6.1: "When the receiving TCP peer has a zero window and a segment arrives, it must
    // still send an acknowledgment showing its next expected sequence number and current window (zero)" - the
    // zero-window probe with an octet in it, at RCV.NXT. Only while the peer's stream is open: past its FIN there is
    // no window to probe, and what is sent there is data after the end (RFC 9293 section 3.10.7.4, seventh step).
    // Nor where nobody reads any more: once our FIN is acknowledged - by this very segment, it may be - new octets on a
    // released connection are lost, and the peer is told by a reset (section 3.6.1, SHLD-3; tcp_unread_resets). That
    // is the answer then, and it has to have gone out.
    bool const toldByAReset = !open && after.tcpUnreadResets != before.stats.tcpUnreadResets
                           && after.tcpResetsSent != before.stats.tcpResetsSent;
    bool const peerOpen     = before.state == TcpState::established
                           || before.state == TcpState::finWait1 || before.state == TcpState::finWait2;
    if(peerOpen && length != 0 && seq == before.rcvNxt && before.room == 0 && wire.window == 0
       && !(before.timestamps && !timestamped) && !answered && !toldByAReset)
    {
        broken("data into a closed window was not acknowledged (RFC 9293 section 3.8.6.1)");
    }

    // The peer's FIN in sequence (section 3.10.7.4, eighth step): the segment reaches RCV.NXT, and once RCV.NXT has
    // come up to the FIN - every octet before it taken - the stream ends there: RCV.NXT one past it, the peer's side
    // closed. Octets handed on in the FIN's place read as the peer's (its stream is a function of the sequence
    // number), so no other rule sees a FIN lost that way. Not judged: a segment refused whole - by PAWS, or for an
    // acknowledgement that may not be taken, or for having none - and, on a timestamp connection, one without a
    // timestamp, which RFC 7323 section 3.2 lets a stack drop.
    bool const refusedWhole = after.tcpPawsDropped != before.stats.tcpPawsDropped
                           || after.tcpBadAckDropped != before.stats.tcpBadAckDropped
                           || (flags & tcp_flag::ack) == 0;
    // Nor a FIN behind octets into a shut window: they are not acceptable (table 6), and it goes with them - as in
    // Linux's tcp_data_queue, which takes only a FIN alone into a zero window.
    bool const intoAShutWindow = before.window == 0 && length != 0;
    if(fin && peerOpen && open && !refusedWhole && !intoAShutWindow
       && !(before.timestamps && !timestamped))
    {
        auto const          carries = static_cast<std::uint32_t>(length);
        std::uint32_t const finAt   = seq + carries;
        // As distances from RCV.NXT before the segment: it begins at or before RCV.NXT and its FIN lies at or past
        // it, and RCV.NXT has moved at least as far as the FIN.
        bool const inSequence = before.rcvNxt - seq <= carries;
        bool const upToTheFin = now->rcvNxt.value() - before.rcvNxt >= finAt - before.rcvNxt;
        if(inSequence && upToTheFin && !(now->peerClosed && now->rcvNxt.value() == finAt + 1U)) {
            broken("a FIN in sequence was not taken (RFC 9293 section 3.10.7.4)");
        }
    }

    if((flags & tcp_flag::ack) == 0 || !wire.known) { return; }
    // RFC 9293 section 3.10.7.4 for an RFC 5961 stack: an acknowledgement is acceptable in
    // SND.UNA - MAX.SND.WND =< SEG.ACK =< SND.NXT, and the segment is then processed; outside, it MUST be
    // discarded - its data and FIN with it - and an ACK sent. SND.NXT is the higher of what the wire shows and
    // what the stack counts as sent (a frame the link refused it counts, a path-MTU rewind moves it back).
    Seq const  sentTop = seqGt(Seq{wire.highestSent}, Seq{before.highestSent})
                         ? Seq{wire.highestSent}
                         : Seq{before.highestSent};
    bool const dropped = after.tcpBadAckDropped != before.stats.tcpBadAckDropped;
    // Counted from the bottom of the range, so that an acknowledgement 2^31 away is outside it, not on both sides.
    // Its top is SND.NXT as above, never what the wire alone shows: with the link refusing frames the peer may
    // acknowledge a FIN the wire never carried (it can count), SND.UNA passes the wire's top, and the range up to
    // that top wrapped round the whole sequence space - every acknowledgement looked acceptable, one of data never
    // sent too.
    std::uint32_t const lowest = before.sndUna - wire.mostPeerWindow;
    if(ack - lowest <= sentTop.value() - lowest) {
        if(dropped) {
            broken("an acceptable acknowledgement was dropped (RFC 9293 section 3.10.7.4)");
        }
    } else if(seqGt(Seq{ack}, sentTop)) {
        // Refused for its acknowledgement, by PAWS, or - asked first, section 3.10.7.4's first step - for lying
        // outside the receive window, which is answered with an acknowledgement and counted by what it carried.
        bool const outside = after.tcpRxDuplicateSegments != before.stats.tcpRxDuplicateSegments
                          || after.tcpRxOutOfWindow != before.stats.tcpRxOutOfWindow
                          || after.tcpRxEmptyOutOfWindow != before.stats.tcpRxEmptyOutOfWindow;
        bool const refused
          = dropped || outside || after.tcpPawsDropped != before.stats.tcpPawsDropped;
        bool const taken = open && now->rcvNxt.value() != before.rcvNxt;
        if(!refused || taken || after.tcpOutOfOrderParked != before.stats.tcpOutOfOrderParked) {
            broken("a segment acknowledging data never sent was taken (RFC 9293 section 3.10.7.4)");
        }
    }
}

// ---- the other peers of the shapes that share --------------------------------------------------------------------
//
// fuzz_tcp_ring, fuzz_tcp_ring_of_four, fuzz_tcp_arena and fuzz_tcp_service (test/net/HostEnvironment.hpp): what a
// link's receive ring or an arena holds is shared by connections that receive at once, and one watched connection never
// shows it. So these have up to eight peers more, on a port of their own: they keep to the protocol - no octet past the
// edge they were offered, each acknowledgement at what came -, an application that accepts, reads, answers and closes,
// and rules of their own, read off the wire and off what the harness itself delivered:
//
//   * the right edge of a window never moves left, and no acknowledgement stops at or inside reported data, as for the
//     watched connection;
//   * octets inside that edge are taken: whole if the queue has room, and it has room while the arena has blocks for
//     them above its floor; ahead of a hole they are kept while the table has a place and the pool packets;
//   * an acknowledgement owed goes within tcpDelayedAck; where the segment used the part up, in the application's
//     next pass - and at once, or in the next pass, on a connection that only receives while no turn will come;
//   * and one that says nothing new answers something the peer sent;
//   * no more turns at once than the ring holds;
//   * at the end every one of them moves two segments in bounded time beside the others - first those whose
//     application read all, beside those whose did not -, again after each that closes, and the last has all of the
//     ring's or the arena's room.
#if defined(NET_FUZZ_SHAPE_RING) || defined(NET_FUZZ_SHAPE_RING_OF_FOUR) \
  || defined(NET_FUZZ_SHAPE_ARENA) || defined(NET_FUZZ_SHAPE_SERVICE)
constexpr bool crowded = true;
#else
constexpr bool crowded = false;
#endif
// What the port of the others is for: of the service class one of them at a time holds the pair of blocks the arena
// keeps for it (BufferArena::keepPair) and the rest reserve nothing, beside a watched connection that does.
#ifdef NET_FUZZ_SHAPE_SERVICE
constexpr PortClass crowdsPort = PortClass::service;
#else
constexpr PortClass crowdsPort = PortClass::bulk;
#endif
// A step of the script's that is none of its own application's.
constexpr std::size_t theCrowds = 0x10;

template<typename Link>
class Crowd {
    using Traits = NetFuzz::FuzzTraits;
    using Stack  = decltype(Link::stack);
    using Conn   = std::remove_pointer_t<decltype(std::declval<Stack&>().tcp.conns.data())>;
    using Time   = FuzzClock::time_point;
    using Millis = std::chrono::milliseconds;

    static constexpr std::uint16_t port      = 8081;
    static constexpr std::uint16_t firstPeer = 41000;
    static constexpr std::size_t   ring      = Traits::tcpLinkRxBytes;
    // What a full segment takes of the ring, which counts frames with this payload each (TcpSizing::linkRxBytes).
    static constexpr std::size_t ringFrame = std::size_t{1460} - (Traits::tcpTimestamps ? 12U : 0U);
    static constexpr Millis      pass{10};
    // What an application that sends nothing for a while waits before it sends again what was not acknowledged.
    static constexpr Millis again{200};
    // The ending: the messages of one that goes on with them.
    static constexpr Millis between{50};

    struct Peer {
        Conn*         conn{};   // the application's handle; none: the peer is not connected
        std::uint16_t port{};
        bool          timestamps{false};
        // What it sends: SND.NXT, the edge it was offered, and what of it the wire lost on the way.
        std::uint32_t next{};
        std::uint32_t edge{};
        Ranges        lost{};
        bool          finished{false};   // its FIN is out
        // What it received: RCV.NXT, and the window it offers.
        std::uint32_t heard{};
        std::uint16_t window{0xffff};
        // The acknowledgements it got (Wire::lastAck), the last timestamp and what SACK blocks reported.
        Wire        wire{};
        Application app{};
        // Since when an acknowledgement is owed; whether the last segment used up what the stack had to take for its
        // part of the ring, and how many passes ago it came.
        std::optional<Time> owedAt{};
        bool                usedPart{false};
        bool                answered{false};   // answers() then
        bool        spoke{false};   // it sent something since the stack's last acknowledgement
        std::size_t passes{0};
        // When its last octets came to the stack - and whether it was offered room for a used-up part since, which
        // counts for a round trip's timeout only (Tcp::offeredAgain) - and when it last sent any. Whether they left no
        // room for another of its largest segment, or it has just been opened: on a ring of two frames a rest of its
        // offer counts for no longer than that timeout either (Tcp::noteOctets).
        Time          cameAt{};
        bool          offeredSince{false};
        bool          usedAll{true};
        std::size_t   largest{0};
        std::size_t   offeredIn{0};   // the pass that offered it
        Time          sentAt{};
        bool          asleep{false};   // the ending: its application does not read yet
        bool          talks{false};    // the ending: it goes on with messages
        std::uint32_t from{};          // the ending: RCV.NXT where a round of it began
        std::uint32_t mostOffered{};   // the ending: the most room one acknowledgement offered
    };

    // When a connection of the stack last had octets or was offered more room: from then on it counts as receiving, for
    // tcpReceivingFor at most.
    struct Activity {
        std::uint32_t iss{};
        std::uint32_t next{};
        std::uint32_t edge{};
        Time          at{};
    };

public:
    explicit Crowd(Link& link) : link_{link} { (void)link_.stack.tcpListen(port, crowdsPort); }

    // The step begins: its frames are looked at from the first.
    void begin() { looked_ = 0; }

    // Whether `conn` is one of these peers': then the script's own application keeps its hands off it.
    [[nodiscard]] bool owns(Conn const* conn) const {
        return std::ranges::any_of(peers_, [&](Peer const& peer) { return peer.conn == conn; });
    }

    // A segment came for `conn`: the stack counts its octets though it may not take them.
    void touched(Conn const* conn) {
        if(conn != nullptr) {
            activity_[static_cast<std::size_t>(conn - stack().tcp.conns.data())].at = now();
        }
    }

    // One action of the script (op 0xc0-0xff with a bit of 0x30): op & 0x0f, and an octet - bits 0-2 which peer, bits
    // 3-7 how much. A peer that is not connected connects instead.
    void act(std::uint8_t op,
             std::uint8_t argument) {
        Peer&             peer = peers_[argument & 7U];
        std::size_t const much = argument >> 3U;
        std::size_t const what = op & 0x0fU;
        if(peer.conn == nullptr && what < 9) {
            open(peer, much);
            after();
            return;
        }
        switch(what) {
        case 0:
        case 1: message(peer, 1 + much * 8); break;
        case 2: bulk(peer, 1 + much % 8, much / 8); break;
        case 3: repair(peer); break;
        case 4: read(peer, much == 0 ? scratch_.size() : much * 64); break;
        case 5: answer(peer, much == 0 ? 4000 : much * 32); break;
        case 6:
            peer.window = windows[much % windows.size()];
            send(peer, peer.next, 0);
            break;
        case 7: finish(peer); break;
        case 8: peer.conn->close(); break;
        case 9:
            if(peer.conn != nullptr) { send(peer, peer.next, 0, tcp_flag::rst); }
            break;
        case 10: run(argument % 64U + 1, pass); break;
        case 11: run(argument % 64U + 1, Millis{1}); break;
        case 12: each([&](Peer& one) { read(one, scratch_.size()); }); break;
        case 13: each([&](Peer& one) { bulk(one, 1 + much % 4, 0); }); break;
        case 14: each([&](Peer& one) { message(one, 1 + much * 8); }); break;
        default: traffic(much + 1, argument & 7U); break;
        }
        after();
    }

    // After every pass of the stack: what it sent, and the rules.
    void judge() {
        if(now() - judgedAt_ > Traits::tcpLinkRxFills) { lateAt_ = now(); }
        judgedAt_ = now();
        ++pass_;
        look();
        for(Peer& peer : peers_) {
            if(peer.conn == nullptr) { continue; }
            if(peer.conn->state == TcpState::closed) {
                stack().tcp.release(peer.conn);
                peer = Peer{};
                continue;
            }
            ++peer.passes;
            judgeAcknowledgement(peer);
        }
        // Every block of the arena is free or a connection's, and what it owes is what the rings do not hold of the
        // reservations it promised (BufferArena::owed).
        // And those are there, but for what a ring whose direction has ended still holds of its own.
        std::size_t held     = 0;
        std::size_t reserved = 0;
        std::size_t ended    = 0;
        for(Conn const& conn : stack().tcp.conns) {
            held += conn.arenaBlocksHeld();
            if(!conn.holdsPair()) {
                reserved += std::min(conn.rx.blocksHeld(), conn.rx.reserved())
                          + std::min(conn.tx.blocksHeld(), conn.tx.reserved());
            }
            if(!conn.receivesMore() || conn.state == TcpState::closed) {
                ended += std::min(conn.rx.blocksHeld(), Traits::tcpArenaReservedRx);
            }
            if(!conn.sendsMore() || conn.state == TcpState::closed) {
                ended += std::min(conn.tx.blocksHeld(), Traits::tcpArenaReserved);
            }
        }
        auto const usage = stack().tcp.arenaUsage();
        if(usage.free + held != usage.blocks) {
            broken("a block of the arena is neither free nor a connection's");
        }
        if(usage.owed + reserved != Traits::tcpArenaPromised) {
            broken("the arena owes other blocks than its connections' reservations are short of");
        }
        if constexpr(Traits::tcpArenaFloor >= 2) {
            if(usage.free + ended < usage.owed) { broken("the arena does not have what it owes"); }
        }
    }

    // The ending: the link takes everything again, the applications read, the peers send what was lost again and
    // acknowledge what they got. `watched` judges the frames of a pass for the script's connection and lets them go.
    void ending(auto&& watched) {
        // First beside those whose application left less than a segment's room: they have no part (Tcp::hasPart).
        each([](Peer& peer) {
            peer.asleep = !peer.conn->rx.empty() && peer.conn->rx.freeSpace() < full(*peer.conn);
        });
        if(std::ranges::any_of(peers_, &Peer::asleep)) {
            everyoneMoves(watched);
            if(std::ranges::count_if(peers_, moves) == 1) { theLastHasAll(watched); }
            each([](Peer& peer) { peer.asleep = false; });
        }
        // Then beside those that never sent a full segment: they go on with their messages, whatever the ring has
        // offered them, and the others get theirs beside it (Tcp::noteOctets, giveTurns). Four segments each: two came
        // with the handshake.
        each([](Peer& peer) { peer.talks = peer.largest != 0 && peer.largest < full(*peer.conn); });
        if(std::ranges::any_of(peers_, &Peer::talks)) { everyoneMoves(watched, 4); }
        each([](Peer& peer) { peer.talks = false; });
        std::size_t closed = 0;
        for(;;) {
            std::size_t const open = static_cast<std::size_t>(
              std::ranges::count_if(peers_, [](Peer const& peer) { return transferring(peer); }));
            if(open == 0) { return; }
            everyoneMoves(watched);
            if(open == 1) { break; }
            auto const next = std::ranges::find_if(peers_, transferring);
            if(next != peers_.end()) { closeOne(*next, closed++); }
        }
        theLastHasAll(watched);
    }

    // The application lets go of every connection - but of `kept`, which the script lets go of itself.
    void letGo(Conn const* kept) {
        for(Peer& peer : peers_) {
            if(peer.conn != nullptr && peer.conn != kept) { stack().tcp.release(peer.conn); }
            peer = Peer{};
        }
    }

private:
    static constexpr std::array<std::uint16_t, 8>
      windows{65535, 0, 100, 536, 1460, 2920, 4380, 16384};

    [[nodiscard]] Stack& stack() { return link_.stack; }

    [[nodiscard]] static Time now() { return FuzzClock::now(); }

    void each(auto&& action) {
        for(Peer& peer : peers_) {
            if(peer.conn != nullptr) { action(peer); }
        }
    }

    // A full segment of the peer's: what its timestamps take is not there for octets.
    [[nodiscard]] static std::size_t full(Conn const& conn) {
        return std::size_t{1460} - (conn.ts.ok ? 12U : 0U);
    }

    [[nodiscard]] static std::uint32_t roomLeft(std::uint32_t edge,
                                                std::uint32_t next) {
        return seqGt(Seq{edge}, Seq{next}) ? edge - next : 0U;
    }

    // One whose application reads, and that still sends full segments.
    [[nodiscard]] static bool moves(Peer const& peer) {
        return transferring(peer) && !peer.asleep && !peer.talks;
    }

    // Both directions open.
    [[nodiscard]] static bool transferring(Peer const& peer) {
        return peer.conn != nullptr && peer.conn->state == TcpState::established && !peer.finished;
    }

    // The stack sent something on it past its SYN: octets, or a FIN (Tcp::answers).
    [[nodiscard]] static bool answers(Peer const& peer) {
        return peer.heard != (peer.conn->iss + 1U).value();
    }

    [[nodiscard]] static bool receives(TcpState state) {
        return state == TcpState::established || state == TcpState::finWait1
            || state == TcpState::finWait2;
    }

    // ---- who counts as receiving ----

    void follow() {
        for(std::size_t i = 0; i < activity_.size(); ++i) {
            Conn const&    conn = stack().tcp.conns[i];
            Activity const seen{.iss  = conn.iss.value(),
                                .next = conn.rcvNxt.value(),
                                .edge = conn.rcvAdv.value(),
                                .at   = now()};
            Activity&      last = activity_[i];
            if(last.iss != seen.iss || last.next != seen.next || last.edge != seen.edge) {
                last = seen;
            }
        }
    }

    // Certainly no turns: the ring has a frame for every connection the stack may count - octets or an offer lately, or
    // nothing left of what it was offered.
    [[nodiscard]] bool noTurns() {
        std::size_t most  = 0;
        bool        other = false;
        for(std::size_t i = 0; i < activity_.size(); ++i) {
            Conn const& conn = stack().tcp.conns[i];
            if(receives(conn.state)
               && (now() - activity_[i].at < Traits::tcpReceivingFor
                   || roomLeft(conn.rcvAdv.value(), conn.rcvNxt.value()) < full(conn)))
            {
                ++most;
            } else if(receives(conn.state)) {
                other = true;
            }
        }
        // A ring of two frames keeps one free while another connection may send, and only as long as the looks come
        // late (Tcp::noteLook). Not asked for, an acknowledgement held after that, for a turn nobody gives any more,
        // went with the delayed one's timer and was seen by no check.
        // On a larger one as many receivers as it has frames take turns already (Tcp::turnsAreTaken).
        bool const kept = ring < 3 * ringFrame ? other && now() - lateAt_ <= Traits::tcpDelayedAck
                                               : Traits::tcpLinkRxTurnsWhenFull;
        return ring >= (most + (kept ? 1U : 0U)) * ringFrame;
    }

    // One the stack has to count: this peer's octets came and used up what it was offered, or its handshake ended, less
    // than tcpReceivingFor ago. Not one whose last offer stood, by the stack's own judgement (Tcp::noteOctets): told of
    // a segment beside those that take turns, and without a part once that happened twice in a row.
    [[nodiscard]] static bool receiving(Peer const& peer) {
        return !stood(peer) && receives(peer.conn->state) && !peer.offeredSince && peer.usedAll
            && now() - peer.cameAt < Traits::tcpReceivingFor;
    }

    [[nodiscard]] static bool stood(Peer const& peer) {
        if(peer.conn == nullptr) { return true; }
        if constexpr(ring != 0) { return peer.conn->ringTurn.stood != 0; }
        return false;
    }

    // With `peer`, whether it counts already or not.
    [[nodiscard]] std::size_t receiversAtLeast(Peer const& peer) {
        std::size_t least = 1;
        for(Peer const& other : peers_) {
            if(&other != &peer && receiving(other)) { ++least; }
        }
        return least;
    }

    // ---- the wire ----

    // The frames since the last look.
    void look() {
        bool const gaveIn = std::exchange(abandoned_, stack().host.stats.tcpRxHoldAbandoned)
                         != stack().host.stats.tcpRxHoldAbandoned;
        bool const ranOut = std::exchange(exhausted_, stack().host.stats.packetPoolExhausted)
                         != stack().host.stats.packetPoolExhausted;
        if(link_.refuseFrames || ranOut) { refusedAt_ = now(); }
        for(; looked_ < link_.frames.size(); ++looked_) {
            auto const& frame = link_.frames[looked_];
            auto const  s     = lastTcpSegment(frame);
            if(!s || s->sport != port || (s->flags & tcp_flag::rst) != 0) { continue; }
            auto const peer = std::ranges::find(peers_, s->dport, &Peer::port);
            if(peer == peers_.end()) { continue; }
            bool const syn = (s->flags & tcp_flag::syn) != 0;
            if(s->hasTimestamps) { peer->wire.tsVal = s->tsVal; }
            Seq const end = Seq{s->seq} + static_cast<std::uint32_t>(s->payloadSize)
                          + (syn ? 1U : 0U) + ((s->flags & tcp_flag::fin) != 0 ? 1U : 0U);
            if(syn || (seqLeq(Seq{s->seq}, Seq{peer->heard}) && seqGt(end, Seq{peer->heard}))) {
                peer->heard = end.value();
            }
            std::uint32_t const edge = s->ack + s->window;
            if(syn) {
                peer->edge         = edge;
                peer->wire.lastAck = s->ack;
                continue;
            }
            if(gaveIn || (peer->conn != nullptr && peer->conn->peerClosed)) {
                peer->wire.told.clear();
            }
            if(reneged(peer->wire, frame, *s)) {
                broken("another connection reneged on reported data (RFC 2018 section 8)");
            }
            if(seqLt(Seq{edge}, Seq{peer->edge})) {
                broken("another connection's right edge moved left (RFC 9293 section 3.8.6)");
            }
            if(edge != peer->edge) { judgeOffer(*peer, s->ack, edge); }
            if(ring != 0 && peer->conn != nullptr
               && roomLeft(peer->edge, s->ack) < full(*peer->conn))
            {
                peer->offeredSince = true;
                peer->offeredIn    = pass_;
            }
            // (A keepalive lies below what the peer has, RFC 9293 section 3.8.4.)
            bool const bare = s->payloadSize == 0 && (s->flags & tcp_flag::fin) == 0
                           && seqGeq(Seq{s->seq}, Seq{peer->heard});
            if(bare && transferring(*peer) && !refusedAt_ && !std::exchange(peer->spoke, false)
               && s->ack == peer->wire.lastAck && edge == peer->edge)
            {
                broken(
                  "an acknowledgement repeated the last with nothing new (RFC 5681 section 2)");
            }
            peer->edge         = edge;
            peer->mostOffered  = std::max(peer->mostOffered, edge - s->ack);
            peer->wire.lastAck = s->ack;
            // Paid; what comes from here on is owed anew.
            if(peer->conn != nullptr && peer->conn->rcvNxt.value() == s->ack) {
                peer->owedAt.reset();
            }
        }
        follow();
    }

    // ---- the rules ----

    // More room than before, to `edge`: not more than its part. Not judged once a frame could not go: the turn it
    // told is told later, beside those given since.
    void judgeOffer(Peer const&   peer,
                    std::uint32_t ack,
                    std::uint32_t edge) {
        if(stood(peer) || peer.finished || refusedAt_) { return; }
        std::size_t const segment   = full(*peer.conn);
        std::size_t const receivers = receiversAtLeast(peer);
        if constexpr(ring != 0) {
            // Taking turns: a segment for this one, beside the whole segments the others may still send. Less than
            // one, what a queue short of room has left, holds no frame of the ring.
            if(ring / receivers >= ringFrame || roomLeft(peer.edge, ack) >= segment
               || edge - ack < segment)
            {
                return;
            }
            // More than a turn left was offered while fewer received, or by the handshake: all of that together leaves
            // room for one turn (Tcp::giveTurns).
            std::size_t held  = 0;
            std::size_t rests = 0;
            for(Peer const& other : peers_) {
                // A turn given in this very pass counts too, whatever came since.
                if(&other == &peer || stood(other)
                   || (!receiving(other) && other.offeredIn != pass_))
                {
                    continue;
                }
                std::size_t const frames
                  = roomLeft(other.edge, other.conn->rcvNxt.value()) / full(*other.conn);
                (frames > 1 ? rests : held) += frames * ringFrame;
            }
            held += std::min(rests, ring - ringFrame);
            if(edge - ack > segment || (held != 0 && held + ringFrame > ring)) {
                std::fprintf(stderr,
                             "fuzz_tcp: port %u, offered %u octets beside %zu of %zu receivers\n",
                             static_cast<unsigned>(peer.port),
                             static_cast<unsigned>(edge - ack),
                             held,
                             receivers);
                broken("more turns were given than the link's ring holds segments");
            }
        }
    }

    void judgeAcknowledgement(Peer& peer) {
        Conn const& conn = *peer.conn;
        auto const  owed = [&] {
            return conn.rcvNxt.value() != peer.wire.lastAck
                && (receives(conn.state) || conn.state == TcpState::closeWait);
        };
        if(!owed()) {
            peer.owedAt.reset();
            return;
        }
        if(!peer.owedAt) { peer.owedAt = now(); }
        if(refusedAt_) {
            // Refused, it is due with the next pass (Tcp::stillOwed). Only the delay is judged from then on, not the
            // turns: those the stack counts as told are not the ones the wire shows.
            peer.owedAt = std::max(*peer.owedAt, *refusedAt_ + pass);
            if(now() - *peer.owedAt < Traits::tcpDelayedAck) { return; }
        }
        std::size_t const segment = full(conn);
        bool const        usedUp  = roomLeft(peer.edge, conn.rcvNxt.value()) < segment;
        bool const        late    = now() - *peer.owedAt >= Traits::tcpDelayedAck;
        bool const        noTurn
          = !answers(peer) && usedUp && receives(conn.state) && ring != 0 && noTurns();
        bool const ridden = peer.answered && usedUp && peer.usedPart && peer.passes >= 2;
        if(!late && !noTurn && !ridden) { return; }
        // A pass a timer of the send side took does not come to the receive side's duties (Tcp::service): with octets
        // in flight there may be one of each kind before it.
        for(int more = 0; more < 4 && conn.sndNxt != conn.sndUna && owed(); ++more) {
            stack().tcp.service(now());
            ++pass_;
            look();
            if(conn.state == TcpState::closed) { return; }
        }
        if(!owed()) {
            peer.owedAt.reset();
            return;
        }
        std::fprintf(
          stderr,
          "fuzz_tcp: port %u, owed for %lld ms and %zu passes, %u offered and not used\n",
          static_cast<unsigned>(peer.port),
          static_cast<long long>((now() - *peer.owedAt).count()),
          peer.passes,
          static_cast<unsigned>(roomLeft(peer.edge, conn.rcvNxt.value())));
        broken(late     ? "an acknowledgement was held longer than tcpDelayedAck"
               : noTurn ? "an acknowledgement was held for a turn that does not come"
                        : "an acknowledgement held for the answer did not go in its pass");
    }

    // ---- what the peers do ----

    // A segment of the peer's, in a packet of the pool's as a driver hands it over: the queue may keep it. Its octets
    // are the peer's stream; every one of them lies inside the edge it was offered.
    void send(Peer&         peer,
              std::uint32_t seq,
              std::size_t   size,
              std::uint8_t  flags = 0) {
        std::vector<std::byte> options;
        if(peer.timestamps) { putTimestamps(options, clock(), peer.wire.tsVal); }
        std::vector<std::byte> octets(size);
        for(std::size_t i = 0; i < size; ++i) {
            octets[i] = std::byte{streamByte(seq + static_cast<std::uint32_t>(i), peerStream)};
        }
        auto const segment = segmentWithOptions(peer.port,
                                                port,
                                                seq,
                                                peer.heard,
                                                static_cast<std::uint8_t>(tcp_flag::ack | flags),
                                                peer.window,
                                                std::span<std::byte const>{options},
                                                std::span<std::byte const>{octets});
        peer.spoke         = true;
        Conn* const       conn   = peer.conn;
        auto const        end    = seq + static_cast<std::uint32_t>(size);
        std::size_t const parked = stack().pool.availableFor(size);
        if(size != 0) { peer.sentAt = now(); }
        if(conn == nullptr || size == 0) {
            (void)arrive(segment);
            look();
            return;
        }
        touched(conn);
        std::uint32_t const next   = conn->rcvNxt.value();
        std::size_t const   unread = conn->rx.size();
        std::size_t const   room   = conn->rx.freeSpace();
        std::size_t const   blocks = spareToLend();
        auto const          held   = stack().host.stats.tcpRxHeldBack;
        bool const          fits   = runTo(*conn, Seq{end}) - Seq{next} <= room;
        bool const          place
          = std::ranges::any_of(stack().tcp.outOfOrder().blocks(),
                                [](auto const& block) { return block.owner == nullptr; });
        if(!arrive(segment)) {
            peer.lost.emplace_back(seq, end);
            return;
        }
        // Before the frames it drew: they may offer room again. (A probe into a window that stays shut is refused and
        // does not count.)
        if(seqLeq(Seq{end}, Seq{peer.edge}) || conn->rcvNxt.value() != next) {
            peer.cameAt       = now();
            peer.offeredSince = false;
            // As Tcp::noteOctets: a segment that comes when its largest does not fit any more changes nothing.
            auto const last = [&](std::uint32_t received) {
                std::size_t const whole = full(*conn);
                return roomLeft(peer.edge, received)
                     < (peer.largest == 0 ? whole : std::min(peer.largest, whole));
            };
            bool const stopped = last(next);
            if(!stopped) { peer.largest = std::max(peer.largest, size); }
            peer.usedAll = !stopped && last(conn->rcvNxt.value());
        }
        look();
        peer.passes   = 0;
        peer.answered = answers(peer);
        peer.usedPart = ring != 0 && roomLeft(peer.edge, conn->rcvNxt.value()) < full(*conn);
        if(!receives(conn->state)) { return; }
        if(seqGt(Seq{end}, Seq{peer.edge})) { return; }   // a probe of a window that is shut
        if(seqGt(Seq{seq}, Seq{next})) {
            // One packet is this segment's, one the copy's, and the reserve stays (TcpOutOfOrder::oooPoolReserve).
            if(place && parked > 8 && seqLeq(conn->rcvNxt, Seq{seq}) && !isParked(*conn, seq)) {
                broken("a segment ahead of a hole was not kept, with a place and packets free");
            }
            return;
        }
        std::uint32_t const fresh = seqGt(Seq{end}, Seq{next}) ? end - next : 0U;
        std::uint32_t const taken = conn->rcvNxt.value() - next;
        // Held back in front of reported data (TcpOutOfOrder::storable): only where the run behind does not fit.
        if(taken >= fresh || (!fits && stack().host.stats.tcpRxHeldBack != held)) { return; }
        if(fresh <= room) { broken("a segment the queue had room for was not taken whole"); }
        // The arena has the blocks for them above what a ring leaves of it (ArenaRing::grownFloor, beside what is owed
        // to reservations: spareToLend).
        constexpr std::size_t leaves = Traits::tcpArenaFloor + 1;
        if(unread + fresh <= Traits::tcpRxBytes
           && blocks
                >= leaves + (fresh + Traits::tcpArenaBlockBytes - 1) / Traits::tcpArenaBlockBytes)
        {
            std::fprintf(
              stderr,
              "fuzz_tcp: port %u, %u of %u octets taken, %zu unread, room %zu, %zu blocks\n",
              static_cast<unsigned>(peer.port),
              static_cast<unsigned>(taken),
              static_cast<unsigned>(fresh),
              unread,
              room,
              blocks);
            broken("octets inside the offered window were dropped with room for them in the arena");
        }
    }

    // Where the octets up to `end` lead with what is parked behind them.
    [[nodiscard]] Seq runTo(Conn const& conn,
                            Seq         end) {
        auto const blocks = stack().tcp.outOfOrder().blocks();
        auto const next   = [&] {
            return std::ranges::find_if(blocks, [&](auto const& block) {
                return block.owner == &conn && seqLeq(block.seq, end)
                    && seqGt(block.seq + block.len, end);
            });
        };
        for(auto block = next(); block != blocks.end(); block = next()) {
            end = block->seq + block->len;
        }
        return end;
    }

    [[nodiscard]] bool isParked(Conn const&   conn,
                                std::uint32_t seq) {
        return std::ranges::any_of(stack().tcp.outOfOrder().blocks(), [&](auto const& block) {
            return block.owner == &conn && seqLeq(block.seq, Seq{seq})
                && seqGt(block.seq + block.len, Seq{seq});
        });
    }

    // False: the driver had no packet for it, and the wire's frame is lost.
    bool arrive(std::vector<std::byte> segment) {
        IpAddr const src{peerIp};
        IpAddr const dst{ourIp};
        auto const   tcp = std::to_underlying(IpProto::tcp);
        storeBigEndian<std::uint16_t>(
          segment,
          16,
          l4ChecksumIp(src, dst, tcp, std::span<std::byte const>{segment}));
        auto packet = stack().pool.allocate(segment.size());
        if(!packet) { return false; }
        std::ranges::copy(segment, packet.data().begin());
        stack().tcp.onSegment(L4In{src, dst, tcp, packet.data()}, now(), &packet);
        return true;
    }

    [[nodiscard]] static std::uint32_t clock() {
        return 0x1000U + static_cast<std::uint32_t>(now().time_since_epoch().count());
    }

    // `how`: bit 0 timestamps, bit 1 SACK, bit 2 window scale; bits 3-4 how long the third segment takes.
    void open(Peer&       peer,
              std::size_t how) {
        constexpr std::array<Millis, 4> trips{Millis{0}, Millis{1}, Millis{5}, Millis{30}};
        ++opened_;
        peer = Peer{.port       = static_cast<std::uint16_t>(firstPeer + opened_),
                    .timestamps = (how & 1U) != 0};
        // Spread over the space; every fourth crosses the wrap within a few segments.
        std::uint32_t const first   = opened_ * 0x4000'0000U - 5000U;
        auto const          options = synOptions(Offer{.sack        = (how & 2U) != 0,
                                                       .timestamps  = peer.timestamps,
                                                       .windowScale = (how & 4U) != 0,
                                                       .shift       = 2,
                                                       .tsVal       = clock()},
                                                 /*mss=*/true);
        (void)arrive(segmentWithOptions(peer.port,
                                        port,
                                        first,
                                        0,
                                        tcp_flag::syn,
                                        peer.window,
                                        std::span<std::byte const>{options}));
        look();
        if(peer.wire.lastAck
           != first + 1U) {   // no SYN-ACK: the link refuses, or no room for the handshake
            peer = Peer{};
            return;
        }
        peer.next = first + 1U;
        if(auto const trip = trips[(how >> 3U) & 3U]; trip.count() != 0) { tick(trip); }
        send(peer, peer.next, 0);
        Conn* const conn = stack().tcp.accept(port);
        if(conn == nullptr || conn->remotePort != peer.port) {
            if(conn != nullptr) { stack().tcp.release(conn); }
            peer = Peer{};
            return;
        }
        peer.conn   = conn;
        peer.cameAt = now();
        ::follow(peer.app, *conn);
        follow();
    }

    void message(Peer&       peer,
                 std::size_t size) {
        if(peer.finished) { return; }
        size = std::min<std::size_t>(size, roomLeft(peer.edge, peer.next));
        if(size == 0) { return; }
        auto const seq = peer.next;
        peer.next += static_cast<std::uint32_t>(size);
        send(peer, seq, size, tcp_flag::psh);
    }

    // Up to `count` full segments, as many as the window holds; `loss` names the one the wire loses, counted from 1.
    void bulk(Peer&       peer,
              std::size_t count,
              std::size_t loss) {
        for(std::size_t i = 1; i <= count && !peer.finished && peer.conn != nullptr; ++i) {
            std::size_t const size = full(*peer.conn);
            if(roomLeft(peer.edge, peer.next) < size) { return; }
            auto const seq = peer.next;
            peer.next += static_cast<std::uint32_t>(size);
            if(i == loss) {
                peer.lost.emplace_back(seq, peer.next);
            } else {
                send(peer, seq, size);
            }
        }
    }

    // What the wire lost goes again; with nothing lost, the first segment not acknowledged.
    void repair(Peer& peer) {
        if(peer.lost.empty()) {
            std::uint32_t const una  = peer.wire.lastAck;
            std::uint32_t const left = roomLeft(peer.next, una);
            if(left != 0) { send(peer, una, std::min<std::size_t>(left, full(*peer.conn))); }
            return;
        }
        for(auto const& [left, right] : std::exchange(peer.lost, {})) {
            send(peer, left, right - left);
        }
    }

    void finish(Peer& peer) {
        if(peer.finished || !peer.lost.empty()) { return; }
        peer.finished  = true;
        auto const seq = peer.next++;
        send(peer, seq, 0, tcp_flag::fin);
    }

    void read(Peer&       peer,
              std::size_t most) {
        while(peer.conn != nullptr && most != 0) {
            std::size_t const queued = peer.conn->rx.size();
            auto const        got    = peer.conn->receive(
              std::span<std::byte>{scratch_}.first(std::min(most, scratch_.size())));
            checkRead(peer.app, *peer.conn, got, queued);
            if(got.empty()) { return; }
            most -= got.size();
        }
    }

    void answer(Peer&       peer,
                std::size_t size) {
        auto const from = peer.conn->iss.value() + 1U + peer.app.queued;
        for(std::size_t i = 0; i < size; ++i) {
            scratch_[i] = std::byte{streamByte(from + static_cast<std::uint32_t>(i), ourStream)};
        }
        peer.app.queued += static_cast<std::uint32_t>(
          peer.conn->send(std::span<std::byte const>{scratch_}.first(size)));
    }

    // Everybody at once, for `rounds` passes: full segments - or, bit 0 of `how`, a small message from every other one.
    // The applications read (bit 2: not), and answer (bit 1).
    void traffic(std::size_t rounds,
                 std::size_t how) {
        for(std::size_t round = 0; round < rounds; ++round) {
            for(std::size_t i = 0; i < peers_.size(); ++i) {
                Peer& peer = peers_[i];
                if(peer.conn == nullptr) { continue; }
                if((how & 1U) != 0 && i % 2 != 0) {
                    message(peer, 100);
                } else {
                    bulk(peer, 4, 0);
                }
                if(peer.conn == nullptr || !receives(peer.conn->state)) { continue; }
                if((how & 4U) == 0) { read(peer, scratch_.size()); }
                if((how & 2U) != 0) {
                    answer(peer, 64);
                    send(peer, peer.next, 0);
                }
            }
            run(1, Millis{5});
        }
    }

    // ---- time ----

    void tick(Millis by) {
        stack().arp.insert(peerIp, peerMac, now());
        link_.tick(by);
        judge();
    }

    void run(std::size_t passes,
             Millis      each) {
        after();
        for(std::size_t i = 0; i < passes; ++i) { tick(each); }
    }

    // What the action delivered is there: a pass in the same instant.
    void after() {
        stack().tcp.service(now());
        judge();
    }

    // ---- the ending ----

    // One pass of a peer that sends without end, as a conforming sender does: a full segment when it fits, less only
    // with nothing in flight and after a while, what was lost first; the application reads all.
    void pump(Peer& peer) {
        if(peer.conn == nullptr || peer.asleep) { return; }
        read(peer, ~std::size_t{0});
        peer.window = 0xffff;
        send(peer, peer.next, 0);
        if(!transferring(peer)) { return; }
        bool const waited = now() - peer.sentAt >= again;
        if(peer.talks) {
            if(!peer.lost.empty()) { repair(peer); }
            if(now() - peer.sentAt >= between) { message(peer, peer.largest); }
            read(peer, ~std::size_t{0});
            return;
        }
        if(!peer.lost.empty() || (waited && peer.wire.lastAck != peer.next)) { repair(peer); }
        if(roomLeft(peer.edge, peer.next) >= full(*peer.conn)) {
            bulk(peer, 1, 0);
        } else if(waited && peer.wire.lastAck == peer.next) {
            if(peer.edge != peer.next) {
                message(peer, full(*peer.conn));
            } else if(arenaShort()) {
                // A zero-window probe (RFC 9293 section 3.8.6.1): a block or two are no room worth a window update.
                send(peer, peer.next++, 1);
            }
        }
        read(peer, ~std::size_t{0});
    }

    // The arena's free blocks no reservation is owed.
    [[nodiscard]] std::size_t spareToLend() {
        auto const usage = stack().tcp.arenaUsage();
        return usage.free > usage.owed ? usage.free - usage.owed : 0;
    }

    // Of the arena, the others - the script's connection, those that only opened - hold all but its floor and what is
    // owed to reservations.
    [[nodiscard]] bool arenaShort() { return spareToLend() <= Traits::tcpArenaFloor + 1; }

    // How long a round has lasted with room in the arena, and how long without (arenaShort). Two times: asked only once
    // the round's time was up, an arena that had come free a pass before left nobody the time to use it, and one short
    // in that pass alone excused a connection that had got nothing in all the others.
    struct Lasted {
        Millis room{};
        Millis none{};
    };

    void onePass(Lasted& lasted,
                 Millis  by) {
        (arenaShort() ? lasted.none : lasted.room) += by;
        tick(by);
    }

    // Some full segments more of every peer, each beside the others: an offer nobody uses counts for tcpReceivingFor at
    // most, once for every connection there is.
    // Not of one whose next octet is held back because the queue has no room for what it reported behind it: each
    // segment of that waits for up to four round trips (Tcp::holdEnds, test_tcp_no_renege).
    void everyoneMoves(auto&&      watched,
                       std::size_t segments = 2) {
        for(Peer& peer : peers_) {
            if(transferring(peer)) { peer.from = peer.conn->rcvNxt.value(); }
        }
        auto const behind = [segments](Peer const& peer) {
            return moves(peer) && !peer.conn->rxHeldBack
                && peer.conn->rcvNxt.value() - peer.from < segments * full(*peer.conn);
        };
        auto const longest = (stack().tcp.conns.size() + 4) * Traits::tcpReceivingFor;
        Lasted     lasted;
        while(std::ranges::any_of(peers_, behind)) {
            // What those hold whose application does not read, the script's among them: no segment's room is left.
            if(lasted.none >= longest) { return; }
            if(lasted.room >= longest) {
                for(Peer const& peer : peers_) {
                    if(!transferring(peer)) { continue; }
                    std::fprintf(stderr,
                                 "fuzz_tcp: port %u moved %u octets, %u offered and not used, "
                                 "%u not acknowledged, %zu unread\n",
                                 static_cast<unsigned>(peer.port),
                                 static_cast<unsigned>(peer.conn->rcvNxt.value() - peer.from),
                                 static_cast<unsigned>(roomLeft(peer.edge, peer.next)),
                                 static_cast<unsigned>(peer.next - peer.wire.lastAck),
                                 peer.conn->rx.size());
                }
                broken("a connection got no part of the room the others share");
            }
            each([&](Peer& peer) { pump(peer); });
            onePass(lasted, pass);
            watched();
        }
    }

    void closeOne(Peer&       peer,
                  std::size_t how) {
        switch(how % 3) {
        case 0:
            finish(peer);
            peer.conn->close();
            break;
        case 1:  peer.conn->close(); break;
        default: send(peer, peer.next, 0, tcp_flag::rst); break;
        }
        after();
        for(int i = 0; i < 2 && peer.conn != nullptr; ++i) {
            finish(peer);
            send(peer, peer.next, 0);
            after();
        }
        if(peer.conn != nullptr) {
            stack().tcp.release(peer.conn);
            peer = Peer{};
        }
    }

    // Nobody else receives any more: the last one is offered all there is, as soon as the others stopped counting - of
    // a ring of three frames and more all but one, which is promised to nobody (Tcp::chooseWhoHasLess). A ring of two
    // is looked at in time for it: full before every look, it keeps one free for as long as another connection may
    // send (Tcp::noteLook).
    void theLastHasAll(auto&& watched) {
        auto const last = std::ranges::find_if(peers_, moves);
        if(last == peers_.end()) { return; }
        last->mostOffered             = 0;
        constexpr auto        longest = 3 * Traits::tcpReceivingFor;
        Lasted                lasted;
        constexpr std::size_t frames = ring >= 3 * ringFrame
                                       ? ring / ringFrame - 1
                                       : std::max<std::size_t>(1, ring / ringFrame);
        for(;;) {
            if(!transferring(*last)) { return; }
            std::size_t const segment = full(*last->conn);
            std::size_t const room    = last->conn->rx.freeSpace();
            // Its part of the ring, as far as the arena lends it; without a ring what the queue has room for, up to the
            // step a window update takes (Tcp::service).
            std::size_t const all
              = ring != 0 ? std::min(room, frames * segment) : room - std::min(room, 2 * segment);
            if(last->mostOffered >= all) { return; }
            if(lasted.none >= longest) { return; }   // as in everyoneMoves
            if(lasted.room >= longest) {
                std::fprintf(stderr,
                             "fuzz_tcp: %u octets offered of %zu\n",
                             static_cast<unsigned>(last->mostOffered),
                             all);
                broken("the last connection that receives is not offered all the room");
            }
            pump(*last);
            onePass(lasted, ring != 0 && ring < 3 * ringFrame ? Millis{2} : pass);
            watched();
        }
    }

    Link&                                        link_;
    std::array<Peer, 8>                          peers_{};
    std::array<Activity, Traits::tcpConnections> activity_{};
    std::array<std::byte, 4096>                  scratch_{};
    std::size_t                                  looked_{0};
    std::size_t                                  pass_{1};   // the passes of the stack, counted
    std::uint32_t                                opened_{0};
    FuzzClock::time_point judgedAt_{};   // the last look, and the last that came late (noTurns)
    FuzzClock::time_point lateAt_{};
    decltype(std::declval<Stack&>().host.stats.tcpRxHoldAbandoned)  abandoned_{};
    decltype(std::declval<Stack&>().host.stats.packetPoolExhausted) exhausted_{};
    // When a frame last could not go: what the stack counts as told is not what the wire shows.
    std::optional<Time> refusedAt_{};
};

// ---- the driver's staging ring -------------------------------------------------------------------------------------
//
// fuzz_tcp_staging and fuzz_tcp_queue (test/net/HostEnvironment.hpp): between the stack and the wire lies the ring a
// driver has there (TxStagingRing.hpp), six frames, and the script says when the driver takes some. For every rule
// above a frame is sent once the ring took it; what becomes of it there is judged here, from copies of the frames and
// not from what the ring says of itself:
//
//   * frames leave in the order they were staged, octet for octet as they were staged;
//   * but in a ring with a reserve a plain acknowledgement may stand in the place of older plain ones of its
//     connection, if nothing else of that connection lies between and its number, its window's edge and its timestamps
//     are not behind theirs. One that answers what the peer counts (RFC 5681 section 3.2) leaves itself: a segment
//     that was parked, one that closed a hole, octets repeated up to RCV.WUP or past it. Judged where it is built in
//     the step the segment came. Several owed to a full ring become one, as meant, which is taken for a plain one here
//     though the stack keeps its frame too; so are the answer to a repeat of parked octets that closed no hole beyond
//     itself, to a segment that filled part of a hole, and to one held back for want of room;
//   * and it does stand there, where the stack itself calls both plain (ackImmediately) and the older one is not the
//     first: a connection's acknowledgements do not fill the ring. Not asked right behind a question for an address;
//   * the first frame stays the first until the driver popped it: it may be on its way into the chip;
//   * no acknowledgement and no SYN-ACK is built for a full ring, and new data leaves the reserve free, but the octet
//     that asks after a shut window;
//   * a segment the peer counts the answer to is answered in its step or owed an answer now, the ring full or not;
//   * after a pass that leaves room in the ring nothing is owed: every handshake's SYN-ACK, every SYN and FIN of ours
//     has been staged once, the SYN-ACKs in the order their SYNs came (or for a SYN come again), and no
//     acknowledgement is due; octets taken and not acknowledged yet have a time by which they will be. Not of a frame
//     that was refused though the ring had room, nor once the pool was empty: that waits for its timer;
//   * between two copies of our SYN or SYN-ACK that the ring took lies its timer, twice as long each time, or the
//     peer's SYN come again; between two of our FIN a timer that ran out, a loss inferred, a probe or the path's MTU
//     fallen - counted, and read as the copy is staged: what came before it in the same step asked for it, what came
//     after asks for the next one;
//   * a copy the driver refused though the ring had room is none, nor is one that found the ring full. For what the
//     stack does then there is only a bound: the n-th timeout of a SYN or SYN-ACK does not come sooner after the
//     opening than n timers take. A repeated SYN, waiting for room and a refusal put a timer off, nothing brings it
//     forward.
//
// Whose frame it is goes by a number the model gives each connection itself, not by its ports: the next one on the same
// ports is another (Connection), owes its own SYN-ACK and takes no place of its predecessor's.
//
// A driver that starts its chip again drops what waits (TxStagingRing::clear): the stack knows nothing of it, for it
// those frames are lost on the way. The neighbour's address is known throughout, so that no question for it comes
// between two acknowledgements (test_tcp_ack_staging has that).
//
// Owed in which states: acknowledgements in every synchronized one and in TIME-WAIT, not in SYN-SENT and SYN-RECEIVED;
// SYNs in SYN-SENT and the backlog, not a SYN-ACK of a connection in SYN-RECEIVED; FINs in FIN-WAIT-1, CLOSING and
// LAST-ACK. Not of a connection that waits for the neighbour's address, nor of a half-open that does.
#if defined(NET_FUZZ_SHAPE_STAGING) || defined(NET_FUZZ_SHAPE_QUEUE)
constexpr bool staged = true;
#else
constexpr bool staged = false;
#endif

// The ring's count of the frames that left, private: an explicit instantiation may name such a member all the same (C++
// [temp.spec.general]).
using StagingRing = TxStagingRing<NetFuzz::NullLink::Traits>;

std::uint32_t& framesLeft(StagingRing& ring);

template<std::uint32_t StagingRing::* Count>
struct ReachedCount {
    friend std::uint32_t& framesLeft(StagingRing& ring) { return ring.*Count; }
};

template struct ReachedCount<&StagingRing::left_>;

template<typename Link>
class Staging {
public:
    using Traits = typename Link::Traits;
    using Millis = std::chrono::milliseconds;

    static_assert(Traits::tcpRxBytes <= 0xffff,
                  "no window is scaled: replaced() reads an edge off the field as it is");

    explicit Staging(Link& link) : link_{link} {
        link_.stack.host.stagesInto(ring_);
        link_.stack.host.packetSink
          = PacketSink<Traits>::template bind<&Staging<Link>::take>(*this);
    }

    Staging(Staging const&)            = delete;
    Staging& operator=(Staging const&) = delete;

    [[nodiscard]] bool full() const { return ring_.full(); }

    // The ring counts its frames, and the count comes round after 2^32 of them: here with the frame `ahead`, for a
    // number a connection never had must not pass for one of its frames.
    void comesRoundAfter(std::uint32_t ahead) { framesLeft(ring_) = 0U - ahead; }

    // The driver's part of the script (op & 0x30): it takes some frames now and then none for a while, refuses the
    // next ones though the ring has room, or starts its chip again.
    void act(std::uint8_t op,
             std::uint8_t how) {
        if((op & 0x08U) != 0) {
            if((how & 0x80U) != 0) {
                startAgain();
            } else {
                refuse_ = 1U + (how & 3U);
            }
            return;
        }
        leave(how & 7U);
        holds_ = how >> 3U;
    }

    // A segment of the peer is about to come, `length` octets that end at `end` (its FIN counted), for `conn`.
    template<typename Conn>
    void arriving(Conn const*   conn,
                  std::uint32_t end,
                  std::size_t   length) {
        arriving_ = {};
        if(conn == nullptr || length == 0) { return; }
        // Half the sequence space away it lies before RCV.NXT as much as behind it: refused, no repeat.
        if(end - conn->rcvNxt.value() == 0x8000'0000U) { return; }
        auto const& stats = link_.stack.host.stats;
        arriving_ = {.conn     = conn,
                     .end      = end,
                     .advances = seqGt(Seq{end}, conn->rcvNxt),
                     .repeats  = seqLeq(Seq{end}, conn->rcvNxt) && seqGeq(Seq{end}, conn->rcvWup),
                     .parked   = stats.tcpOutOfOrderParked,
                     .again    = stats.tcpRxDuplicateSegments};
    }

    bool take(Packet<Traits>&& frame) {
        if(gone_) {
            Packet<Traits> const dropped{std::move(frame)};
            return true;
        }
        gaveItsPlace();
        finHadReason();
        auto const octets = frame.data();
        Waiting    waits{
          .packet  = octets.data(),
          .octets  = {octets.begin(), octets.end()},
          .segment = {}
        };
        waits.segment = lastTcpSegment(waits.octets);
        if(waits.segment) {
            auto const* of   = holder(waits.segment->sport, waits.segment->dport);
            waits.connection = of != nullptr ? of->number : 0;
        }
        bool const room = !ring_.full();
        if(!room && waits.segment) {
            noRoomFor(*waits.segment);
            if(waits.segment->flags == tcp_flag::syn) { ourSynFindsNoRoom(*waits.segment); }
        }
        if(!room || link_.refuseFrames || refuse_ != 0) {
            if(room) {
                refuse_ -= refuse_ != 0 ? 1U : 0U;
                refused_ = true;
                if(waits.segment) { offered(*waits.segment, false); }
            }
            ++link_.refused;
            link_.sent.refused();
            return false;
        }
        link_.took(octets);
        if(waits.segment) {
            inTurn(*waits.segment);
            leavesTheReserve(*waits.segment);
            offered(*waits.segment, true);
            waits.plain = plain(waits.octets, *waits.segment);
            takesAPlace(waits, *waits.segment);
        }
        waiting_.push_back(std::move(waits));
        if(!ring_.push(std::move(frame))) { broken("the ring had room and took no frame"); }
        return true;
    }

    // After the stack's pass: what it owes, then the driver's.
    void judge() {
        firstStays();
        gaveItsPlace();
        finHadReason();
        lookAtAll();
        answersWhatIsCounted();
        owesNothing();
        if(holds_ != 0) {
            --holds_;
        } else {
            leave(Traits::txStagingFrames);
        }
        begun_        = ring_.empty() ? nullptr : ring_.front()->data().data();
        repeatedSyns_ = link_.stack.host.stats.tcpDuplicateSyns;
    }

    // From here on the driver takes every frame at once. What the stack owes is judged after its next pass: a frame
    // refused in the last one is owed still.
    void takesAll() {
        holds_  = 0;
        refuse_ = 0;
        firstStays();
        leave(Traits::txStagingFrames);
    }

    // The link is about to go: the driver empties its ring, and drops what the stack still sends - it looks for its
    // addresses' duplicates again at once.
    void linkGone() {
        leave(Traits::txStagingFrames);
        gone_ = true;
    }

private:
    struct Waiting {
        std::byte const*           packet{};
        std::vector<std::byte>     octets{};
        std::optional<WireSegment> segment{};
        std::size_t                connection{0};   // its number, 0: of none
        bool                       plain{false};
        bool                       yields{false};   // plain, and the stack calls it so too
    };

    // Our SYN or SYN-ACK: how often it was offered, and the last copy the ring took.
    struct Syn {
        unsigned                             offers{0};   // to a ring with room
        unsigned                             noRoom{0};   // to a full one
        std::optional<FuzzClock::time_point> taken{};
        std::uint32_t                        repeatedSyns{};   // as in Connection, by then
        std::uint32_t                        foreignAcks{};    // likewise
        unsigned                             timeouts{0};      // copies the timer sent
    };

    // Our FIN: whether it was offered to a ring with room, and the last copy the ring took.
    struct Fin {
        bool          offered{false};
        bool          taken{false};
        std::uint32_t reasons{};   // counted as it was staged (counted)
        std::uint32_t probes{};    // likewise, itself among them if it is one
    };

    // A connection, or the handshake it begins as. The next one on the same ports is another: nobody held them in
    // between, or its initial sequence number is not the same - a SYN that reopens a connection in TIME-WAIT, where the
    // ports are never free, is answered with one past what the old connection sent (`issAtLeast`, Tcp::passiveOpen: so
    // it is written there, no input here shows it).
    struct Connection {
        std::uint16_t         ours;
        std::uint16_t         theirs;
        Seq                   iss;
        std::size_t           number;
        FuzzClock::time_point opened;
        std::uint32_t         repeatedSyns;   // the peers', counted by then
        std::uint32_t foreignAcks;   // likewise, answers to a SYN of ours that name something else
        Syn           syn{};
        Fin           fin{};
    };

    struct Arriving {
        void const*   conn{nullptr};
        std::uint32_t end{};
        bool          advances{false};   // it has octets past RCV.NXT
        bool          repeats{
          false};   // it has none, and ends at RCV.WUP or after it (before: refused, no repeat)
        std::uint32_t parked{};
        std::uint32_t again{};
        bool          answered{false};   // by a frame staged since
    };

    // Of the connection of `by`, which left before it. Not a reset: no connection sends it (Tcp::sendRawSegment), so an
    // acknowledgement may take a place ahead of one, and the reset stays and leaves in its turn.
    [[nodiscard]] static bool mayHaveGivenItsPlace(Waiting const& old,
                                                   Waiting const& by) {
        return old.segment && by.segment && old.connection != 0 && old.connection == by.connection
            && (old.segment->flags & tcp_flag::rst) == 0;
    }

    [[nodiscard]] bool plain(std::vector<std::byte> const& octets,
                             WireSegment const&            s) const {
        if(s.flags != tcp_flag::ack || s.payloadSize != 0 || !sackBlocks(octets, s).empty()) {
            return false;
        }
        auto const* conn = findConn(link_.stack, s.dport, s.sport);
        // A keepalive probe, numbered to be answered (RFC 9293 section 3.8.4).
        if(conn != nullptr && s.seq == (conn->sndUna - 1U).value()) { return false; }
        // In TIME-WAIT the peer counts none: its FIN came, and every octet before it is acknowledged.
        return conn == nullptr || conn != arriving_.conn || conn->state == TcpState::timeWait
            || !answerCounts(*conn);
    }

    // The peer counts the answers to the segment that came for `conn` in this step (RFC 5681 section 3.2).
    template<typename Conn>
    [[nodiscard]] bool answerCounts(Conn const& conn) const {
        auto const& stats      = link_.stack.host.stats;
        bool const  parked     = stats.tcpOutOfOrderParked != arriving_.parked;
        bool const  closedHole = arriving_.advances && seqGt(conn.rcvNxt, Seq{arriving_.end});
        bool const  again = arriving_.repeats && stats.tcpRxDuplicateSegments != arriving_.again;
        return parked || closedHole || again;
    }

    // `one` is about to be staged. If it and the connection's frame before it are plain by the stack's own word, and
    // the driver has not begun with that one, the ring holds no frame more afterwards - seen when the next one comes
    // or leaves (gaveItsPlace): the older one is dropped once the newer one is in.
    void takesAPlace(Waiting&           one,
                     WireSegment const& s) {
        auto const* conn = findConn(link_.stack, s.dport, s.sport);
        if(conn != nullptr && conn == arriving_.conn) { arriving_.answered = true; }
        if constexpr(Traits::txStagingReserve != 0) {
            one.yields = one.plain && conn != nullptr && !conn->ackImmediately;
            if(!one.yields || waiting_.empty() || !waiting_.back().segment) { return; }
            auto const older
              = std::ranges::find_if(waiting_.rbegin(), waiting_.rend(), [&](Waiting const& old) {
                    return mayHaveGivenItsPlace(old, one);
                });
            if(older != waiting_.rend() && older->yields && older->packet != first()->data().data())
            {
                most_ = ring_.size();
            }
        }
    }

    void gaveItsPlace() {
        if(most_ && ring_.size() > *most_) {
            broken("an acknowledgement waits behind an older one that says no more");
        }
        most_.reset();
    }

    // New data, about to be staged, and the frames kept from it.
    void leavesTheReserve(WireSegment const& s) const {
        if constexpr(Traits::txStagingReserve != 0) {
            auto const* conn = findConn(link_.stack, s.dport, s.sport);
            if(s.payloadSize == 0 || conn == nullptr || conn->sndWnd == 0
               || ring_.size() + Traits::txStagingReserve < ring_.capacity())
            {
                return;
            }
            // A repair starts with what went before, and one with room to spare takes octets along that never went.
            if(seqGeq(Seq{s.seq}, conn->sndNxt) && seqGeq(Seq{s.seq}, conn->sndMax)) {
                broken("new data took a frame that is kept from it");
            }
        }
    }

    void answersWhatIsCounted() const {
        if(arriving_.conn == nullptr || arriving_.answered) { return; }
        for(auto const& conn : link_.stack.tcp.conns) {
            if(&conn == arriving_.conn && !conn.waitsForNeighbour
               && (synchronizedState(conn.state) || conn.state == TcpState::timeWait)
               && answerCounts(conn) && !conn.ackDueAt.set())
            {
                broken("a segment whose answer the peer counts is not answered, and none is owed");
            }
        }
    }

    // What the driver holds is lost, and nobody tells the stack.
    void startAgain() {
        firstStays();
        gaveItsPlace();
        (void)ring_.clear();
        waiting_.clear();
        begun_ = nullptr;
    }

    // Built for a full ring: only what no owing covers - data, a first SYN or FIN, a reset, a keepalive probe.
    void noRoomFor(WireSegment const& s) const {
        auto const* conn = findConn(link_.stack, s.dport, s.sport);
        if(s.flags == (tcp_flag::syn | tcp_flag::ack) && conn == nullptr) {
            broken("a SYN-ACK was built for a full staging ring");
        }
        if(s.flags == tcp_flag::ack && s.payloadSize == 0 && conn != nullptr
           && s.seq != (conn->sndUna - 1U).value())
        {
            broken("an acknowledgement was built for a full staging ring");
        }
    }

    // SYN-ACKs that wait for room go in the order their SYNs came. A SYN that comes again is answered at once, ahead
    // of them (not judged in its step); one there was no packet for is its timer's, one behind the neighbour's
    // resolution leaves with that.
    void inTurn(WireSegment const& s) {
        auto const& stats = link_.stack.host.stats;
        if(s.flags != (tcp_flag::syn | tcp_flag::ack) || stats.tcpDuplicateSyns != repeatedSyns_
           || stats.packetPoolExhausted != 0)
        {
            return;
        }
        auto const* half = findHalfOpen(link_.stack, s.dport, s.sport);
        if(half == nullptr || synOffered(s.sport, s.dport)) { return; }
        for(auto const& other : link_.stack.tcp.backlog.entries) {
            if(other.active && !other.synAckParked && other.openedAt < half->openedAt
               && !synOffered(other.localPort, other.remotePort))
            {
                broken("a SYN-ACK left before one whose SYN came earlier");
            }
        }
    }

    // The connection that holds these ports, or null.
    [[nodiscard]] Connection* holder(std::uint16_t ours,
                                     std::uint16_t theirs) {
        auto const* conn  = findConn(link_.stack, theirs, ours);
        auto const* half  = conn == nullptr ? findHalfOpen(link_.stack, theirs, ours) : nullptr;
        auto const  known = std::ranges::find_if(connections_, [&](Connection const& one) {
            return one.ours == ours && one.theirs == theirs;
        });
        bool const  free  = conn == nullptr && half == nullptr;
        if(!free) {
            Seq const iss = conn != nullptr ? conn->iss : half->iss;
            if(known != connections_.end() && known->iss == iss) { return &*known; }
            auto const& stats = link_.stack.host.stats;
            Connection  next{.ours         = ours,
                             .theirs       = theirs,
                             .iss          = iss,
                             .number       = ++numbers_,
                             .opened       = FuzzClock::now(),
                             .repeatedSyns = stats.tcpDuplicateSyns,
                             .foreignAcks  = stats.tcpBadAckDropped};
            if(known != connections_.end()) {
                *known = next;
                return &*known;
            }
            connections_.push_back(next);
            return &connections_.back();
        }
        if(known != connections_.end()) { connections_.erase(known); }
        return nullptr;
    }

    // After every step: a connection is known from the step it opened in, and forgotten in the one it is gone.
    void lookAtAll() {
        for(std::size_t i = connections_.size(); i != 0; --i) {
            (void)holder(connections_[i - 1].ours, connections_[i - 1].theirs);
        }
        for(auto const& half : link_.stack.tcp.backlog.entries) {
            if(half.active) { (void)holder(half.localPort, half.remotePort); }
        }
        for(auto const& conn : link_.stack.tcp.conns) {
            if(conn.state != TcpState::closed) { (void)holder(conn.localPort, conn.remotePort); }
        }
    }

    [[nodiscard]] bool synOffered(std::uint16_t ours,
                                  std::uint16_t theirs) {
        auto const* one = holder(ours, theirs);
        return one != nullptr && one->syn.offers != 0;
    }

    [[nodiscard]] bool finOffered(std::uint16_t ours,
                                  std::uint16_t theirs) {
        auto const* one = holder(ours, theirs);
        return one != nullptr && one->fin.offered;
    }

    // The ring has room for `s`; the driver took it, or refused it all the same.
    void offered(WireSegment const& s,
                 bool               taken) {
        auto* const one = holder(s.sport, s.dport);
        if(one == nullptr) { return; }
        if((s.flags & tcp_flag::syn) != 0) { synGoes(*one, s, taken); }
        if((s.flags & tcp_flag::fin) != 0) { finGoes(*one, taken); }
    }

    // The timer of a SYN or SYN-ACK before its timeout `index`, twice as long each time. `soon`: a peer that still held
    // an old connection was sent a reset for its answer, and our first SYN goes again soon (RFC 9293 section
    // 3.10.7.3, processSynSent).
    [[nodiscard]] static Millis timer(unsigned index,
                                      bool     soon) {
        if(index == 0 && soon) { return std::chrono::duration_cast<Millis>(Traits::tcpRtoMin); }
        Millis interval = std::chrono::duration_cast<Millis>(Traits::tcpRtoStart);
        for(unsigned i = 0; i < index; ++i) {
            interval = std::min<Millis>(interval * 2, Traits::tcpRtoMax);
        }
        return interval;
    }

    // Whether `count` timeouts fit between the opening and now. The one rule that knows of frames the ring never
    // took: a copy refused or built for a full ring is no copy on the wire, and what the stack does about it can be
    // right in more ways than a rule here would name - each rule that reckoned from such a frame was wrong sooner or
    // later. Kept for what no frame shows and costs a packet built on every pass: our SYN built on and on for a ring
    // still full, and a SYN or SYN-ACK the driver refused offered at once again, not by its timer
    // (mutants/fuzz_tcp.py). Everything else is noticed without it.
    [[nodiscard]] static bool timeoutsFit(Connection const& one,
                                          unsigned          count,
                                          bool              soon) {
        Millis least{0};
        for(unsigned i = 0; i < count; ++i) { least += timer(i, soon); }
        return FuzzClock::now() - one.opened >= least;
    }

    static constexpr char const* synTooSoon    = "our SYN went again before its timer ran out";
    static constexpr char const* synAckTooSoon = "a SYN-ACK went again before its timer ran out";

    // Built for a full ring it is owed, and not built again for one that still is, but by its timer.
    void ourSynFindsNoRoom(WireSegment const& s) {
        auto* const one = holder(s.sport, s.dport);
        if(one == nullptr) { return; }
        bool const soon = one->foreignAcks != link_.stack.host.stats.tcpBadAckDropped;
        if(!timeoutsFit(*one, one->syn.noRoom++, soon)) { broken(synTooSoon); }
    }

    void synGoes(Connection&        one,
                 WireSegment const& s,
                 bool               taken) {
        auto const& stats = link_.stack.host.stats;
        auto const  now   = FuzzClock::now();
        auto&       syn   = one.syn;
        ++syn.offers;
        auto const* conn  = findConn(link_.stack, one.theirs, one.ours);
        bool const  ofSyn = s.flags == tcp_flag::syn;
        // Not judged: the SYN-ACK of a connection in SYN-RECEIVED.
        if(conn != nullptr && conn->state != TcpState::synSent) { return; }

        // Of all offers one is the first, and one for each time the peer's SYN came again: the others are timeouts.
        unsigned const asked = 1U + (ofSyn ? 0U : stats.tcpDuplicateSyns - one.repeatedSyns);
        if(syn.offers > asked
           && !timeoutsFit(one,
                           syn.offers - asked,
                           ofSyn && one.foreignAcks != stats.tcpBadAckDropped))
        {
            broken(ofSyn ? synTooSoon : synAckTooSoon);
        }

        if(!taken) { return; }
        if(syn.taken && (ofSyn || syn.repeatedSyns == stats.tcpDuplicateSyns)) {
            bool const soon = ofSyn && syn.foreignAcks != stats.tcpBadAckDropped;
            if(now - *syn.taken < timer(syn.timeouts, soon)) {
                broken(ofSyn ? synTooSoon : synAckTooSoon);
            }
            ++syn.timeouts;
        }
        syn.taken        = now;
        syn.repeatedSyns = stats.tcpDuplicateSyns;
        syn.foreignAcks  = stats.tcpBadAckDropped;
    }

    // What has a FIN sent again: a timer that ran out, a loss inferred, and a path-MTU report that takes SND.NXT back,
    // each counted before the FIN goes. A loss probe is counted once it is away (finHadReason).
    [[nodiscard]] std::uint32_t counted() const {
        auto const& stats = link_.stack.host.stats;
        return stats.tcpRetransmitTimeouts + stats.tcpFastRetransmits + stats.tcpSackRetransmits
             + stats.tcpPathMtuReductions;
    }

    void finGoes(Connection& one,
                 bool        taken) {
        auto& fin   = one.fin;
        fin.offered = true;
        if(!taken) { return; }
        auto const* conn   = findConn(link_.stack, one.theirs, one.ours);
        auto const  probes = link_.stack.host.stats.tcpLossProbes;
        // (A partial acknowledgement in a recovery asks for the next copy, and is not counted: NewReno.)
        bool const reason = !fin.taken || conn == nullptr || conn->fastRecovery
                         || fin.reasons != counted() || fin.probes != probes;
        fin         = {.offered = true, .taken = true, .reasons = counted(), .probes = probes};
        finJudged_  = one.number;
        finUnasked_ = !reason;
    }

    // The FIN staged last, when the stack comes back from it: a loss probe is counted by now.
    void finHadReason() {
        std::size_t const number = std::exchange(finJudged_, 0U);
        if(number == 0) { return; }
        auto const probes = link_.stack.host.stats.tcpLossProbes;
        auto const one    = std::ranges::find(connections_, number, &Connection::number);
        if(one == connections_.end()) { return; }
        bool const isProbe = std::exchange(one->fin.probes, probes) != probes;
        if(finUnasked_ && !isProbe) { broken("our FIN went again and nothing asked for it"); }
    }

    void firstStays() {
        if(begun_ != nullptr && (ring_.empty() || first()->data().data() != begun_)) {
            broken("the frame the driver had begun is not the ring's first any more");
        }
    }

    [[nodiscard]] Packet<Traits> const* first() { return ring_.front(); }

    // Our SYN waits for this (Tcp::sendOwedControl).
    [[nodiscard]] bool neighbourKnown(IpAddr const& peer) const {
        return peer.isV6() ? link_.stack.ndp.lookup(peer.v6()).has_value()
                           : link_.stack.arp.lookup(peer.v4()).has_value();
    }

    void owesNothing() {
        bool const refused = std::exchange(refused_, false);
        arriving_          = {};
        if(ring_.full() || refused || link_.refuseFrames
           || link_.stack.host.stats.packetPoolExhausted != 0)
        {
            return;
        }
        for(auto const& half : link_.stack.tcp.backlog.entries) {
            if(half.active && !half.synAckParked && !synOffered(half.localPort, half.remotePort)) {
                broken("a SYN is unanswered though the staging ring has room");
            }
        }
        for(auto const& conn : link_.stack.tcp.conns) {
            if(conn.waitsForNeighbour) { continue; }
            if(conn.state == TcpState::synSent && neighbourKnown(conn.remoteIp)
               && !synOffered(conn.localPort, conn.remotePort))
            {
                broken("our SYN waits though the staging ring has room");
            }
            bool const closing = conn.state == TcpState::finWait1 || conn.state == TcpState::closing
                              || conn.state == TcpState::lastAck;
            // One that was out when the timer ran out is the repair's, and goes behind the data it repairs.
            // Until the repair has sent it once: from then on a refused one is owed as any other.
            bool const repaired = conn.rtoRecovery && seqGt(conn.recover, conn.finSeq)
                               && seqLeq(conn.repairNext, conn.finSeq);
            if(closing && conn.finSent && conn.sndNxt == conn.finSeq + 1U && !repaired
               && !finOffered(conn.localPort, conn.remotePort))
            {
                broken("our FIN waits though the staging ring has room");
            }
            if(!synchronizedState(conn.state) && conn.state != TcpState::timeWait) { continue; }
            if(conn.ackDueAt.set() && conn.ackDueAt.reached(FuzzClock::now())) {
                broken("an acknowledgement is due and waits though the staging ring has room");
            }
            if(seqGt(conn.rcvNxt, conn.rcvWup) && !conn.ackDueAt.set()) {
                broken("octets were taken and no acknowledgement of them is owed");
            }
        }
    }

    void leave(std::size_t count) {
        gaveItsPlace();
        for(; count != 0 && !ring_.empty(); --count) {
            auto const octets = ring_.front()->data();
            // A packet used again has a younger entry than the one that gave its place away.
            auto const younger = std::ranges::find(waiting_.rbegin(),
                                                   waiting_.rend(),
                                                   octets.data(),
                                                   &Waiting::packet);
            if(younger == waiting_.rend()) { broken("a frame left that was never staged"); }
            // Taken out of the list, whose entries move up below while it is still asked for.
            Waiting const gone = std::move(*younger);
            if(!std::ranges::equal(octets, gone.octets)) {
                broken("a frame changed while it waited in the staging ring");
            }
            auto const index = static_cast<std::size_t>(waiting_.rend() - younger) - 1U;
            if(index != 0
               && (Traits::txStagingReserve == 0 || !mayHaveGivenItsPlace(waiting_.front(), gone)))
            {
                broken("a frame left before one staged earlier");
            }
            for(std::size_t i = 0; i < index; ++i) {
                if(mayHaveGivenItsPlace(waiting_[i], gone)) { replaced(waiting_[i], gone); }
            }
            std::size_t at = 0;
            std::erase_if(waiting_, [&](Waiting const& one) {
                std::size_t const i = at++;
                return i == index || (i < index && mayHaveGivenItsPlace(one, gone));
            });
            ring_.pop();
            begun_ = nullptr;
        }
        if(ring_.empty() && !waiting_.empty()) { broken("a staged frame never left"); }
    }

    static void replaced(Waiting const& old,
                         Waiting const& by) {
        if(!old.segment || !old.plain) {
            broken("a frame that is no plain acknowledgement never left");
        }
        if(!by.segment || !by.plain) {
            broken("a frame took an acknowledgement's place and is none");
        }
        auto const& was = *old.segment;
        auto const& is  = *by.segment;
        if(seqLt(Seq{is.ack}, Seq{was.ack})
           || seqLt(Seq{is.ack} + is.window, Seq{was.ack} + was.window)
           || (was.hasTimestamps
               && (!is.hasTimestamps || seqLt(Seq{is.tsVal}, Seq{was.tsVal})
                   || seqLt(Seq{is.tsEcr}, Seq{was.tsEcr}))))
        {
            broken("an older acknowledgement took a newer one's place");
        }
    }

    Link&                   link_;
    TxStagingRing<Traits>   ring_{};
    std::vector<Waiting>    waiting_{};   // staged and not known to have left, the oldest first
    std::vector<Connection> connections_{};
    std::size_t             numbers_{0};   // given to connections so far
    std::size_t      finJudged_{0};   // whose FIN was staged last, till the stack is back from it
    bool             finUnasked_{false};   // nothing asked for that one, unless it is a loss probe
    Arriving         arriving_{};
    std::byte const* begun_{nullptr};
    std::optional<std::size_t> most_{};   // frames the ring may hold now (takesAPlace)
    std::size_t                holds_{0};
    std::size_t                refuse_{0};
    std::uint32_t              repeatedSyns_{0};   // up to the last pass
    bool                       refused_{false};
    bool                       gone_{false};   // the link
};

}   // namespace

extern "C" int LLVMFuzzerTestOneInput(std::uint8_t const* data,
                                      std::size_t         size) {
    Reader in{data, size};
    FuzzClock::reset();
    NetFuzz::NullLink link{};
    auto&             stack = link.stack;
    using Stats             = decltype(stack.host.stats);
    stack.host.secret       = NetFuzz::testKey(0x7c9U);
    stack.arp.insert(peerIp, peerMac, FuzzClock::now());
    (void)stack.tcpListen(listenPort);
    // Every frame of a step is judged at its end.
    link.keepFrames = true;
    std::optional<Crowd<NetFuzz::NullLink>> crowd;
    if constexpr(crowded) { crowd.emplace(link); }
    std::optional<Staging<NetFuzz::NullLink>> staging;
    if constexpr(staged) { staging.emplace(link); }
    // The driver's turn, at the end of a step; and in the endings, where it takes every frame at once.
    auto const driver = [&] {
        if constexpr(staged) { staging->judge(); }
    };
    auto const driverTakesAll = [&] {
        if constexpr(staged) { staging->takesAll(); }
    };
    auto const noRoom = [&] { return staging && staging->full(); };

    // ---- starting state -------------------------------------------------
    std::uint8_t const start = in.u8();
    std::uint8_t const low   = in.u8();
    if constexpr(staged) { staging->comesRoundAfter(low & 0x0fU); }
    std::size_t const   where = start >> 5U;
    std::uint32_t const peerIss
      = where < peerShifts.size() ? peerShifts[where] + 1000U + low : 0xffffffffU - low;
    bool const active = (start & 0x01U) != 0;
    bool const full   = (start & 0x02U) != 0;
    Offer      offer{.sack        = (start & 0x04U) != 0,
                     .timestamps  = (start & 0x08U) != 0,
                     .windowScale = (start & 0x10U) != 0,
                     .shift       = static_cast<std::uint8_t>(low & 0x0fU)};
    // The peer's timestamp clock: a millisecond clock from an origin the ISS octet moves, near the wrap for the
    // high ones.
    std::uint32_t const peerClockOrigin = (static_cast<std::uint32_t>(low) << 24U) | 0x1000U;
    auto const          peerClock       = [&] {
        return peerClockOrigin
             + static_cast<std::uint32_t>(FuzzClock::now().time_since_epoch().count());
    };
    std::uint16_t localPort = listenPort;
    Wire          wire{};
    Application   app{};

    decltype(stack.tcp.conns.data()) c = nullptr;
    OwedNothing                      owedNothing{};
    KeptAlive                        keptAlive{};
    Deserted                         deserted{};
    Limit                            limit{};
    // A timestamp sent in the script's raw options: TS.Recent may lie ahead of the peer's clock since (KeptAlive).
    bool rawTimestamps = false;
    // The connections the script accepted, beside `c`.
    std::vector<decltype(stack.tcp.conns.data())> accepted;
    if(active) {
        link.lastFrame.clear();
        c = stack.tcp.connect(IpAddr{peerIp}, peerPort, FuzzClock::now());
        if(c != nullptr) {
            localPort      = c->localPort;
            auto const syn = lastTcpSegment(link.lastFrame);
            if(full && syn && (syn->flags & tcp_flag::syn) != 0) {
                offer.tsVal     = peerClock();
                offer.tsEcr     = syn->tsVal;
                auto const opts = synOptions(offer, /*mss=*/true);
                auto       synAck
                  = segmentWithOptions(peerPort,
                                       localPort,
                                       peerIss,
                                       syn->seq + 1,
                                       static_cast<std::uint8_t>(tcp_flag::syn | tcp_flag::ack),
                                       65535,
                                       std::span<std::byte const>{opts});
                deliver(stack, synAck);
            }
        }
    } else {
        offer.tsVal    = peerClock();
        auto const opt = synOptions(offer, /*mss=*/false);
        auto       syn = segmentWithOptions(peerPort,
                                            listenPort,
                                            peerIss,
                                            0,
                                            tcp_flag::syn,
                                            65535,
                                            std::span<std::byte const>{opt});
        deliver(stack, syn);
        auto const* half = findHalfOpen(stack, peerPort, listenPort);
        if(full && half != nullptr) {
            // Our SYN-ACK: its timestamp is what the third leg echoes.
            (void)observe(stack, link.frames, wire, localPort);
            link.frames.clear();
            std::vector<std::byte> ts;
            if(offer.timestamps) { putTimestamps(ts, peerClock(), wire.tsVal); }
            auto third = segmentWithOptions(peerPort,
                                            listenPort,
                                            peerIss + 1,
                                            (half->iss + 1U).value(),
                                            tcp_flag::ack,
                                            65535,
                                            std::span<std::byte const>{ts});
            deliver(stack, third);
        }
        c = findConn(stack, peerPort, listenPort);
    }
    stack.tcp.service(FuzzClock::now());
    (void)observe(stack, link.frames, wire, localPort);
    limit.step(link.frames, localPort, false, FuzzClock::now());
    driver();
    // Keep a handle on the slot whatever state it ends up in: the script may
    // close and reopen, and the invariants are about the slot.
    if(c == nullptr) { c = stack.tcp.conns.data(); }
    owedNothing.note(*c, FuzzClock::now());

    std::vector<std::byte> payload;
    payload.reserve(2048);
    std::vector<std::byte> scratch(4096);
    // The script's ending (op 15), when it chose one: else the peer falls silent.
    std::optional<std::uint8_t> ending;

    // ---- the script -----------------------------------------------------
    for(int steps = 0; steps < 64 && !in.empty(); ++steps) {
        link.frames.clear();
        if constexpr(crowded) { crowd->begin(); }
        // The peer stays known: an address that expired would hold every answer behind a resolution the peer
        // never gives, and the rules below would judge nothing.
        stack.arp.insert(peerIp, peerMac, FuzzClock::now());
        std::uint8_t const op = in.u8();
        follow(app, *c);
        auto const abandoned    = stack.host.stats.tcpRxHoldAbandoned;
        auto const userTimeouts = stack.host.stats.tcpUserTimeouts;
        auto const giveups      = stack.host.stats.tcpKeepaliveGiveups;
        auto const refused      = stack.host.stats.tcpSegmentsRefused;
        auto const poolEmpty    = stack.host.stats.packetPoolExhausted;
        auto const synAcksAgain = stack.host.stats.tcpSynAcksRepeated;
        bool const watchedOpen  = c->state != TcpState::closed;
        bool const refusing     = link.refuseFrames;
        auto const forwardRto   = ForwardRtoLiveness::note(*c);

        if((op & 0xc0) == 0xc0) {
            // Application side - or, in the shapes that have them, the other peers and theirs (Crowd). The slot `c`
            // names may be one of those meanwhile: then it is not this application's to read or to close.
            std::size_t action = op & 0x0fU;
            if constexpr(crowded) {
                if((op & 0x30U) != 0) {
                    crowd->act(op, in.u8());
                    action = theCrowds;
                } else if(action < 5 && crowd->owns(c)) {
                    action = theCrowds;
                }
            }
            // In those with a staging ring it is the driver's, or one more connection of ours.
            if constexpr(staged) {
                if((op & 0x30U) != 0) {
                    auto const how = in.u8();
                    if((op & 0x0cU) != 0x0cU) {
                        staging->act(op, how);
                    } else if(accepted.size() < 4) {
                        auto* const more = stack.tcp.connect(
                          IpAddr{peerIp},
                          static_cast<std::uint16_t>(peerPort + 16 + (how & 7U)),
                          FuzzClock::now());
                        if(more != nullptr && more != c) { accepted.push_back(more); }
                    }
                    action = theCrowds;
                }
            }
            // A handle that is gone writes, reads and closes nothing: what waited unread went back with it.
            if(action < 5 && !c->used) { action = theCrowds; }
            switch(action) {
            case theCrowds: break;
            case 0:
                {
                    auto const n    = std::min<std::size_t>(in.u16(), 4000);
                    auto const from = c->iss.value() + 1U + app.queued;
                    for(std::size_t i = 0; i < n; ++i) {
                        scratch[i]
                          = std::byte{streamByte(from + static_cast<std::uint32_t>(i), ourStream)};
                    }
                    app.queued += static_cast<std::uint32_t>(
                      c->send(std::span<std::byte const>{scratch.data(), n}));
                    break;
                }
            case 1:
                {
                    std::size_t const queued = c->rx.size();
                    auto const got = c->receive(std::span<std::byte>{scratch.data(), in.u8()});
                    checkRead(app, *c, got, queued);
                    break;
                }
            case 2: c->close(); break;
            case 3:
                stack.tcp.release(c);
                app = Application{};
                break;
            case 4:
                {
                    std::size_t const queued = c->rx.size();
                    if(auto view = c->receiveView()) {
                        auto const shown = view.bytes();
                        auto const take  = std::min<std::size_t>(in.u8(), shown.size());
                        checkRead(app, *c, shown.first(take), queued);
                        view.commit(take);
                    }
                    break;
                }
            case 5:
                // What the application accepts it has to let go of again (at the end, below).
                if(auto* const taken = stack.tcp.accept(listenPort)) { accepted.push_back(taken); }
                break;
            case 6:
                {
                    // A second peer SYNs the listener: exercises the listen backlog and its eviction of the
                    // oldest half-open. With bit 3 it acknowledges our SYN-ACK too, and is one more connection
                    // holding its share of the buffers - a shared arena's reservation - which the watched
                    // connection then cannot borrow, until the application accepts it and lets it go.
                    auto const which = in.u8();
                    auto const port  = static_cast<std::uint16_t>(peerPort + 1 + (which & 7U));
                    auto syn = segment(port, listenPort, peerIss + 5000, 0, tcp_flag::syn, 65535);
                    deliver(stack, syn);
                    auto const* half = findHalfOpen(stack, port, listenPort);
                    if((which & 8U) != 0 && half != nullptr) {
                        auto ack = segment(port,
                                           listenPort,
                                           peerIss + 5001,
                                           (half->iss + 1U).value(),
                                           tcp_flag::ack,
                                           65535);
                        deliver(stack, ack);
                    }
                    break;
                }
            case 7: link.refuseFrames = !link.refuseFrames; break;
            case 14:
                {
                    // A router on the path reports a datagram of ours too big (RFC 1191 section 4), quoting a
                    // sequence number in flight or just outside it (RFC 5927 section 7.2 has the latter ignored).
                    auto const                         how = in.u8();
                    std::uint16_t const                mtu = tooBigMtus[(how >> 2U) & 7U];
                    std::array<std::uint32_t, 4> const quoted{c->sndUna.value(),
                                                              (c->sndNxt - 1U).value(),
                                                              c->sndNxt.value(),
                                                              (c->sndUna - 1U).value()};
                    auto const reductions = stack.host.stats.tcpPathMtuReductions;
                    auto       report     = tooBig(localPort, quoted[how & 3U], mtu);
                    link.receive(std::span<std::byte>{report});
                    // Taken by the incarnation the wire record is about: nothing larger from it from here on.
                    auto const* taken = findConn(stack, peerPort, localPort);
                    if(stack.host.stats.tcpPathMtuReductions != reductions && taken != nullptr
                       && wire.known && taken->iss.value() == wire.iss)
                    {
                        wire.mostDatagram = std::min(wire.mostDatagram.value_or(datagramAfter(mtu)),
                                                     datagramAfter(mtu));
                    }
                    break;
                }
            case 15: ending = in.u8(); break;
            default:
                {
                    // Time passes: enough to fire any timer in the engine,
                    // graded so short and long waits are both reachable.
                    auto const t  = in.u8();
                    auto const ms = (t < 200) ? t : (t < 240) ? (t - 190) * 100 : (t - 230) * 2000;
                    link.tick(std::chrono::milliseconds{ms});
                    break;
                }
            }
            stack.tcp.service(FuzzClock::now());
            if constexpr(crowded) { crowd->judge(); }
            (void)observe(stack,
                          link.frames,
                          wire,
                          localPort,
                          stack.host.stats.tcpRxHoldAbandoned != abandoned);
        } else {
            // Peer side: one segment.
            std::uint8_t const flags = op & 0x3f;   // FIN SYN RST PSH ACK URG
            bool const         plain = (op & 0x40) != 0;
            bool const         bare  = (op & 0x80) != 0;
            // A handshake still in the listen backlog has no slot yet: the
            // sequence numbers are anchored on the half-open instead.
            auto const*   conn      = findConn(stack, peerPort, localPort);
            std::uint32_t rcvAnchor = c->rcvNxt.value();
            std::uint32_t sndAnchor = c->sndNxt.value();
            std::uint32_t unaAnchor = c->sndUna.value();
            if(c->state == TcpState::closed) {
                if(auto const* half = findHalfOpen(stack, peerPort, localPort)) {
                    rcvAnchor = (half->irs + 1U).value();
                    sndAnchor = (half->iss + 1U).value();
                    unaAnchor = sndAnchor;
                }
            }
            auto const seq  = relative(rcvAnchor, in.u8(), plain);
            auto const ack  = relative(sndAnchor, in.u8(), plain);
            auto const wnd  = in.u16();
            auto const len  = length(in.u8());
            auto const kind = in.u8();   // option block selector

            std::vector<std::byte> opts;
            bool                   timestamped = false;
            if(kind > 0 && kind < 0x80) {
                // Options: fuzzer-controlled bytes, bounded to the 40-byte
                // option area. The parser's kind/length walk is the target.
                auto const raw = in.take(std::min<std::size_t>(kind, 40));
                // Padded here to the header's multiple of four octets, as segmentWithOptions would: a timestamp whose
                // last octets are the padding is whole to the stack.
                opts.resize((raw.size() + 3) / 4 * 4);
                if(!raw.empty()) { std::memcpy(opts.data(), raw.data(), raw.size()); }
                // A timestamp among them, as the stack's parser reads it (RFC 9293 section 3.1: kind, length).
                for(std::size_t at = 0; at + 1 < opts.size();) {
                    auto const option = std::to_integer<std::uint8_t>(opts[at]);
                    auto const octets = std::to_integer<std::uint8_t>(opts[at + 1]);
                    if(option == 0) { break; }
                    if(option == 1) {
                        ++at;
                        continue;
                    }
                    if(option == 8 && octets == 10 && at + octets <= opts.size()) {
                        timestamped   = true;
                        rawTimestamps = true;
                    }
                    if(octets < 2) { break; }
                    at += octets;
                }
            } else if(!bare) {
                // The peer's own options: the timestamp it agreed to send on every segment (RFC 7323 section 3.2),
                // and for a selector from 0x80 SACK blocks over what we sent (RFC 2018 section 3), each an offset
                // from SND.UNA (u16) and a length in eights (u8).
                if(offer.timestamps) {
                    putTimestamps(opts, peerClock(), wire.tsVal);
                    timestamped = true;
                }
                if(kind >= 0x80) {
                    std::size_t const blocks
                      = std::min<std::size_t>(1U + (kind & 3U), offer.timestamps ? 3U : 4U);
                    opts.insert(opts.end(),
                                {std::byte{1},
                                 std::byte{1},
                                 std::byte{5},
                                 std::byte{static_cast<std::uint8_t>(2 + 8 * blocks)}});
                    for(std::size_t b = 0; b < blocks; ++b) {
                        std::uint32_t const away = in.u16();
                        std::uint32_t const left
                          = (kind & 0x40U) != 0 ? unaAnchor - away : unaAnchor + away;
                        std::uint32_t const right
                          = left + (static_cast<std::uint32_t>(in.u8()) + 1U) * 8U;
                        put32(opts, left);
                        put32(opts, right);
                    }
                }
            }

            // The peer's stream at these sequence numbers - the SYN takes the first. The input's octets are still
            // consumed, so a segment's length is what it takes of the input.
            (void)in.take(len);
            std::uint32_t const first = seq + ((flags & tcp_flag::syn) != 0 ? 1U : 0U);
            payload.resize(len);
            for(std::size_t i = 0; i < len; ++i) {
                payload[i]
                  = std::byte{streamByte(first + static_cast<std::uint32_t>(i), peerStream)};
            }

            Before<Stats> before{};
            // The right edge of the right-most SACK block: what the stack holds beyond RCV.NXT, the furthest end.
            std::optional<std::uint32_t> sackEdge;
            if constexpr(NetFuzz::FuzzTraits::tcpSack) {
                for(auto const& block : stack.tcp.outOfOrder().blocks()) {
                    if(conn == nullptr || !conn->sack.ok || block.owner != conn
                       || !seqGt(block.seq, conn->rcvNxt))
                    {
                        continue;
                    }
                    Seq const end = block.seq + block.len + (block.fin ? 1U : 0U);
                    if(!sackEdge || seqGt(end, Seq{*sackEdge})) { sackEdge = end.value(); }
                }
            }
            // What the wire showed when the segment arrived: frames the stack sends in answer must not make an
            // acknowledgement of data not yet sent look acceptable, or a reset beyond the window look inside it.
            Wire const wireBefore = wire;
            if(conn != nullptr) {
                std::uint32_t const room = static_cast<std::uint32_t>(conn->rx.freeSpace());
                std::uint32_t const offered
                  = seqGt(conn->rcvAdv, conn->rcvNxt) ? conn->rcvAdv - conn->rcvNxt : 0U;
                before = Before<Stats>{
                  .found  = true,
                  .state  = conn->state,
                  .rcvNxt = conn->rcvNxt.value(),
                  .rcvWup = conn->rcvWup.value(),
                  .sndUna = conn->sndUna.value(),
                  .highestSent
                  = (seqGt(conn->sndMax, conn->sndNxt) ? conn->sndMax : conn->sndNxt).value(),
                  .timestamps = conn->ts.ok,
                  .room       = conn->rx.freeSpace(),
                  .window     = std::max(room, offered),
                  .sndWnd     = conn->sndWnd,
                  .haveRecent = conn->ts.haveRecent,
                  .tsRecent   = conn->ts.recent.value(),
                  .lastHeard  = conn->lastHeard.time_since_epoch().count(),
                  .sackEdge   = sackEdge,
                  .stats      = stack.host.stats};
            }
            // Whose limit an answer to this segment comes out of: the connection's, or the handshake's in the
            // backlog (Limit), by its ISS.
            auto const* half = conn == nullptr ? findHalfOpen(stack, peerPort, localPort) : nullptr;
            bool const  limited = conn != nullptr || half != nullptr;
            if(!limited) { limit.given.reset(); }
            std::uint32_t const limitIss = conn != nullptr ? conn->iss.value()
                                         : half != nullptr ? half->iss.value()
                                                           : 0U;
            // A segment the connection has to take (KeptAlive): an acknowledgement alone, at the RCV.WUP the wire
            // shows or at RCV.NXT, of everything the wire shows sent, with the peer's own options.
            bool const raw   = kind > 0 && kind < 0x80;
            bool const sacks = !raw && !bare && kind >= 0x80;
            bool const certain
              = before.found && conn->iss.value() == wireBefore.iss
             && (before.state == TcpState::established || before.state == TcpState::closeWait)
             && flags == tcp_flag::ack && len == 0 && !raw && !sacks && wireBefore.known
             && wireBefore.haveAck && (seq == wireBefore.lastAck || seq == before.rcvNxt)
             && ack == wireBefore.highestSent
             && (!before.timestamps || (timestamped && !rawTimestamps)) && link.refused == 0
             && stack.host.stats.tcpSegmentsRefused == 0
             && stack.host.stats.packetPoolExhausted == 0;
            if constexpr(staged) {
                std::uint32_t const fin = (flags & tcp_flag::fin) != 0 ? 1U : 0U;
                staging->arriving(conn, first + static_cast<std::uint32_t>(len) + fin, len);
            }
            // An acknowledgement of something before is due already: a link without room refused it (Tcp::stillOwed).
            bool const  due     = conn != nullptr && conn->ackDueAt.reached(FuzzClock::now());
            Stats const counted = stack.host.stats;
            auto        seg     = segmentWithOptions(peerPort,
                                                     localPort,
                                                     seq,
                                                     ack,
                                                     flags,
                                                     wnd,
                                                     std::span<std::byte const>{opts},
                                                     std::span<std::byte const>{payload});
            deliver(stack, seg);
            if(certain) { keptAlive.taken(*conn, FuzzClock::now()); }
            stack.tcp.service(FuzzClock::now());
            if constexpr(crowded) {
                crowd->touched(findConn(stack, peerPort, localPort));
                crowd->judge();
            }
            bool const acked = observe(stack,
                                       link.frames,
                                       wire,
                                       localPort,
                                       stack.host.stats.tcpRxHoldAbandoned != abandoned);
            // The keepalive may give up in the step's own service: a segment the first step refuses is no word
            // from the peer and does not hold it back (Tcp::refuse, as Linux moves rcv_tstamp in tcp_ack only), so a
            // reset or a SYN after the last unanswered probe finds the connection closed by the keepalive, not by
            // itself. So may the user timeout, which a segment that delivers nothing does not hold back either: a
            // reset inside the window, challenged as RFC 5961 section 3.2 has it, in the step whose service the
            // timeout ended in, found the connection closed by the timeout and was blamed for it. Only the rules a
            // close trips are excused then (conduct): what the segment drew before the service - the answer, the
            // challenge, what it took - is judged as in any other step. Excused whole, the step's segment went
            // unjudged.
            bool const timerGaveUp
              = conn != nullptr && conn->state == TcpState::closed
             && ((stack.host.stats.tcpKeepaliveGiveups != before.stats.tcpKeepaliveGiveups
                  && conn->reason() == TcpCloseReason::keepalive)
                 || (stack.host.stats.tcpUserTimeouts != before.stats.tcpUserTimeouts
                     && conn->reason() == TcpCloseReason::userTimeout));
            conduct(before,
                    stack.host.stats,
                    findConn(stack, peerPort, localPort),
                    wireBefore,
                    flags,
                    seq,
                    ack,
                    len,
                    timestamped,
                    acked,
                    link.refuseFrames || noRoom(),
                    timerGaveUp);
            // RFC 5961 section 7 (Limit): an answer held back needs one given within the interval; one given - a
            // challenge, or the acknowledgement of a segment that is not acceptable and carries nothing (or a SYN),
            // not held back - is the connection's (or the handshake's) one for the interval. A handshake the segment
            // completed handed the rest of it to its new connection, and what was answered then was the connection's:
            // its limit is its own from the start, as Linux's child socket does not take the request's
            // last_oow_ack_time (tcp_create_openreq_child) - the handshake's challenge and the connection's may come
            // in one instant.
            auto const* const after    = findConn(stack, peerPort, localPort);
            bool const        promoted = conn == nullptr && half != nullptr && after != nullptr
                                      && after->iss.value() == limitIss;
            auto const&       stats    = stack.host.stats;
            bool const heldBack = stats.tcpChallengeAcksSkipped != counted.tcpChallengeAcksSkipped
                               || stats.tcpOutOfWindowLimited != counted.tcpOutOfWindowLimited;
            if(heldBack) { limit.heldBack(FuzzClock::now()); }
            // A handshake in the backlog sends its SYN-ACK, resets and answers of the limited kind - nothing else:
            // one it held back did not leave all the same. (A connection's step may carry a keepalive or a delayed
            // acknowledgement of the same shape, which the wire does not tell apart.)
            if(heldBack && conn == nullptr && half != nullptr && !promoted
               && Limit::acknowledged(link.frames, localPort))
            {
                broken("a handshake sent an answer it held back (RFC 5961 section 7)");
            }
            // The answer to a segment that is not acceptable, of the limited kind - of a connection or of a handshake
            // in the backlog (tcp_check_req) alike: all but one with octets or a FIN and no SYN, which Linux's
            // tcp_oow_rate_limited answers every time ("Data packets without SYNs are not likely part of an ACK
            // loop"). Not in a step that held an answer back: an acknowledgement that left then was another's - a
            // keepalive beside a SYN whose challenge was held back (rule_a_held_back_syn_beside_a_keepalive).
            bool const exempt
              = (len != 0 || (flags & tcp_flag::fin) != 0) && (flags & tcp_flag::syn) == 0;
            // A keepalive probe that left in the step's service is not the answer: a PAWS-dropped acknowledgement
            // from behind RCV.NXT draws none (Tcp::pawsReject), and a probe beside it was taken for one, so the next
            // segment's answer in the same instant looked like a second (rule_keepalive_probe_beside_a_paws_drop).
            std::optional<std::uint32_t> const probe
              = conn != nullptr && stats.tcpKeepaliveProbes != counted.tcpKeepaliveProbes
                ? std::optional{(conn->sndNxt - 1U).value()}
                : std::nullopt;
            bool const answered
              = probe ? Limit::acknowledged(link.frames, localPort, probe) : acked;
            // Nor is the one that was due before the step, beside the same kind of segment: that one, and no second
            // (rule_due_acknowledgement_beside_a_paws_drop: a FIN's answer, which spends nothing, had been refused).
            bool const drawsNone = conn != nullptr && stats.tcpPawsDropped != counted.tcpPawsDropped
                                && !exempt && (flags & tcp_flag::ack) != 0
                                && (flags & tcp_flag::syn) == 0
                                && seqLt(Seq{seq}, Seq{before.rcvNxt});
            bool const theDueOne
              = due && drawsNone && Limit::acknowledgements(link.frames, localPort, probe) == 1;
            bool const outsideAnswered
              = !exempt && (flags & tcp_flag::rst) == 0 && answered && !heldBack && !theDueOne
             && (stats.tcpRxEmptyOutOfWindow != counted.tcpRxEmptyOutOfWindow
                 || stats.tcpRxOutOfWindow != counted.tcpRxOutOfWindow
                 || stats.tcpPawsDropped != counted.tcpPawsDropped);
            // A handshake's SYN-ACK sent again for the peer's SYN repeated is of the limited kind too (Linux's
            // tcp_check_req re-sends it under tcp_oow_rate_limited).
            bool const synAckAgain = stats.tcpSynAcksRepeated != counted.tcpSynAcksRepeated;
            if(limited
               && (stats.tcpChallengeAcks != counted.tcpChallengeAcks || outsideAnswered
                   || synAckAgain))
            {
                limit.gave(limitIss, conn == nullptr && !promoted, FuzzClock::now());
            }
        }
        owedNothing.judge(*c,
                          watchedOpen && c->state == TcpState::closed
                            && c->reason() == TcpCloseReason::userTimeout
                            && stack.host.stats.tcpUserTimeouts != userTimeouts,
                          FuzzClock::now());
        owedNothing.note(*c, FuzzClock::now());
        keptAlive.judge(*c,
                        watchedOpen && c->state == TcpState::closed
                          && c->reason() == TcpCloseReason::keepalive
                          && stack.host.stats.tcpKeepaliveGiveups != giveups,
                        FuzzClock::now());
        limit.step(link.frames,
                   localPort,
                   link.refuseFrames || noRoom() || stack.host.stats.tcpSegmentsRefused != refused
                     || stack.host.stats.packetPoolExhausted != poolEmpty
                     || stack.host.stats.tcpSynAcksRepeated != synAcksAgain,
                   FuzzClock::now());
        ForwardRtoLiveness::judge(forwardRto,
                                  *c,
                                  link.frames,
                                  localPort,
                                  refusing || link.refuseFrames || noRoom()
                                    || stack.host.stats.tcpSegmentsRefused != refused
                                    || stack.host.stats.packetPoolExhausted != poolEmpty);
        invariants(*c);
        for(auto const& other : stack.tcp.conns) { invariants(other); }
        deserted.judge(stack.tcp, stack.host.stats.tcpConnectionsRefused, FuzzClock::now());
        driver();
        if(ending) { break; }
    }

    link.refuseFrames = false;
    driverTakesAll();
    if constexpr(crowded) {
        auto const watched = [&] {
            (void)observe(stack, link.frames, wire, localPort, /*gaveIn=*/true);
            link.frames.clear();
            crowd->begin();
        };
        link.frames.clear();
        crowd->begin();
        crowd->ending(watched);
        crowd->letGo(c);
        watched();
    }
    // The cooperative ending (op 15, bit 0): the peer answers what the stack sends, at once - a segment at RCV.NXT
    // acknowledging all the wire shows sent, with the timestamp they agreed and a window that takes anything - the
    // application reads all and closes, and the peer sends its FIN first (bit 1) or once ours is out. Both sides
    // close, and the connection ends as RFC 9293 section 3.6 has it - TIME-WAIT, or CLOSED from LAST-ACK - by no timer:
    // not by a reset, not by the retransmission limit, the keepalive or FIN-WAIT-2's limit. The user timeout may
    // still end it, for a debt from before the ending (OwedNothing judges that). Judged for the watched connection,
    // synchronized, its handle held (`used`), the incarnation the wire record is about.
    if(ending && (*ending & 1U) != 0) {
        bool const peerFirst = (*ending & 2U) != 0;
        // The application accepts the connection the peer opened: one never accepted is the engine's to reclaim, and
        // its slot forgets how it closed (Tcp::release).
        while(c->isServer && !c->accepted) {
            auto* const taken = stack.tcp.accept(listenPort);
            if(taken == nullptr) { break; }
            accepted.push_back(taken);
        }
        auto const* watched = findConn(stack, peerPort, localPort);
        if(watched == c && c->used && (!c->isServer || c->accepted) && synchronizedState(c->state)
           && wire.known && c->iss.value() == wire.iss)
        {
            std::size_t    second = 0;
            constexpr auto rounds = static_cast<std::size_t>(
              (NetFuzz::FuzzTraits::tcpUserTimeout + 2 * NetFuzz::FuzzTraits::tcpRtoMax)
              / std::chrono::seconds{1});
            for(; second < rounds; ++second) {
                if(findConn(stack, peerPort, localPort) != c || c->state == TcpState::timeWait) {
                    break;
                }
                link.frames.clear();
                stack.arp.insert(peerIp, peerMac, FuzzClock::now());
                follow(app, *c);
                for(;;) {
                    std::size_t const queued = c->rx.size();
                    auto const        got    = c->receive(std::span<std::byte>{scratch});
                    checkRead(app, *c, got, queued);
                    if(got.empty()) { break; }
                }
                if(!peerFirst || c->peerClosed) { c->close(); }
                bool const fin
                  = !c->peerClosed
                 && (peerFirst || c->state == TcpState::finWait1 || c->state == TcpState::finWait2);
                std::vector<std::byte> options;
                if(c->ts.ok) {
                    // The peer's clock, never behind what it stamped before (the script's raw options may have).
                    std::uint32_t stamp = peerClock();
                    if(c->ts.haveRecent && seqLt(Seq{stamp}, c->ts.recent)) {
                        stamp = c->ts.recent.value();
                    }
                    putTimestamps(options, stamp, wire.tsVal);
                }
                std::uint32_t const ack
                  = seqGt(Seq{wire.highestSent}, c->sndUna) ? wire.highestSent : c->sndUna.value();
                auto seg = segmentWithOptions(
                  peerPort,
                  localPort,
                  c->rcvNxt.value(),
                  ack,
                  static_cast<std::uint8_t>(tcp_flag::ack | (fin ? tcp_flag::fin : 0U)),
                  65535,
                  std::span<std::byte const>{options});
                deliver(stack, seg);
                stack.tcp.service(FuzzClock::now());
                (void)observe(stack, link.frames, wire, localPort);
                driver();
                link.frames.clear();
                auto const userTimeouts = stack.host.stats.tcpUserTimeouts;
                bool const watchedOpen  = c->state != TcpState::closed;
                link.tick(std::chrono::seconds{1});
                (void)observe(stack, link.frames, wire, localPort);
                driver();
                owedNothing.judge(*c,
                                  watchedOpen && c->state == TcpState::closed
                                    && c->reason() == TcpCloseReason::userTimeout
                                    && stack.host.stats.tcpUserTimeouts != userTimeouts,
                                  FuzzClock::now());
                owedNothing.note(*c, FuzzClock::now());
            }
            bool const ended = c->state == TcpState::timeWait
                            || (c->state == TcpState::closed
                                && (c->reason() == TcpCloseReason::peerFin
                                    || c->reason() == TcpCloseReason::userTimeout));
            if(!ended) {
                std::fprintf(stderr,
                             "fuzz_tcp: after %zu s, state %u, closed for reason %u\n",
                             second,
                             static_cast<unsigned>(c->state),
                             static_cast<unsigned>(c->reason()));
                broken(
                  "a cooperative ending did not end the connection as both sides closed (RFC 9293 "
                  "section 3.6)");
            }
        }
    }
    // Let every timer run out so TIME_WAIT, keepalive and retransmission
    // exhaustion all end somewhere, the application still holding its handle.
    for(int i = 0; i < 40; ++i) {
        link.frames.clear();
        stack.arp.insert(peerIp, peerMac, FuzzClock::now());
        auto const userTimeouts = stack.host.stats.tcpUserTimeouts;
        auto const giveups      = stack.host.stats.tcpKeepaliveGiveups;
        bool const watchedOpen  = c->state != TcpState::closed;
        link.tick(std::chrono::seconds{2});
        (void)observe(stack, link.frames, wire, localPort);
        driver();
        owedNothing.judge(*c,
                          watchedOpen && c->state == TcpState::closed
                            && c->reason() == TcpCloseReason::userTimeout
                            && stack.host.stats.tcpUserTimeouts != userTimeouts,
                          FuzzClock::now());
        owedNothing.note(*c, FuzzClock::now());
        keptAlive.judge(*c,
                        watchedOpen && c->state == TcpState::closed
                          && c->reason() == TcpCloseReason::keepalive
                          && stack.host.stats.tcpKeepaliveGiveups != giveups,
                        FuzzClock::now());
    }
    invariants(*c);
    stack.tcp.release(c);
    for(auto* const taken : accepted) {
        if(taken != c) { stack.tcp.release(taken); }
    }
    // The way out (P14's check): the application lets go of everything, the peer stays silent and the link up -
    // and every connection ends by a timer of its own, every handshake in the backlog too: the retransmission limit,
    // the user timeout, the keepalive, FIN-WAIT-2's limit, TIME-WAIT. A state none of them reaches holds its slot for
    // good, which a link that is lost at once (requireNothingHeld calls onLinkLost) hides.
    auto const stillOpen = [&] {
        bool open = std::ranges::any_of(stack.tcp.conns, [](auto const& one) {
            return one.state != TcpState::closed;
        });
        for(auto const& half : stack.tcp.backlog.entries) { open = open || half.active; }
        return open;
    };
    for(auto left = wayOut; left.count() > 0 && stillOpen(); left -= std::chrono::seconds{1}) {
        link.frames.clear();
        stack.arp.insert(peerIp, peerMac, FuzzClock::now());
        link.tick(std::chrono::seconds{1});
        (void)observe(stack, link.frames, wire, localPort);
        deserted.judge(stack.tcp, stack.host.stats.tcpConnectionsRefused, FuzzClock::now());
        driver();
    }
    link.keepFrames = false;
    if(stillOpen()) {
        for(auto const& one : stack.tcp.conns) {
            if(one.state != TcpState::closed) {
                std::fprintf(stderr,
                             "fuzz_tcp: still open in state %u (rto %d, retries %u, fin sent %d, "
                             "una %u, nxt %u, "
                             "max %u, fin %u, queued %zu, used %d)\n",
                             static_cast<unsigned>(one.state),
                             one.rtoRunning ? 1 : 0,
                             static_cast<unsigned>(one.retries),
                             one.finSent ? 1 : 0,
                             one.sndUna.value(),
                             one.sndNxt.value(),
                             one.sndMax.value(),
                             one.finSeq.value(),
                             one.tx.size(),
                             one.used ? 1 : 0);
            }
        }
        broken("a connection or a handshake had no way out: open after wayOut with the link up");
    }
    // The application holds nothing now: with the link gone, nothing may stay held (HostEnvironment.hpp).
    if constexpr(staged) { staging->linkGone(); }
    NetFuzz::requireNothingHeld(stack, FuzzClock::now());
    return 0;
}

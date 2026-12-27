// Every allocation of a scenario failed, one at a time.
//
// Every caller of an allocator is supposed to cope with a refusal - a packet the pool does not have, a block the
// arena does not have, a connection slot, a backlog entry, a place to park a frame, a UDP socket, a DNS query - and in
// a test the tables never run dry, so those branches are written and never taken. The fault injector refuses on
// demand (FaultInjection.hpp): armed with a count of 0 it refuses nothing and counts the places a scenario asks
// (`consulted`, C); armed with `after = k` it refuses the k-th of them and only that one. Each scenario runs once per
// k in 0 .. C-1, for the pool (pool_exhaust), for every other table (table_full) and for the staging ring a frame
// passes on its way to the wire (stage_overflow), and every run is judged:
//
//   - it recovers by itself: the transfer completes with every octet, in order, the connection closes, the socket
//     opens, the datagram leaves and arrives, the question goes out - a refusal costs time, never the outcome;
//   - nothing is held afterwards: the census of every table (HostEnvironment.hpp) is what it was before;
//   - the counters stay consistent: the board's SendAccount compares every claimed send with the wire at each step;
//   - an out-of-order block that says it holds octets holds them (the SACK option reports what it holds) - the
//     eviction that gave up its victim before the replacement was in hand left one holding nothing.

#include "TcpLossBoard.hpp"
#include "kvasir/Net/Dns.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

using namespace Kvasir::Net;
using namespace KvasirTcpTest;
using namespace std::chrono_literals;

namespace {

int failures = 0;
int checks   = 0;

void check(bool               ok,
           std::string const& what) {
    ++checks;
    std::printf("  %-104s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

// The device's mechanisms at sizes the scenarios run the tables through: queues from a shared arena, a cache of four
// out-of-order blocks, the tail loss probe, and the fault injector compiled in.
struct FaultSizing : NetFuzz::FuzzSizing {
    static constexpr bool          faultInjection = true;
    static constexpr TcpSizing     tcp{.connections                = 2,
                                       .listeners                  = 2,
                                       .rxBytes                    = 2048,
                                       .txBytes                    = 2048,
                                       .oooBlocks                  = 4,
                                       .arenaBlocks                = 40,
                                       .arenaBlockBytes            = 128,
                                       .arenaReservedBlocksPerConn = 1};
    static constexpr PacketSizing  packets{.count = 24, .largeSlots = 2};
    static constexpr UdpSizing     udp{.sockets = 4, .rxDatagrams = 4};
    static constexpr ServiceSizing services{.txStagingFrames = 4};
    static constexpr TcpFeatures   features{.lossProbe = true};
};

static_assert(ResolvedTraits<FaultSizing>::faultInjection
              && ResolvedTraits<FaultSizing>::tcpSharedArena
              && ResolvedTraits<FaultSizing>::tcpLossProbe);

using Board = LossBoard<FaultSizing>;
using Stack = Board::Stack;

FaultInjectorT<true>& faults() { return FaultInjectorT<true>::instance(); }

// What one run of a scenario came to.
struct Outcome {
    bool          ok{true};
    std::string   why{};
    std::uint32_t consulted{};
    std::uint32_t fired{};
    std::size_t   pureAcks{};
    // Pure acknowledgements of a part of a gap filled, data still parked behind (SACK blocks): RFC 5681 section 4.2's
    // "immediate ACK", owed to every such segment - a refused segment of the peer's is a loss, and its gap is filled
    // in parts. Not counted as a refusal's cost.
    std::size_t gapAcks{};
    // Pure acknowledgements that acknowledge nothing new and move the right edge of the window: window updates. Which
    // of them travels alone and which on a data segment depends on what was refused, so they are no refusal's cost.
    // Each has to be due (windowUpdateDue), and each moves the edge on, so that the octets of the stream bound them.
    std::size_t windowUpdates{};
    std::size_t
      resent{};   // segments of ours that left again, below the highest octet already sent

    void fail(std::string const& what) {
        if(ok) { why = what; }
        ok = false;
    }
};

[[nodiscard]] bool seqBefore(std::uint32_t a,
                             std::uint32_t b) {
    return static_cast<std::int32_t>(a - b) < 0;
}

// The peer's receive side, over the board's sequence numbers: the next octet it needs, and what it holds beyond.
struct PeerReceiver {
    std::uint32_t                                        next{};
    std::vector<std::pair<std::uint32_t, std::uint32_t>> above{};   // disjoint, sorted

    void take(std::uint32_t seq,
              std::size_t   size) {
        auto const end = seq + static_cast<std::uint32_t>(size);
        if(!seqBefore(next, end)) { return; }
        above.emplace_back(seq, end);
        std::ranges::sort(above,
                          [](auto const& a, auto const& b) { return seqBefore(a.first, b.first); });
        std::vector<std::pair<std::uint32_t, std::uint32_t>> merged;
        for(auto const& range : above) {
            if(!merged.empty() && !seqBefore(merged.back().second, range.first)) {
                if(seqBefore(merged.back().second, range.second)) {
                    merged.back().second = range.second;
                }
            } else {
                merged.push_back(range);
            }
        }
        above.clear();
        for(auto const& range : merged) {
            if(!seqBefore(next, range.first)) {
                if(seqBefore(next, range.second)) { next = range.second; }
            } else {
                above.push_back(range);
            }
        }
    }

    // What a SACK option of the peer reports: the blocks above `next`, three at most (RFC 2018 section 3).
    [[nodiscard]] std::span<std::pair<std::uint32_t,
                                      std::uint32_t> const>
    blocks() const {
        return std::span{above}.first(std::min<std::size_t>(above.size(), 3));
    }
};

// The peer opens the connection and keeps at it as a peer does: its SYN again after a second (RFC 6298 section 2.1),
// and the third step again when our SYN-ACK comes again.
Stack::TcpConn* open(Board& board,
                     bool   sack) {
    for(int attempt = 0; attempt < 6; ++attempt) {
        if(auto* c = board.accepted(sack)) { return c; }
        for(int waited = 0; waited < 1000; ++waited) {
            board.run(1ms);
            auto const next = NetFuzz::halfOpenAck(board.stack, peerPort);
            if(!next) { continue; }
            std::vector<std::byte> none;
            auto                   third
              = segmentWithOptions(peerPort, listening, 1001, *next, tcp_flag::ack, 65535, none);
            deliver(board.stack, third);
            if(auto* c = findConn(board.stack, peerPort, listening)) { return c; }
        }
    }
    return nullptr;
}

// The least a window update may move the right edge (RFC 9293 section 3.8.6.2.2, MUST-39): min(Fr * RCV.BUFF,
// Eff.snd.MSS), Fr = 1/2.
constexpr std::size_t windowUpdateDue
  = std::min<std::size_t>(Board::Traits::tcpRxBytes / 2, segment_);

// The octet the board's application sends at `index` of its stream: a pattern, so that a hole, a repeat or a shift
// shows in the content.
[[nodiscard]] std::byte ours(std::size_t index) { return static_cast<std::byte>('a' + index % 23); }

// One connection to its close: the peer sends `order` (segments of 300 octets, by their place in its stream) and
// acknowledges with SACK blocks if it offered them; the board's application sends `ourSegments`, and the first
// transmission of its fifth is lost. The peer resends what is not acknowledged every 300 ms, one segment at a time
// from the acknowledgement on. With nothing of its own to send, every acknowledgement of the board's is a pure one:
// one refused rides on no data segment.
Outcome connection(FaultKind                    kind,
                   std::uint32_t                count,
                   std::uint32_t                after,
                   bool                         sack,
                   std::span<std::size_t const> order,
                   std::size_t                  ourSegments) {
    Outcome    out;
    Board      board;
    auto const pristine = NetFuzz::censusOf(board.stack, FuzzClock::now());
    faults().arm(kind, count, after);
    auto* c = open(board, sack);
    if(c == nullptr) {
        out.fail("the connection never opened");
    } else {
        std::size_t const   outgoing = segments(ourSegments);
        std::size_t const   incoming = segments(order.size());
        PeerReceiver        peer{.next = c->sndNxt.value()};
        std::uint32_t const start    = peer.next;
        std::uint32_t const lossSeq  = start + static_cast<std::uint32_t>(segments(4));
        bool                lostOnce = false;
        std::uint32_t       highest  = start;
        std::optional<FuzzClock::time_point> owedSince;
        std::size_t                          queued = 0;
        std::size_t                          seen   = board.sent.size();
        std::uint32_t                        peerAcked{0};   // of the peer's stream, by the board
        std::uint32_t rightEdge{0};   // of the board's window, in that stream
        for(auto const& segment : board.sent) {
            rightEdge = std::max(rightEdge, segment.ack + segment.window);
        }
        bool holeReported = false;   // the board's last pure acknowledgement carried SACK blocks
        std::vector<std::byte>       received;
        std::optional<std::uint32_t> ourFin;
        bool                         finTaken   = false;
        bool                         peerFin    = false;
        bool                         closing    = false;
        auto                         lastResend = FuzzClock::now();
        for(auto const at : order) {
            board.data(static_cast<std::uint32_t>(segments(at)), segment_, peer.next);
        }
        for(int ms = 0; ms < 60'000; ++ms) {
            // The application: what is left to send, as far as the queue takes it; what arrived, read.
            if(queued < outgoing && c->open()) {
                std::array<std::byte, 600> chunk{};
                auto const                 size = std::min(chunk.size(), outgoing - queued);
                for(std::size_t i = 0; i < size; ++i) { chunk[i] = ours(queued + i); }
                queued += c->send(std::span<std::byte const>{chunk}.first(size));
            }
            std::array<std::byte, 512> buffer{};
            auto const                 got = c->receive(buffer);
            received.insert(received.end(), got.begin(), got.end());
            if(c->peerHasClosed() && !closing && received.size() == incoming && queued == outgoing)
            {
                c->close();
                closing = true;
            }
            board.run(1ms);
            if(!NetFuzz::parkedBlocksHoldTheirOctets(board.stack)) {
                out.fail("an out-of-order block says it holds octets it does not hold");
                break;
            }
            // The peer, on what reached it.
            bool arrived = false;
            for(; seen < board.sent.size(); ++seen) {
                auto const& segment = board.sent[seen];
                if((segment.flags & tcp_flag::syn) != 0) { continue; }
                bool const advances        = segment.ack > peerAcked;
                peerAcked                  = std::max(peerAcked, segment.ack);
                std::uint32_t const edge   = segment.ack + segment.window;
                std::size_t const   gained = edge > rightEdge ? edge - rightEdge : 0U;
                rightEdge                  = std::max(rightEdge, edge);
                if(segment.payload == 0 && segment.flags == tcp_flag::ack) {
                    ++out.pureAcks;
                    // A gap reported before, filled in part: the acknowledgement moves, blocks are left.
                    if(advances && !segment.blocks.empty() && holeReported) { ++out.gapAcks; }
                    holeReported = !segment.blocks.empty();
                    if(!advances && segment.blocks.empty() && gained != 0) {
                        ++out.windowUpdates;
                        if(gained < windowUpdateDue) {
                            out.fail("a window update of " + std::to_string(gained)
                                     + " octets, due from " + std::to_string(windowUpdateDue));
                        }
                    }
                }
                if(segment.payload != 0) {
                    if(seqBefore(segment.seq, highest)) { ++out.resent; }
                    auto const end = segment.seq + static_cast<std::uint32_t>(segment.payload);
                    if(seqBefore(highest, end)) { highest = end; }
                    if(segment.seq == lossSeq && !lostOnce) {
                        lostOnce = true;
                        continue;
                    }
                    peer.take(segment.seq, segment.payload);
                    arrived = true;
                }
                if((segment.flags & tcp_flag::fin) != 0) {
                    ourFin  = segment.seq + static_cast<std::uint32_t>(segment.payload);
                    arrived = true;
                }
            }
            // An acknowledgement owed leaves within the delayed-acknowledgement time (RFC 9293 section 3.8.6.3, this
            // stack's tcpDelayedAck); one that was refused is owed still, and goes at the next pass - not when the
            // peer's next segment reminds the board of it.
            if(seqBefore(peerAcked, c->rcvNxt.value() - peerShift - 1001U)) {
                if(!owedSince) {
                    owedSince = FuzzClock::now();
                } else if(FuzzClock::now() - *owedSince > Board::Traits::tcpDelayedAck + 5ms) {
                    out.fail("an acknowledgement owed was not sent");
                    break;
                }
            } else {
                owedSince.reset();
            }
            if(ourFin && peer.next == *ourFin) {
                peer.next = *ourFin + 1;
                finTaken  = true;
            }
            if(arrived) {
                board.acknowledge(peer.next, sack ? peer.blocks() : decltype(peer.blocks()){});
            }
            if(FuzzClock::now() - lastResend >= 300ms) {
                lastResend = FuzzClock::now();
                if(peerAcked < incoming) {
                    board.data(peerAcked,
                               std::min<std::size_t>(segment_, incoming - peerAcked),
                               peer.next);
                } else if(peerFin && peerAcked == incoming) {
                    auto fin = segment(peerPort,
                                       listening,
                                       1001 + static_cast<std::uint32_t>(incoming),
                                       peer.next,
                                       tcp_flag::fin | tcp_flag::ack,
                                       65535);
                    deliver(board.stack, fin);
                }
            }
            // The peer closes once it has everything and its own data is acknowledged.
            if(!peerFin && peerAcked == incoming && peer.next == start + outgoing) {
                auto fin = segment(peerPort,
                                   listening,
                                   1001 + static_cast<std::uint32_t>(incoming),
                                   peer.next,
                                   tcp_flag::fin | tcp_flag::ack,
                                   65535);
                deliver(board.stack, fin);
                board.peerNext = static_cast<std::uint32_t>(incoming) + 1;   // its FIN takes one
                peerFin        = true;
                lastResend     = FuzzClock::now();
            }
            if(finTaken && c->closed()) { break; }
        }
        if(out.ok) {
            bool exact
              = received.size() == incoming
             && std::ranges::all_of(received, [](std::byte b) { return b == std::byte{0x62}; });
            if(!exact) {
                out.fail("the peer's octets did not arrive whole: "
                         + std::to_string(received.size()));
            }
            if(peer.next != start + outgoing + 1) {
                out.fail("ours did not arrive whole, or no FIN: "
                         + std::to_string(peer.next - start));
            }
            if(!c->closed()) { out.fail("the connection did not close"); }
        }
        board.stack.tcp.release(c);
        board.run(1ms);
    }
    out.consulted = faults().consulted;
    out.fired     = faults().fired;
    faults().disarm();
    board.run(1ms);
    auto const now = NetFuzz::censusOf(board.stack, FuzzClock::now());
    if(!(now == pristine)) {
        NetFuzz::Census::printDifference(pristine, now);
        out.fail("a table holds what it held not before");
    }
    return out;
}

// UDP, the neighbour cache, reassembly and the resolver: a socket opened, a datagram to a neighbour not yet known
// (parked for its address), a datagram from the peer in two IPv4 fragments, a DNS question. The application asks
// again for what was refused, as an application does: the socket each millisecond, the datagram and the question every
// 200 ms; the peer sends its datagram again until the socket has it.
constexpr std::uint16_t ourPort = 7000;
constexpr std::uint16_t farPort = 7001;
Ipv4Address const       farIp{"192.0.2.61"};
MacAddress const        farMac{"02:00:00:00:00:03"};

// An IPv4 fragment of a UDP datagram from the peer to ourPort (RFC 791 section 3.1): `offset` in octets of the IP
// payload, `more` the MF flag.
std::vector<std::byte> fragment(Board&                     board,
                                std::span<std::byte const> udp,
                                std::size_t                offset,
                                std::size_t                size,
                                bool                       more) {
    std::vector<std::byte> frame(14 + 20 + size);
    std::ranges::copy(board.stack.host.mac.octets, frame.begin());
    std::ranges::copy(peerMac.octets, frame.begin() + 6);
    storeBigEndian<std::uint16_t>(frame, 12, 0x0800);
    auto const ip = std::span{frame}.subspan(14);
    ip[0]         = std::byte{0x45};
    storeBigEndian<std::uint16_t>(ip, 2, static_cast<std::uint16_t>(20 + size));
    storeBigEndian<std::uint16_t>(ip, 4, 0x1234);
    storeBigEndian<std::uint16_t>(ip,
                                  6,
                                  static_cast<std::uint16_t>((more ? 0x2000U : 0U) | (offset / 8)));
    ip[8] = std::byte{64};
    ip[9] = std::byte{17};
    std::ranges::copy(peerIp.octets, ip.begin() + 12);
    std::ranges::copy(ourIp.octets, ip.begin() + 16);
    storeBigEndian<std::uint16_t>(ip, 10, ipChecksum(ip.first(20)));
    std::ranges::copy(udp.subspan(offset, size), ip.begin() + 20);
    return frame;
}

// A UDP datagram to `port` among the frames the board sent, to `to`.
[[nodiscard]] bool sentUdp(Board const&       board,
                           Ipv4Address const& to,
                           std::uint16_t      port) {
    return std::ranges::any_of(board.frames, [&](auto const& frame) {
        std::span<std::byte const> const f{frame};
        return f.size() >= 42 && loadBigEndian<std::uint16_t>(f, 12) == 0x0800
            && f[23] == std::byte{17} && std::ranges::equal(f.subspan(30, 4), to.octets)
            && loadBigEndian<std::uint16_t>(f, 36) == port;
    });
}

Outcome services(FaultKind     kind,
                 std::uint32_t count,
                 std::uint32_t after) {
    Outcome out;
    Board   board;
    board.keepFrames = true;
    board.neighbors.answerFor(inFamily(farIp), farMac);
    DnsClient<Stack, FuzzClock, Board::Traits> dns{board.stack};
    dns.setServer(inFamily(peerIp));
    auto const pristine = NetFuzz::censusOf(board.stack, FuzzClock::now());
    faults().arm(kind, count, after);
    {
        UdpSocket<Stack> socket;
        for(int ms = 0; ms < 100 && !socket; ++ms) {
            socket = board.stack.openUdp(ourPort);
            if(!socket) { board.run(1ms); }
        }
        if(!socket) { out.fail("the socket never opened"); }

        // A datagram to a neighbour whose address is not known: it waits for the answer, then leaves.
        std::array<std::byte, 32> payload{};
        payload.fill(std::byte{0x63});
        for(int tries = 0; socket && tries < 20 && !sentUdp(board, farIp, farPort); ++tries) {
            (void)socket.sendTo(UdpEndpoint{inFamily(farIp), farPort},
                                std::span<std::byte const>{payload});
            board.run(200ms);
        }
        if(!sentUdp(board, farIp, farPort)) {
            out.fail("the datagram to the new neighbour never left");
        }

        // A datagram of 48 octets in two fragments of 24, until the socket has it.
        std::vector<std::byte> udp(8 + 40, std::byte{0x64});
        storeBigEndian<std::uint16_t>(udp, 0, 5555);
        storeBigEndian<std::uint16_t>(udp, 2, ourPort);
        storeBigEndian<std::uint16_t>(udp, 4, static_cast<std::uint16_t>(udp.size()));
        storeBigEndian<std::uint16_t>(udp, 6, 0);
        storeBigEndian<std::uint16_t>(
          udp,
          6,
          l4Checksum(peerIp, ourIp, 17, std::span<std::byte const>{udp}));
        bool whole = false;
        for(int tries = 0; socket && tries < 20 && !whole; ++tries) {
            for(auto const& [offset, more] :
                {
                  std::pair{ std::size_t{0},  true},
                  std::pair{std::size_t{24}, false}
            })
            {
                auto frame = fragment(board, udp, offset, 24, more);
                NetFuzz::receiveAccounted(board.stack,
                                          std::span<std::byte>{frame},
                                          FuzzClock::now());
            }
            if(auto datagram = socket.receive()) {
                whole = datagram->data.size() == 40
                     && std::ranges::all_of(datagram->data,
                                            [](std::byte b) { return b == std::byte{0x64}; });
            }
            board.run(200ms);
        }
        if(!whole) { out.fail("the fragmented datagram never reached the socket whole"); }

        // A question to the resolver, asked again until it leaves; the lookup is then given up.
        for(int tries = 0; tries < 20 && !sentUdp(board, peerIp, 53); ++tries) {
            auto lookup = dns.lookup("host.example");
            for(int ms = 0; ms < 200; ++ms) {
                board.run(1ms);
                dns.service(NetFuzz::tick());
            }
        }
        if(!sentUdp(board, peerIp, 53)) { out.fail("the question never left"); }
    }
    // The resolver gives its socket back once nothing is outstanding.
    for(int ms = 0; ms < 100; ++ms) {
        board.run(1ms);
        dns.service(NetFuzz::tick());
    }
    out.consulted = faults().consulted;
    out.fired     = faults().fired;
    faults().disarm();
    auto const now = NetFuzz::censusOf(board.stack, FuzzClock::now());
    if(!(now == pristine)) {
        NetFuzz::Census::printDifference(pristine, now);
        out.fail("a table holds what it held not before");
    }
    return out;
}

// What a refusal of each kind makes the stack say, on purpose: a packet or a staging slot refused to a SYN-ACK
// (Tcp::reportSynAckDropped), a connection table refused to a completing handshake (Tcp::reportPoolFull). Taken
// after each run that refuses (the log gate, shims/uc_log/uc_log.hpp): a line of another kind's, or one the scenario
// says without a refusal, fails.
[[nodiscard]] std::string_view saidOnRefusal(FaultKind kind) {
    return kind == FaultKind::tableFull ? "tcp: connection pool full"
                                        : "tcp: SYN-ACK could not be sent";
}

// The pure acknowledgements of a run that a refusal may have cost.
[[nodiscard]] std::size_t costOf(Outcome const& run) {
    return run.pureAcks - run.gapAcks - run.windowUpdates;
}

// The scenario once to count its places, then once per place with that one refused.
template<typename Scenario>
void everyPlace(char const* name,
                FaultKind   kind,
                Scenario&&  scenario) {
    check(UcLogShim::unexpected() == 0,
          "  before the sweep, no warning or error line no test expected");
    auto const baseline = scenario(kind, 0, 0);
    check(UcLogShim::unexpected() == 0, "  with nothing refused, nothing said");
    check(baseline.ok && baseline.fired == 0,
          std::string{name} + ", " + std::string{faultName(kind)}
            + ": with nothing refused it completes"
            + (baseline.ok ? std::string{} : " (" + baseline.why + ")"));
    check(baseline.consulted > 0,
          std::string{name} + ": " + std::to_string(baseline.consulted) + " places asked");
    std::uint32_t refused     = 0;
    std::uint32_t recovered   = 0;
    std::size_t   worstAcks   = 0;
    std::size_t   worstResent = 0;
    std::size_t   said        = 0;
    std::size_t   saidElse    = 0;
    for(std::uint32_t k = 0; k < baseline.consulted; ++k) {
        auto const run = scenario(kind, 1, k);
        said += UcLogShim::taken(saidOnRefusal(kind));
        if(UcLogShim::unexpected() != 0) {
            ++saidElse;
            std::printf("    place %u of %u: a line no refusal of its kind says\n",
                        k,
                        baseline.consulted);
            (void)UcLogShim::taken("");
        }
        refused += run.fired;
        if(run.ok && run.fired == 1) {
            ++recovered;
        } else {
            std::printf("    place %u of %u: %s (fired %u)\n",
                        k,
                        baseline.consulted,
                        run.why.c_str(),
                        run.fired);
        }
        worstAcks   = std::max(worstAcks, costOf(run));
        worstResent = std::max(worstResent, run.resent);
    }
    check(refused == baseline.consulted,
          "  every place was refused once: " + std::to_string(refused));
    check(saidElse == 0,
          "  a refusal says only its kind's line (" + std::string{saidOnRefusal(kind)} + "): said "
            + std::to_string(said) + " times, other lines after " + std::to_string(saidElse)
            + " places");
    check(recovered == baseline.consulted,
          "  and after each the scenario completed, nothing held: " + std::to_string(recovered)
            + " of " + std::to_string(baseline.consulted));
    // A packet, a frame or a table slot refused costs at most the acknowledgement it was for, and that one comes
    // again - besides what a refused segment of the peer's owes as any loss does: an immediate acknowledgement for
    // each part of its gap filled (RFC 5681 section 4.2, Outcome::gapAcks), and besides the window updates, each of
    // them due (Outcome::windowUpdates). A refused segment is not sent: it goes when it can, once. Sent as far as the
    // connection knew, it would be a loss to repair - a retransmission more.
    check(worstResent == baseline.resent,
          "  no refusal sends a segment of ours twice more: " + std::to_string(worstResent)
            + " against " + std::to_string(baseline.resent));
    check(worstAcks <= costOf(baseline) + 1,
          "  one refused place costs at most one more pure acknowledgement: "
            + std::to_string(worstAcks) + " against " + std::to_string(costOf(baseline)));
}

// The injector itself: `after` consultations pass, the next `count` fire, every one is counted.
void testTheInjector() {
    std::printf("the injector counts its consultations and fires on the k-th\n");
    auto& injector = faults();
    injector.arm(FaultKind::tableFull, 1, 2);
    check(!injector.armed(FaultKind::tableFull), "letting consultations pass, it is not armed yet");
    bool const first  = injector.fire(FaultKind::tableFull);
    bool const second = injector.fire(FaultKind::tableFull);
    check(!first && !second && injector.armed(FaultKind::tableFull),
          "two pass, and then it is armed");
    check(!injector.fire(FaultKind::poolExhaust) && injector.consulted == 2,
          "another kind is no consultation");
    check(injector.fire(FaultKind::tableFull) && injector.fired == 1, "the third fires");
    check(!injector.fire(FaultKind::tableFull) && injector.consulted == 4 && injector.fired == 1,
          "the fourth does not, and is counted");
    injector.arm(FaultKind::poolExhaust, 0);
    for(int i = 0; i < 5; ++i) { (void)injector.fire(FaultKind::poolExhaust); }
    check(injector.consulted == 5 && injector.fired == 0 && !injector.armed(FaultKind::poolExhaust),
          "armed with a count of 0 it only counts");
    injector.arm(FaultKind::poolExhaust, 1);
    check(injector.consulted == 0 && injector.after == 0 && injector.armed(FaultKind::poolExhaust),
          "arming again starts the count afresh");
    injector.disarm();
    check(!injector.fire(FaultKind::poolExhaust) && injector.consulted == 0,
          "disarmed, nothing is consulted");
}

constexpr std::array<std::size_t, 6> reordered{0, 2, 3, 4, 5, 1};
// Furthest first, behind a hole: four park, and each later one is nearer, so it evicts (TcpOutOfOrder::park).
constexpr std::array<std::size_t, 7> furthestFirst{6, 5, 4, 3, 2, 1, 0};

}   // namespace

int main() {
    std::printf("test_fault_points\n");
    testTheInjector();
    if(failures != 0) {
        std::printf(
          "the injector does not count or fire as it says: the sweeps would judge nothing\n");
        return 1;
    }
    for(auto const kind : {FaultKind::poolExhaust, FaultKind::tableFull, FaultKind::stageOverflow})
    {
        everyPlace("a connection with SACK, one loss each way",
                   kind,
                   [](FaultKind k, std::uint32_t n, std::uint32_t a) {
                       return connection(k, n, a, true, reordered, 20);
                   });
        everyPlace("a connection without SACK, the peer's segments furthest first, nothing of ours",
                   kind,
                   [](FaultKind k, std::uint32_t n, std::uint32_t a) {
                       return connection(k, n, a, false, furthestFirst, 0);
                   });
        everyPlace("a socket, a new neighbour, fragments, a question", kind, services);
    }
    std::printf("%d checks, %d failures\n", checks, failures);
    return failures == 0 ? 0 : 1;
}

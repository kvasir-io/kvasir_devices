// Our stack against lwIP (LwipStation.hpp), on the simulation's seeded wire: a peer that is not our own stack.
//
// Every other simulated test has our stack at both ends, and two ends that share a habit never show it to each other.
// lwIP 2.2.1 has habits of its own, read from its source: it acknowledges every second full segment and the rest up to
// 250 ms later (tcp_fasttmr); it throws away out-of-order data it reported in SACK blocks once its queue is over a
// limit (tcp_receive) or has waited six retransmission timeouts (tcp_slowtmr); its keepalive is a zero-length segment
// at SND.NXT - 1 (tcp_keepalive). The cells:
//
//   lwIP reads          our server sends a stream and closes; lwIP only reads - every close meets a delayed ACK
//   lwIP echoes         lwIP sends a stream to our echo service and reads it back: data both ways
//   lwIP serves         our client sends a stream to lwIP's echo service and reads it back
//   lwIP reneges        our server sends to lwIP, which keeps two to four pbufs out of order and drops what is past
//   lwIP keeps alive    lwIP's keepalive on a connection left idle half a minute, then an echo on it
//
// A run is judged as test_sim_tcp judges one (SimTransfer.hpp): the bytes exact or a failure said, in time; both ends
// closed (lwIP: no connection left but in TIME-WAIT), nothing held at ours, every frame accounted for; every frame of
// ours well-formed (WireCheck), its options as agreed (OptionCheck), its windows and acknowledgements as owed
// (FlowCheck); every retransmission timeout of ours explained by the wire's ledger or a drop at lwIP (RtoAudit); and on
// a quiet wire nothing repaired, at either end. What lwIP sends is held against WireCheck too, as lwIP's finding.
// The wire's damage passes the frame check sequence; an ARP answer of ours with a flipped bit in its hardware address
// is believed by lwIP for the five minutes of its entry (ARP_MAXAGE, no check of an entry in use): such a run, when it
// missed what lwIP was to do, is lost to lwIP (LwipStation::strayed), our end judged by its own frames, timers and
// close, and a cell may lose a quarter.
//
// lwIP keeps its state in globals, so each run is a process of its own (fork): a seed is the same run alone or in a
// cell. `--seed` runs one in this process.
//
//   test_sim_lwip [--seeds FIRST COUNT]                                       (every cell)
//   test_sim_lwip --found                                    (the kept runs alone: found, then onceFailed)
//   test_sim_lwip --cell NAME --profile NAME --family 4|6 --seed N [--pcap FILE]    (one run again)

#include "LwipStation.hpp"
#include "SimProfiles.hpp"
#include "SimTransfer.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <sys/wait.h>
#include <unistd.h>
#include <vector>

using namespace Kvasir::Net;
using namespace NetSim;
using namespace std::chrono_literals;
using NetFuzz::FuzzClock;

namespace {

int failures = 0;
int checks   = 0;

void check(bool               ok,
           std::string const& what) {
    ++checks;
    std::printf("  %-108s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

constexpr std::uint16_t sourcePort = 19;

// Our server's stream: `total` octets of the run's stream to each connection, then the close.
template<typename Port>
class Source {
public:
    Source(Port          port,
           std::size_t   total,
           std::uint64_t seed)
      : port_{port}
      , total_{total}
      , seed_{seed} {}

    template<typename Tick>
    void service(Tick const& /* tick */) {
        port_.service([&](auto& connection) {
            std::size_t& at = sent_[connection.remotePort()];
            while(at < total_) {
                std::array<std::byte, 1024> chunk{};
                std::size_t const           room
                  = std::min({connection.sendSpace(), chunk.size(), total_ - at});
                if(room == 0) { break; }
                for(std::size_t i = 0; i < room; ++i) { chunk[i] = streamByte(seed_, at + i); }
                auto const taken = connection.send(std::span<std::byte const>{chunk}.first(room));
                at += taken;
                if(taken < room) { break; }
            }
            if(at == total_) { connection.close(); }
        });
    }

private:
    Port                                 port_;
    std::size_t                          total_;
    std::uint64_t                        seed_;
    std::map<std::uint16_t, std::size_t> sent_{};
};

template<typename Port>
Source(Port,
       std::size_t,
       std::uint64_t) -> Source<Port>;

enum class Role : std::uint8_t { lwipReads, lwipEchoes, lwipServes, lwipKeepsAlive };

// A cell: what runs, on which of our sizes, against how much lwIP keeps out of order, on which wires.
struct Cell {
    std::string_view name;
    Role             role;
    bool        roomy{false};   // our node with 64 KiB windows (RoomySizing), else a board's 4 KiB
    std::size_t bytes;
    std::uint16_t       ooseqPbufs{0xFFFF};
    std::uint64_t       seeds{4};
    std::span<On const> wires;
    // What the cell is there for has to have happened in it, summed over its runs: reneging, keepalives.
    std::uint32_t atLeastDiscards{0};
    std::uint32_t atLeastKeepalives{0};
    // No timeout of ours is excused by lwIP's delayed acknowledgement: a cell in which lwIP never holds one our timer
    // could beat.
    bool strictTimer{false};
    // Counters of signsOfRepair that move on a quiet wire for the cell's own reason: lwIP's keepalives, segments
    // without data one below RCV.NXT, are out of the window by RFC 9293's table and are answered.
    std::span<std::string_view const> expected{};
};

// lwIP sends a delayed acknowledgement from its fast timer, every TCP_TMR_INTERVAL (250 ms, lwip/priv/tcp_priv.h):
// up to that long after the segment it acknowledges - longer than the 200 ms our timer adds to the round trip
// (tcpRtoMin). RtoAudit explains a timeout of ours that runs out while lwIP holds one (TF_ACK_DELAY), or held one less
// than a trip ago, as that hold (LwipStation::heldAck). Its cause in lwIP: data that fills the gap before its
// out-of-order queue is acknowledged with tcp_ack, a delayed acknowledgement, unless SACK blocks are left to send
// (tcp_in.c, tcp_receive) - RFC 5681 section 4.2 asks for one at once ("when the segment fills in all or part of a
// gap").

// What a timeout of ours moves that only that hold explains: the timeout, its repair, F-RTO's verdict on it, and the
// acknowledgement lwIP sends at once for the segment it now has twice (tcp_receive), a duplicate to us.
constexpr std::array<std::string_view, 4> afterAHeldAck{"tcp_retransmit_timeouts",
                                                        "tcp_timeout_repairs",
                                                        "tcp_spurious_timeouts",
                                                        "tcp_dup_acks"};

constexpr std::array<std::string_view, 1> keepaliveCounters{"tcp_rx_empty_out_of_window"};

constexpr std::array transferWires{
  On{               .profile = "clean",  .limit = 20s},
  On{            .profile = "loss 1 %",  .limit = 60s},
  On{            .profile = "loss 5 %", .limit = 120s},
  On{     .profile = "duplicates 10 %",  .limit = 20s},
  On{.profile = "reorder 20 % by 3 ms",  .limit = 30s},
  On{         .profile = "corrupt 2 %",  .limit = 60s},
  On{        .profile = "delay 100 ms",  .limit = 60s},
  On{          .profile = "everything", .limit = 120s},
};

constexpr std::array cleanWire{
  On{.profile = "clean", .limit = 20s},
};

constexpr std::array renegeWires{
  On{  .profile = "loss 5 %", .limit = 120s},
  On{.profile = "everything", .limit = 180s},
};

constexpr std::array keepaliveWires{
  On{   .profile = "clean", .limit = 60s},
  On{.profile = "loss 5 %", .limit = 60s},
};

constexpr std::array cells{
  // Each run a close against lwIP's delayed acknowledgement; the size moves with the seed (closes), so that the
  // last segment is acknowledged at once in some runs and 250 ms late in others.
  Cell{.name        = "lwIP reads, closes",
       .role        = Role::lwipReads,
       .bytes       = 9000,
       .seeds       = 24,
       .wires       = cleanWire,
       .strictTimer = true},
  Cell{.name = "lwIP reads", .role = Role::lwipReads, .bytes = 200'000, .wires = transferWires},
  Cell{.name = "lwIP echoes", .role = Role::lwipEchoes, .bytes = 100'000, .wires = transferWires},
  Cell{.name = "lwIP serves", .role = Role::lwipServes, .bytes = 100'000, .wires = transferWires},
  Cell{.name            = "lwIP reneges",
       .role            = Role::lwipReads,
       .roomy           = true,
       .bytes           = 400'000,
       .ooseqPbufs      = 3,
       .seeds           = 6,
       .wires           = renegeWires,
       .atLeastDiscards = 10},
  Cell{.name              = "lwIP keeps alive",
       .role              = Role::lwipKeepsAlive,
       .bytes             = 4096,
       .seeds             = 3,
       .wires             = keepaliveWires,
       .atLeastKeepalives = 30,
       .expected          = keepaliveCounters},
};

// A run lost to lwIP: a damaged ARP answer it believed (LwipStation::strayed), keepalives it sent beside data in
// flight and an abort when they went unanswered (LwipStation::probedBesideData), or its persist timer stuck behind a
// retransmission bigger than our window (LwipStation::persistPastUna).
enum class LostTo : char { nothing = '0', arp = 'a', keepalive = 'k', persist = 'p' };

[[nodiscard]] char const* lostText(LostTo lost) {
    switch(lost) {
    case LostTo::arp:       return "lost to a damaged ARP answer lwIP believed";
    case LostTo::keepalive: return "lost to lwIP's keepalives beside data in flight";
    case LostTo::persist:   return "lost to lwIP's persist timer, its head past SND.UNA";
    case LostTo::nothing:   break;
    }
    return "";
}

// How a run ended, and what it counted.
struct Result {
    bool          good{false};
    std::string   why{};
    std::string   lwipFinding{};
    std::uint32_t timeouts{0};
    std::uint32_t ackDelayed{0};   // of them, explained by lwIP's delayed acknowledgement
    std::uint32_t fastRetransmits{0};
    std::uint32_t lwipRetransmissions{0};
    std::uint32_t discards{0};
    std::uint32_t keepalives{0};
    double        seconds{0};
    LostTo        lost{LostTo::nothing};   // a run lost to lwIP's own fault
    std::uint32_t swallowed{
      0};   // delayed acknowledgements lwIP dropped (LwipCounts::acksSwallowed)
    std::uint32_t sentLate{0};             // of them, seen on the wire at last
    bool          persistPastUna{false};   // LwipStation::persistPastUna
    // Every byte arrived exact and both ends closed, after the limit, and nothing else went wrong: late only.
    bool          onlyLate{false};
    std::uint32_t audited{0};   // the timeouts of ours RtoAudit saw (RtoAudit::timeouts)
    // When the last byte was back, from the start of the transfer, wherever it came: after the limit too, while
    // both ends closed (Failed::lateBound).
    std::optional<std::chrono::milliseconds> allBack{};
    bool                                     tsRecentKept{false};   // LwipStation::tsRecentKept
};

// A wire that loses, damages, doubles, holds back nothing and has no queue: nothing on it has to be repaired.
[[nodiscard]] bool quiet(ImpairmentSpec const& spec) {
    return spec.loss == Chance::never() && spec.corrupt == Chance::never()
        && spec.duplicate == Chance::never() && spec.reorder == Chance::never()
        && spec.jitter.count() == 0 && spec.queueFrames == 0;
}

template<typename Sizing>
[[nodiscard]] Result runOn(Cell const&   cell,
                           On const&     on,
                           bool          family6,
                           std::uint64_t seed,
                           char const*   capture) {
    FuzzClock::reset();
    FuzzClock::advance(5s);
    Wire<FuzzClock, MemoryIo> wire{seed};
    if(capture != nullptr && !wire.capture(capture)) {
        std::printf("  cannot write %s\n", capture);
    }
    auto const spec = profileNamed(on.profile).spec;

    auto ours = std::make_unique<Station<ServerConfig<Sizing>, MemoryIo>>(wire, seed * 2 + 2);
    LwipStation<MemoryIo> lwip{wire, seed, cell.ooseqPbufs};
    WireCheck::Mac        ourMac{};
    for(std::size_t i = 0; i < ourMac.size(); ++i) {
        ourMac[i] = std::to_integer<std::uint8_t>(ours->eth().host.mac.octets[i]);
    }
    lwip.knows(ourMac);
    wire.impair(ours->port, spec);
    wire.impair(lwip.port, spec);

    // The closes cell varies the size with the seed; the others send what they say.
    std::size_t const bytes = cell.bytes + (cell.seeds > 8 ? seed * 397 % 4096 : 0);
    Source            source{ours->node.tcp(sourcePort), bytes, seed};
    Echo              echo{ours->node.tcp(echoPort)};
    ServiceGroup      group{ours->node, source, echo};

    // Both ends say what a host says on a new link; their link-local addresses pass their probes.
    (void)run(
      wire,
      4s,
      [&] {
          (void)group.poll();
          lwip.pass();
      },
      [] { return false; },
      idleTurns);

    Result result;
    if(family6 && !lwip.address6Valid()) {
        result.why = "lwIP's link-local address did not become valid";
        return result;
    }
    IpAddr const    ourAddress = family6 ? IpAddr{ours->eth().host.v6LinkLocal}
                                         : IpAddr{ServerConfig<Sizing>::ipConfig.ownIp};
    ip_addr_t const target     = lwipAddress(ourAddress, lwip.interface());

    std::optional<LwipClient>                                                    client;
    std::optional<LwipEcho>                                                      server;
    std::optional<Crowd<typename Station<ServerConfig<Sizing>, MemoryIo>::Node>> crowd;
    switch(cell.role) {
    case Role::lwipReads:
        client.emplace(lwip.interface(), target, sourcePort, LwipJob{.toReceive = bytes}, seed);
        break;
    case Role::lwipEchoes:
        client.emplace(lwip.interface(),
                       target,
                       echoPort,
                       LwipJob{.toSend = bytes, .toReceive = bytes},
                       seed);
        break;
    case Role::lwipKeepsAlive:
        // Five probes before lwIP gives up (its default is nine, TCP_KEEPCNT_DEFAULT): three let a wire that loses
        // one frame in twenty end a connection now and then - two probes and an answer lost in a row.
        client.emplace(lwip.interface(),
                       target,
                       echoPort,
                       LwipJob{.toSend       = bytes,
                               .toReceive    = bytes,
                               .keepIdle     = 2s,
                               .keepInterval = 1s,
                               .keepCount    = 5,
                               .quietFirst   = 30s},
                       seed);
        break;
    case Role::lwipServes:
        server.emplace(echoPort);
        crowd.emplace(ours->node,
                      family6 ? lwip.address6() : LwipStation<MemoryIo>::address4(),
                      1,
                      bytes,
                      0,
                      1,
                      seed,
                      false);
        break;
    }

    // An acknowledgement lwIP held and then sent is on the wire for one way's delay, jitter and reordering.
    auto const trip = std::chrono::duration_cast<std::chrono::milliseconds>(spec.delay + spec.jitter
                                                                            + spec.reorderHold)
                    + 2ms;
    RtoAudit   timeouts{ours->port,
                        cell.strictTimer ? RtoAudit::HoldsAck{}
                                         : RtoAudit::HoldsAck{[&lwip, trip](std::uint16_t local,
                                                                            std::uint16_t remote) {
                                             return lwip.heldAck(local, remote, trip);
                                           }}};

    // An acknowledgement lwIP dropped and sent later explains a timeout of ours until it has arrived. lwIP's own
    // retransmission carried one a few milliseconds before our timer ran out, and it arrived after that: counted as
    // held no longer the moment it left, it had our timer blamed for lwIP's wait. Few runs have a timeout in just
    // those milliseconds, so every such acknowledgement is followed: when it left is what the wire saw, whether it
    // counts as held is what the audit asks (LwipStation::heldAck). That lwIP dropped it is the station's word: nothing
    // on the wire shows it.
    struct SentLate {
        std::uint32_t         ports;
        FuzzClock::time_point at;
    };

    std::vector<std::uint32_t> owed;
    std::vector<SentLate>      sentLate;
    auto                       looked      = FuzzClock::now();
    bool                       heldTheTrip = true;
    wire.onOffered(
      [&](std::size_t port, std::span<std::byte const> frame, FuzzClock::time_point at) {
          timeouts.offered(port, frame, at);
          if(port != lwip.port) { return; }
          auto const segment = WireCheck::FlowCheck::read(frame);
          if(!segment || !segment->ackFlag) { return; }
          auto const ports = (std::uint32_t{segment->sourcePort} << 16U) | segment->destinationPort;
          if(std::erase(owed, ports) != 0) { sentLate.push_back({.ports = ports, .at = at}); }
      });
    // lwIP's segments that reach ours behind its last acknowledgement: refused as old, and what they acknowledge with
    // them (RtoAudit::delivered) - as test_sim_tcp's audits have it (SimTransfer.hpp).
    wire.onDelivered([&](std::size_t                port,
                         std::span<std::byte const> frame,
                         FuzzClock::time_point      at) { timeouts.delivered(port, frame, at); });
    auto const pass = [&] {
        (void)group.poll();
        if(crowd) {
            crowd->service(Kvasir::Net::Tick<FuzzClock>{.now = FuzzClock::now(), .ready = true});
        }
        // What it owed before this millisecond: the wire has read every frame older than that.
        if(auto const now = FuzzClock::now(); now != looked) {
            looked = now;
            owed   = lwip.owedAcks();
        }
        lwip.pass();
        if(client) { client->service(); }
        if(server) { server->service(); }
        for(auto const& [ports, at] : sentLate) {
            heldTheTrip = heldTheTrip
                       && (FuzzClock::now() - at > trip
                           || lwip.heldAck(static_cast<std::uint16_t>(ports),
                                           static_cast<std::uint16_t>(ports >> 16U),
                                           trip));
        }
        ours->checkReported();
        ours->checkFlows();
        timeouts.passBeside(ours->stack(), lwip.stalls(), wire, FuzzClock::now());
    };
    auto const began = FuzzClock::now();
    auto const ended
      = [&] { return client ? client->ended() : crowd->ended() || crowd->allBackAt().has_value(); };
    bool const finished = run(wire, on.limit.value_or(900s), pass, ended, busyTurns);
    auto const backAt   = client ? client->allBackAt() : crowd ? crowd->allBackAt() : std::nullopt;
    result.seconds
      = std::chrono::duration<double>((backAt ? *backAt : FuzzClock::now()) - began).count();

    // Then both ends closed: ours CLOSED (its linger included), lwIP's connections gone but for TIME-WAIT.
    if(crowd) {
        (void)run(wire, 60s, pass, [&] { return crowd->ended(); }, idleTurns);
    }
    bool const exact = client ? client->exact() : crowd && crowd->exact();
    if(crowd) { crowd->letGo(); }
    auto const closed
      = [&] { return allClosed(ours->stack()) && LwipStation<MemoryIo>::settled(); };
    bool const bothClosed = run(wire, 300s, pass, closed, idleTurns);
    if(auto const lastBack = client ? client->allBackAt()
                           : crowd  ? crowd->allBackAt()
                                    : std::nullopt)
    {
        result.allBack = std::chrono::duration_cast<std::chrono::milliseconds>(*lastBack - began);
    }

    // What lwIP was to do and did not: the bytes, in time, its echo, its close.
    std::string missed;
    if(!finished || !exact) {
        missed += "; " + (client ? client->describe() : crowd ? crowd->describe() : std::string{});
    }
    bool const late
      = !backAt || result.seconds > static_cast<double>(on.limit.value_or(900s).count());
    if(late) { missed += "; NOT ALL BACK IN TIME"; }
    if(server && server->failures() != 0) { missed += "; LWIP'S ECHO FAILED"; }
    if(!bothClosed && allClosed(ours->stack())) { missed += "; LWIP NOT CLOSED"; }
    // A run that missed some of it with lwIP's frames gone to a hardware address nobody has (a damaged ARP answer it
    // keeps five minutes), ended by lwIP's own abort after keepalives beside its own data in flight, or with lwIP's
    // persist timer holding a queue it cannot send: what lwIP was to do is lost with them, and our end is judged by
    // what it did - its frames, its timers, its close. A run that missed nothing, or lost the connection another way
    // (a reset), is judged whole, whatever lwIP did on the way.
    bool const gaveUp = client && client->aborted() && lwip.probedBesideData();
    result.lost       = missed.empty()        ? LostTo::nothing
                      : lwip.strayed()        ? LostTo::arp
                      : gaveUp                ? LostTo::keepalive
                      : lwip.persistPastUna() ? LostTo::persist
                                              : LostTo::nothing;
    std::string why   = result.lost == LostTo::nothing ? missed : std::string{};
    // Late, and nothing else of what lwIP was to do missed: every byte there in the end, its echo, its close.
    bool const        lateOnly   = late && (client ? client->exact() : exact)
                                && !(server && server->failures() != 0) && bothClosed;
    std::size_t const missedOnly = why.size();
    if(!bothClosed && !allClosed(ours->stack())) { why += "; OURS NOT CLOSED"; }
    if(!ours->accounted()) { why += "; A FRAME WITHOUT AN OUTCOME"; }
    if(auto const& finding = ours->wireFinding()) { why += "; OURS: " + *finding; }
    if(auto const& finding = timeouts.finding()) { why += "; UNEXPLAINED: " + *finding; }
    if(!heldTheTrip) { why += "; AN ACKNOWLEDGEMENT DROPPED AND SENT LATE COUNTS AS NOT HELD"; }
    if(wire.tally(ours->port).refused + wire.tally(lwip.port).refused != 0) {
        why += "; FRAMES A PORT DID NOT TAKE";
    }
    auto const& stats   = ours->stats();
    auto const  counted = lwip.counts();
    if(quiet(spec)) {
        bool const heldOnly = stats.tcpRetransmitTimeouts == timeouts.ackDelayed();
        stats.forEach([&](std::string_view name, std::uint32_t value) {
            bool const excused
              = std::ranges::find(cell.expected, name) != cell.expected.end()
             || (heldOnly && std::ranges::find(afterAHeldAck, name) != afterAHeldAck.end());
            if(value != 0 && !excused
               && std::ranges::find(signsOfRepair, name) != signsOfRepair.end())
            {
                why += "; ON A WIRE THAT LOST NOTHING: " + std::string{name} + "="
                     + std::to_string(value);
            }
        });
        if(counted.retransmissions != 0) {
            why += "; ON A WIRE THAT LOST NOTHING: lwIP sent "
                 + std::to_string(counted.retransmissions) + " segments again";
        }
    }
    result.timeouts            = stats.tcpRetransmitTimeouts;
    result.ackDelayed          = timeouts.ackDelayed();
    result.fastRetransmits     = stats.tcpFastRetransmits;
    result.lwipRetransmissions = counted.retransmissions;
    result.discards            = counted.ooseqDiscards;
    result.keepalives          = counted.keepalives;
    result.swallowed           = counted.acksSwallowed;
    result.sentLate            = static_cast<std::uint32_t>(sentLate.size());
    result.persistPastUna      = lwip.persistPastUna();
    result.tsRecentKept        = lwip.tsRecentKept();
    if(auto const& finding = lwip.wireFinding()) { result.lwipFinding = *finding; }
    auto const held = ours->held();
    if(!held.empty()) { why += "; HELD: " + held; }
    wire.onOffered({});
    wire.onDelivered({});
    result.onlyLate = lateOnly && result.lost == LostTo::nothing && why.size() == missedOnly;
    result.audited  = timeouts.timeouts();
    result.good     = why.empty();
    result.why      = why.empty() ? std::string{} : why.substr(2);
    return result;
}

[[nodiscard]] Result runOne(Cell const&   cell,
                            On const&     on,
                            bool          family6,
                            std::uint64_t seed,
                            char const*   capture = nullptr) {
    return cell.roomy ? runOn<RoomySizing>(cell, on, family6, seed, capture)
                      : runOn<BoardSizing>(cell, on, family6, seed, capture);
}

// One run in a process of its own (lwIP's globals start fresh), its result back through a pipe.
[[nodiscard]] Result runApart(Cell const&   cell,
                              On const&     on,
                              bool          family6,
                              std::uint64_t seed) {
    std::array<int, 2> ends{};
    if(::pipe(ends.data()) != 0) { return Result{.why = "no pipe"}; }
    std::fflush(stdout);
    pid_t const child = ::fork();
    if(child == 0) {
        (void)::close(ends[0]);
        auto const  result = runOne(cell, on, family6, seed);
        std::string text
          = std::string{result.good ? "1" : "0"} + '\n' + std::to_string(result.timeouts) + '\n'
          + std::to_string(result.fastRetransmits) + '\n'
          + std::to_string(result.lwipRetransmissions) + '\n' + std::to_string(result.ackDelayed)
          + '\n' + std::to_string(result.discards) + '\n' + std::to_string(result.keepalives) + '\n'
          + std::to_string(result.seconds) + '\n' + std::string{static_cast<char>(result.lost)}
          + '\n' + std::to_string(result.swallowed) + '\n' + (result.persistPastUna ? "1" : "0")
          + '\n' + (result.onlyLate ? "1" : "0") + '\n' + std::to_string(result.audited) + '\n'
          + (result.allBack ? std::to_string(result.allBack->count()) : std::string{}) + '\n'
          + (result.tsRecentKept ? "1" : "0") + '\n' + std::to_string(result.sentLate) + '\n'
          + result.lwipFinding + '\n' + result.why + '\n';
        [[maybe_unused]] auto const written = ::write(ends[1], text.data(), text.size());
        (void)::close(ends[1]);
        std::fflush(stdout);
        ::_exit(0);
    }
    (void)::close(ends[1]);
    std::string            text;
    std::array<char, 4096> chunk{};
    for(;;) {
        auto const got = ::read(ends[0], chunk.data(), chunk.size());
        if(got <= 0) { break; }
        text.append(chunk.data(), static_cast<std::size_t>(got));
    }
    (void)::close(ends[0]);
    int status = 0;
    (void)::waitpid(child, &status, 0);
    Result                   result;
    std::vector<std::string> lines;
    std::size_t              from = 0;
    while(from < text.size()) {
        auto const end = text.find('\n', from);
        if(end == std::string::npos) { break; }
        lines.push_back(text.substr(from, end - from));
        from = end + 1;
    }
    if(lines.size() < 18 || !WIFEXITED(status) || WEXITSTATUS(status) != 0) {
        result.why
          = "the run's process ended without a result (status " + std::to_string(status) + ")";
        return result;
    }
    auto const number = [](std::string const& line) {
        std::uint32_t value = 0;
        (void)std::from_chars(line.data(), line.data() + line.size(), value);
        return value;
    };
    result.good                = lines[0] == "1";
    result.timeouts            = number(lines[1]);
    result.fastRetransmits     = number(lines[2]);
    result.lwipRetransmissions = number(lines[3]);
    result.ackDelayed          = number(lines[4]);
    result.discards            = number(lines[5]);
    result.keepalives          = number(lines[6]);
    result.seconds             = std::stod(lines[7]);
    result.lost           = lines[8].empty() ? LostTo::nothing : static_cast<LostTo>(lines[8][0]);
    result.swallowed      = number(lines[9]);
    result.persistPastUna = lines[10] == "1";
    result.onlyLate       = lines[11] == "1";
    result.audited        = number(lines[12]);
    if(!lines[13].empty()) {
        std::int64_t back = 0;
        (void)std::from_chars(lines[13].data(), lines[13].data() + lines[13].size(), back);
        result.allBack = std::chrono::milliseconds{back};
    }
    result.tsRecentKept = lines[14] == "1";
    result.sentLate     = number(lines[15]);
    result.lwipFinding  = lines[16];
    result.why          = lines[17];
    return result;
}

void runCell(Cell const&   cell,
             On const&     on,
             bool          family6,
             std::uint64_t first,
             std::uint64_t count) {
    bool          good = true;
    std::string   firstFail;
    std::string   lwipFinding;
    std::uint32_t timeouts    = 0;
    std::uint32_t held        = 0;
    std::uint32_t fast        = 0;
    std::uint32_t lwipRepeats = 0;
    std::uint32_t discards    = 0;
    std::uint32_t keepalives  = 0;
    std::uint32_t lost        = 0;
    std::uint32_t swallowed   = 0;
    std::uint32_t persisted   = 0;
    std::uint32_t tsKept      = 0;
    double        most        = 0;
    for(std::uint64_t seed = first; seed < first + count; ++seed) {
        auto const result = runApart(cell, on, family6, seed);
        if(!result.good && firstFail.empty()) {
            firstFail = "seed " + std::to_string(seed) + ": " + result.why
                      + "\n      again: test_sim_lwip --cell '" + std::string{cell.name}
                      + "' --profile '" + std::string{on.profile} + "' --family "
                      + (family6 ? "6" : "4") + " --seed " + std::to_string(seed)
                      + " --pcap sim.pcap";
        }
        if(!result.lwipFinding.empty() && lwipFinding.empty()) {
            lwipFinding = "seed " + std::to_string(seed) + ": " + result.lwipFinding;
        }
        good = good && result.good;
        timeouts += result.timeouts;
        held += result.ackDelayed;
        fast += result.fastRetransmits;
        lwipRepeats += result.lwipRetransmissions;
        discards += result.discards;
        keepalives += result.keepalives;
        lost += result.lost != LostTo::nothing ? 1U : 0U;
        swallowed += result.swallowed;
        persisted += result.persistPastUna ? 1U : 0U;
        tsKept += result.tsRecentKept ? 1U : 0U;
        most = std::max(most, result.seconds);
    }
    std::array<char, 32> slowest{};
    (void)std::snprintf(slowest.data(), slowest.size(), "%.1f", most);
    // A run lost to lwIP judges only our end; most runs have to be whole.
    bool const purpose = discards >= cell.atLeastDiscards && keepalives >= cell.atLeastKeepalives
                      && std::uint64_t{lost} * 4U <= count;
    check(
      good && purpose && lwipFinding.empty(),
      std::string{cell.name} + ", " + std::string{on.profile} + (family6 ? ", IPv6: " : ", IPv4: ")
        + std::to_string(count) + " seeds, at most " + slowest.data() + " s; ours "
        + std::to_string(timeouts) + " timeouts (" + std::to_string(held) + " a held ACK), "
        + std::to_string(fast) + " fast; lwIP " + std::to_string(lwipRepeats) + " resent, "
        + std::to_string(discards) + " reneged, " + std::to_string(keepalives) + " keepalives"
        + (swallowed != 0 ? ", " + std::to_string(swallowed) + " ACKs dropped" : "")
        + (persisted != 0 ? ", " + std::to_string(persisted) + " in persist past SND.UNA" : "")
        + (tsKept != 0 ? ", " + std::to_string(tsKept) + " kept TS.Recent over a SYN again" : "")
        + (lost != 0 ? ", " + std::to_string(lost) + " lost to lwIP" : ""));
    if(!good) { std::printf("      %s\n", firstFail.c_str()); }
    if(!purpose) {
        std::printf(
          "      the cell's point did not happen: %u discards (at least %u), %u keepalives (at "
          "least %u), %u runs lost\n",
          discards,
          cell.atLeastDiscards,
          keepalives,
          cell.atLeastKeepalives,
          lost);
    }
    if(!lwipFinding.empty()) {
        std::printf("      lwIP sent a frame WireCheck refuses: %s\n", lwipFinding.c_str());
    }
}

[[nodiscard]] std::uint64_t number(char const* text) {
    std::uint64_t value = 0;
    (void)std::from_chars(text, text + std::strlen(text), value);
    return value;
}

// A duration as seconds with one decimal: "129.4 s".
[[nodiscard]] std::string secondsText(std::chrono::milliseconds duration) {
    std::array<char, 32> text{};
    (void)std::snprintf(text.data(),
                        text.size(),
                        "%.1f s",
                        std::chrono::duration<double>{duration}.count());
    return text.data();
}

// Runs that found something about lwIP, kept as they are: each must still show it, and pass.
struct Found {
    std::string_view cell;
    std::string_view profile;
    bool             family6;
    std::uint64_t    seed;
    LostTo           lost;
    // lwIP drops a delayed ACK behind a segment Nagle holds (acksSwallowed) and sends it later: seen, or the check of
    // those (runOn, sentLate) checks nothing.
    bool             swallowed;
    std::string_view what;
    bool             tsRecentKept{
      false};   // lwIP keeps TS.Recent over a repeated SYN-ACK (LwipStation::tsRecentKept)
};

constexpr std::array found{
  Found{.cell      = "lwIP reads",
        .profile   = "corrupt 2 %",
        .family6   = false,
        .seed      = 210,
        .lost      = LostTo::arp,
        .swallowed = false,
        .what      = "lwIP believes a damaged ARP answer"},
  Found{.cell      = "lwIP echoes",
        .profile   = "loss 1 %",
        .family6   = false,
        .seed      = 75,
        .lost      = LostTo::nothing,
        .swallowed = true,
        .what      = "lwIP drops a delayed ACK"},
  Found{.cell      = "lwIP keeps alive",
        .profile   = "loss 5 %",
        .family6   = false,
        .seed      = 467,
        .lost      = LostTo::keepalive,
        .swallowed = false,
        .what      = "lwIP gives up beside data in flight"},
  // lwIP ran past our right edge (its SND.WND kept, our acknowledgement in a retransmission numbered before SND.WL1),
  // lost the segment at SND.UNA, could not retransmit it into the 952 (IPv6: 1052) octets we offered, and its persist
  // timer then held a queue whose head began past SND.UNA (LwipStation::persistPastUna): no data sent for 100 s.
  Found{.cell      = "lwIP echoes",
        .profile   = "loss 5 %",
        .family6   = false,
        .seed      = 265,
        .lost      = LostTo::persist,
        .swallowed = false,
        .what      = "lwIP stalls in persist past SND.UNA"},
  Found{.cell      = "lwIP echoes",
        .profile   = "loss 5 %",
        .family6   = true,
        .seed      = 265,
        .lost      = LostTo::persist,
        .swallowed = false,
        .what      = "lwIP stalls in persist past SND.UNA"},
  // lwIP's acknowledgement of our SYN-ACK was lost, our SYN-ACK went again a second later, and lwIP answered it with
  // the first one's TSval as TSecr (LwipStation::tsRecentKept): our first RTT sample spans that second.
  Found{.cell         = "lwIP reads",
        .profile      = "loss 5 %",
        .family6      = false,
        .seed         = 18,
        .lost         = LostTo::nothing,
        .swallowed    = false,
        .what         = "lwIP keeps TS.Recent over a repeated SYN-ACK",
        .tsRecentKept = true},
};

// Runs a wider run once found failing, run again on every run of everything (test_sim_tcp's onceFailed): each must
// pass. Their timeouts were RtoAudit's to explain, and it did not:
constexpr std::string_view refusedPastTheEdge
  = "an acknowledgement in a segment of lwIP's refused past our right edge explains a timeout";
// Kept late (Failed::lateBound): our timer backed off after lost acknowledgements of lwIP's, as RFC 6298 section 5.5
// has it, and the bytes arrive after the limit - each of those timeouts explained.
constexpr std::string_view backedOffPastTheLimit
  = "our RFC 6298 backoff after lost lwIP acknowledgements: every byte arrives, after the limit, "
    "every timeout explained";

struct Failed {
    std::string_view cell;
    std::string_view profile;
    bool             family6;
    std::uint64_t    seed;
    std::string_view what;
    // Instead of the cell's.
    std::optional<std::chrono::seconds> limit{};
    // Kept although it misses its limit: every byte is back after the limit but by this bound, with nothing else
    // wrong - and RtoAudit saw every timeout of ours and explained each (a finding is what else went wrong). Later than
    // the bound it fails: what made it late has grown. In time it fails too: it no longer shows what it was kept for.
    std::optional<std::chrono::seconds> lateBound{};
};

// When a late entry's run had every byte back, against the entry's bound.
[[nodiscard]] std::string againstTheBound(Failed const& run,
                                          Result const& result) {
    return (result.allBack ? "every byte back after " + secondsText(*result.allBack)
                           : std::string{"not every byte back"})
         + " (at most " + std::to_string(run.lateBound.value_or(0s).count()) + " s)";
}

// A late run as kept (Failed::lateBound): late and nothing else, every timeout of ours audited, every byte back by
// the entry's bound.
[[nodiscard]] bool lateAsKept(Failed const& run,
                              Result const& result) {
    return run.lateBound && result.onlyLate && result.audited == result.timeouts && result.allBack
        && *result.allBack <= *run.lateBound;
}

constexpr std::array onceFailed{
  // The seed draws 65535 as the port lwIP counts up from (kvasir_lwip_first_port): lwIP sent no frame.
  Failed{.cell    = "lwIP reads",
         .profile = "everything",
         .family6 = false,
         .seed    = 1187,
         .what    = "lwIP's first local port after 65535 is no port 0"},
  // Our retransmission of SND.UNA advanced lwIP's SND.UNA but, numbered before SND.WL1, left SND.WND as it was
  // (RFC 9293 section 3.10.7.4; tcp_in.c, tcp_receive): lwIP sent past the edge we offered, and its acknowledgements
  // at that SND.NXT were refused (RtoAudit.hpp).
  Failed{.cell    = "lwIP echoes",
         .profile = "loss 5 %",
         .family6 = true,
         .seed    = 485,
         .what    = refusedPastTheEdge},
  Failed{.cell    = "lwIP echoes",
         .profile = "loss 5 %",
         .family6 = false,
         .seed    = 20,
         .what    = refusedPastTheEdge},
  // lwIP's acknowledgement of our SYN-ACK was lost, and the one of the repeat echoes the first one's TSval (TS.Recent):
  // our first RTT sample is 2 s. The timeouts after the next losses come 5.8 and 11.6 s later (the timer doubled, RFC
  // 6298 section 5.5), the acknowledgement that came then echoes a TSval 17 s old, and the next two take 22.6 and
  // 20.7 s. All 15 timeouts are explained, and the last of the 200 000 octets is back at 70.6 s, the same in every run
  // of the seed. That is inside the cell's 120 s, and of 12 000 runs none that ended came later: held to 60 s of its
  // own it is late every time. Its bound leaves 11 s for our timers to move.
  Failed{.cell      = "lwIP reads",
         .profile   = "everything",
         .family6   = false,
         .seed      = 2292,
         .what      = backedOffPastTheLimit,
         .limit     = 60s,
         .lateBound = 82s},
};

void runOnceFailed() {
    for(auto const& run : onceFailed) {
        auto const cell = std::ranges::find(cells, run.cell, &Cell::name);
        if(cell == cells.end()) {
            check(false, std::string{run.what} + ": no such cell");
            continue;
        }
        auto const on = std::ranges::find(cell->wires, run.profile, &On::profile);
        if(on == cell->wires.end()) {
            check(false, std::string{run.what} + ": no such wire");
            continue;
        }
        On held = *on;
        if(run.limit) { held.limit = run.limit; }
        auto const result = runApart(*cell, held, run.family6, run.seed);
        bool const late   = lateAsKept(run, result);
        check(run.lateBound ? late : result.good,
              std::string{run.what} + " (" + std::string{run.cell} + ", " + std::string{run.profile}
                + (run.family6 ? ", IPv6" : ", IPv4") + ", seed " + std::to_string(run.seed) + "): "
                + (result.good ? (run.lateBound ? "in time, no longer late" : "passes")
                   : late
                     ? "late only, " + againstTheBound(run, result) + ", "
                         + std::to_string(result.timeouts) + " timeouts, every one explained"
                     : result.why
                         + (run.lateBound ? ", " + std::to_string(result.audited) + " of "
                                              + std::to_string(result.timeouts)
                                              + " timeouts audited, " + againstTheBound(run, result)
                                          : std::string{})));
        // The bound is one: the same run held to a bound a second short of it fails.
        if(late && result.allBack) {
            auto const shorter = std::chrono::ceil<std::chrono::seconds>(*result.allBack) - 1s;
            Failed     tighter = run;
            tighter.lateBound  = shorter;
            check(!lateAsKept(tighter, result),
                  "  and held to " + std::to_string(shorter.count())
                    + " s, a second short of its last byte: late past its bound");
        }
    }
}

void runFound() {
    for(auto const& run : found) {
        auto const cell = std::ranges::find(cells, run.cell, &Cell::name);
        if(cell == cells.end()) {
            check(false, std::string{run.what} + ": no such cell");
            continue;
        }
        auto const on = std::ranges::find(cell->wires, run.profile, &On::profile);
        if(on == cell->wires.end()) {
            check(false, std::string{run.what} + ": no such wire");
            continue;
        }
        auto const result = runApart(*cell, *on, run.family6, run.seed);
        // The persist stall is seen only where it happened: a run lost to it, none of the others. TS.Recent kept
        // over a repeated SYN-ACK: where it was found, none of the others.
        check(result.good && result.lost == run.lost && (result.swallowed != 0) == run.swallowed
                && (result.sentLate != 0) == run.swallowed
                && result.persistPastUna == (run.lost == LostTo::persist)
                && result.tsRecentKept == run.tsRecentKept,
              std::string{run.what} + " (" + std::string{run.cell} + ", " + std::string{run.profile}
                + (run.family6 ? ", IPv6" : ", IPv4") + ", seed " + std::to_string(run.seed)
                + "): " + (result.good ? "passes" : result.why)
                + (result.lost != LostTo::nothing ? std::string{", "} + lostText(result.lost)
                                                  : std::string{})
                + ", " + std::to_string(result.swallowed) + " ACKs dropped, "
                + std::to_string(result.sentLate) + " of them sent late"
                + (result.tsRecentKept ? ", TS.Recent kept over a SYN again" : ""));
    }
    runOnceFailed();
}

}   // namespace

int main(int   argc,
         char* argv[]) {
    std::uint64_t    first       = 1;
    std::uint64_t    count       = 0;   // zero: each cell's own
    std::string_view onlyCell    = {};
    std::string_view onlyProfile = {};
    int              family      = 0;
    char const*      capture     = nullptr;
    bool             single      = false;
    bool             foundOnly   = false;
    for(int i = 1; i < argc; ++i) {
        std::string_view const option = argv[i];
        if(option == "--seeds" && i + 2 < argc) {
            first = number(argv[++i]);
            count = std::max<std::uint64_t>(1, number(argv[++i]));
        } else if(option == "--seed" && i + 1 < argc) {
            first  = number(argv[++i]);
            count  = 1;
            single = true;
        } else if(option == "--cell" && i + 1 < argc) {
            onlyCell = argv[++i];
        } else if(option == "--profile" && i + 1 < argc) {
            onlyProfile = argv[++i];
        } else if(option == "--family" && i + 1 < argc) {
            family = static_cast<int>(number(argv[++i]));
        } else if(option == "--pcap" && i + 1 < argc) {
            capture = argv[++i];
        } else if(option == "--found") {
            foundOnly = true;
        } else {
            std::printf(
              "usage: test_sim_lwip [--seeds FIRST COUNT] [--cell NAME] [--profile NAME] [--family "
              "4|6] "
              "[--seed N [--pcap FILE]] [--found]\n");
            return 2;
        }
    }

    std::printf(
      "simulation: our stack against lwIP 2.2.1 on the seeded wire; per cell the slowest run's "
      "seconds "
      "until the last byte, and what both ends repaired\n");
    bool ran = false;
    for(auto const& cell : cells) {
        if(foundOnly || (!onlyCell.empty() && cell.name != onlyCell)) { continue; }
        for(auto const& on : cell.wires) {
            if(!onlyProfile.empty() && on.profile != onlyProfile) { continue; }
            for(bool const family6 : {false, true}) {
                if((family == 4 && family6) || (family == 6 && !family6)) { continue; }
                ran = true;
                if(!single) {
                    runCell(cell, on, family6, first, count != 0 ? count : cell.seeds);
                    continue;
                }
                auto const result = runOne(cell, on, family6, first, capture);
                std::printf(
                  "  %s, %s, IPv%c, seed %llu: %s; %.1f s, ours %u timeouts (%u a held ACK), %u "
                  "fast; lwIP %u resent, %u "
                  "reneged, %u keepalives%s%s%s%s%s%s\n",
                  std::string{cell.name}.c_str(),
                  std::string{on.profile}.c_str(),
                  family6 ? '6' : '4',
                  static_cast<unsigned long long>(first),
                  result.good ? "ok" : result.why.c_str(),
                  result.seconds,
                  result.timeouts,
                  result.ackDelayed,
                  result.fastRetransmits,
                  result.lwipRetransmissions,
                  result.discards,
                  result.keepalives,
                  result.lost != LostTo::nothing ? "; " : "",
                  lostText(result.lost),
                  result.lwipFinding.empty() ? "" : "; lwIP: ",
                  result.lwipFinding.c_str(),
                  result.allBack
                    ? ("; every byte back after " + secondsText(*result.allBack)).c_str()
                    : "; not every byte back",
                  result.tsRecentKept ? "; lwIP kept TS.Recent over a SYN again" : "");
                check(result.good && result.lwipFinding.empty(), "that run");
            }
        }
    }
    if(foundOnly || (!single && onlyCell.empty() && onlyProfile.empty() && family == 0)) {
        ran = true;
        runFound();
    }
    if(!ran) {
        std::printf("nothing of that name; the cells and their wires:\n");
        for(auto const& cell : cells) {
            std::printf("  '%s':", std::string{cell.name}.c_str());
            for(auto const& on : cell.wires) {
                std::printf(" '%s'", std::string{on.profile}.c_str());
            }
            std::printf("\n");
        }
        return 2;
    }
    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    return 0;
}

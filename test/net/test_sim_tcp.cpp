// Two nodes of this stack, a bad wire between them, and a transfer: an echo of some hundred segments each way.
//
// For every kind of bad wire, for both address families, over a set of seeds, the run has to end like this:
//
//   exact        every byte came back, in order, once - or the connection said that it failed (never a wrong byte,
//                never a run that neither finishes nor fails)
//   in time      on a wire the stack is expected to cope with, within a bound of simulated time
//   closed       both ends reach CLOSED by themselves
//   nothing held with the link taken away afterwards, every packet is back in its pool on both nodes
//   accounted    every frame either stack received has exactly one outcome in its counters
//   well-formed  every frame either stack sent is one a host may send (WireCheck)
//   kept         what a SACK block reported stays until rcvNxt passes it: asked of each stack after every pass
//                (Station::checkReported), and of each acknowledgement on the wire (OptionCheck)
//
// Three scenarios: nodes the size of a small board; the same with a reader that takes its time, so that the window
// shuts and has to be probed and reopened on the bad wire; and nodes with room, where enough is under way for
// duplicate acknowledgements, selective ones and fast recovery to do the work. And nodes of the scarce size - one
// arena shared by all connections, the window several times what the arena can back - with six clients at once, with
// ten (past the connections that keep a block each), and with six of which one reads only at the end; and a scarce
// node against a peer with room, as a board talks to a PC, client or server. A line says how many held-back
// acknowledgements were given up (Tcp::holdEnds): a number, not a failure - each is reneging the peer sees.
//
// The seeds of the default run are fixed, so the test is the same every time; a seed a wider run once found failing
// goes into `onceFailed` and is run again on every run of everything. More of them:
//
//   test_sim_tcp --seeds FIRST COUNT                                    (the whole table, COUNT seeds a cell)
//   test_sim_tcp --scenario NAME --profile NAME --family 4|6 --seed N [--pcap FILE]    (one run again)
//   test_sim_tcp ... --bytes N                                         (each client's transfer N octets, not the
//                                                                       scenario's: a sweep of sizes)

#include "MemoryFrames.hpp"
#include "SimProfiles.hpp"
#include "SimTransfer.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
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

struct Scenario {
    std::string_view name;
    Size             size;
    std::size_t      bytes;
    std::size_t      readAPass;   // the client's reader: bytes a millisecond, zero for all there is
    std::size_t      clients;     // at once, each with a connection of its own
    std::size_t      rounds;      // connections one after the other, for each client
    bool lateReader{false};       // the last client reads only once all the other clients are done
    bool smallWrites{false};      // the clients write 64 to 300 octets a millisecond, Nagle off
    bool audit{false};   // RtoAudit asked of every timeout, a scarce end or not (Setup::audit)
    // SYNs dropped for a full listen backlog on the clean wire (Setup::synsPastBacklog).
    std::uint32_t       synsPastBacklog{0};
    std::uint64_t       seeds;   // of the default run
    std::span<On const> wires;
    // The warning its runs may say on purpose (the log gate, shims/uc_log/uc_log.hpp): the line's prefix, taken after
    // each of its cells - the same line from another scenario fails. Empty: none.
    std::string_view provokes{};
};

// The limits are several times the slowest of thirty seeds, in simulated time: what they catch is a transfer that
// has become many times slower. What a change is compared by is the median the table prints.
//
// Measured then, on the board's size: every loss costs a retransmission timeout and none a fast retransmit - with
// a window of 4 KiB two or three segments are under way, never enough for three duplicate acknowledgements. 0.6 s
// at the median with 1 % loss against 0.2 s without.
constexpr std::array boardWires{
  On{               .profile = "clean",           .limit = 5s},
  On{            .profile = "loss 1 %",          .limit = 30s},
  On{            .profile = "loss 5 %",          .limit = 60s},
  On{           .profile = "loss 20 %", .limit = std::nullopt},
  On{     .profile = "duplicates 10 %",           .limit = 5s},
  On{.profile = "reorder 20 % by 3 ms",          .limit = 10s},
  On{         .profile = "jitter 8 ms",          .limit = 10s},
  On{         .profile = "corrupt 2 %",          .limit = 30s},
  On{        .profile = "delay 100 ms",          .limit = 60s},
  On{.profile = "1 Mbit/s, queue of 8",          .limit = 15s},
  On{          .profile = "everything",          .limit = 60s},
};

constexpr std::array slowReaderWires{
  On{       .profile = "clean",  .limit = 60s},
  On{    .profile = "loss 1 %", .limit = 120s},
  On{    .profile = "loss 5 %", .limit = 300s},
  On{ .profile = "corrupt 2 %", .limit = 120s},
  On{.profile = "delay 100 ms", .limit = 120s},
  On{  .profile = "everything", .limit = 300s},
};

constexpr std::array roomyWires{
  On{               .profile = "clean",  .limit = 10s},
  On{            .profile = "loss 1 %",  .limit = 60s},
  On{            .profile = "loss 5 %", .limit = 300s},
  On{     .profile = "duplicates 10 %",  .limit = 10s},
  On{.profile = "reorder 20 % by 3 ms",  .limit = 60s},
  On{         .profile = "jitter 8 ms",  .limit = 60s},
  On{.profile = "1 Mbit/s, queue of 8",  .limit = 60s},
  On{          .profile = "everything", .limit = 300s},
};

constexpr std::array churnWires{
  On{     .profile = "clean",  .limit = 30s},
  On{  .profile = "loss 5 %", .limit = 600s},
  On{.profile = "everything", .limit = 600s},
};

// Measured on the scarce size (SimTransfer.hpp, ScarceSizing), thirty seeds: six clients at once take 1.2 s on the
// clean wire (2.3 s over IPv6), 9.6 s at most with 5 % loss, 6.9 s with reordering. Before a held-back
// acknowledgement had a bound (Tcp.hpp, processIncomingData) every run of six clients ended in timeouts: the
// connections held each other's arena blocks until they gave up.
constexpr std::array scarceWires{
  On{               .profile = "clean", .limit = 10s},
  On{            .profile = "loss 5 %", .limit = 60s},
  On{.profile = "reorder 20 % by 3 ms", .limit = 30s},
};

// Ten clients: two past the eight connections that keep a block of the arena each, so a ring may hold nothing at
// all - where the arena could promise a block twice (ArenaRing::lendable). 3.5 s on the clean wire. On the bad
// wires a connection may give up, saying so - 6 of 180 runs: a window the arena cannot back any more lets the
// receiver drop what it was promised, and the sender's retransmission timer backs off to its limit - so they are
// judged by what has to hold even then.
constexpr std::array crowdedWires{
  On{               .profile = "clean",          .limit = 15s},
  On{            .profile = "loss 5 %", .limit = std::nullopt},
  On{.profile = "reorder 20 % by 3 ms", .limit = std::nullopt},
};

// Six clients, the last reading nothing until the other five are done - have their bytes, or have ended without them:
// 6.6 s on the clean wire, 14.0 s at most with reordering. With 5 % loss a client was given up in 2 of the 200 runs of
// seeds 1 to 100 - in 13 while the limit was the seventh timeout in a row (25.5 s at a short round trip), not the ninth
// (102.7 s, tcpMaxRetries) - and the late reader waited for ever for one of the others given up while it waited for
// "have their bytes" alone (aFailedClientDoesNotHoldUpTheLateReader).
constexpr std::array lateReaderWires{
  On{               .profile = "clean",          .limit = 30s},
  On{            .profile = "loss 5 %", .limit = std::nullopt},
  On{.profile = "reorder 20 % by 3 ms",          .limit = 60s},
};

// A scarce node against a peer with room (RoomyPeerSizing, as a Linux host is): the board's own shape, a node of the
// scarce size talking to a PC. Six clients either way, and ten of the peer's at the scarce server. Measured, thirty
// seeds: 1.1 to 1.8 s on the clean wire, 8.3 s at most with 5 % loss, 2.9 s with reordering. The number to watch is
// the holds ended: 941 in the thirty seeds of the three scenarios, one in every run on the clean wire of the scarce
// client over IPv4 and of the ten clients over IPv6 - and 1459 when any resend ended a hold (Tcp::holdEnds).
constexpr std::array roomyPeerWires{
  On{               .profile = "clean",  .limit = 5s},
  On{            .profile = "loss 5 %", .limit = 60s},
  On{.profile = "reorder 20 % by 3 ms", .limit = 10s},
};

// Sixteen of the peer's clients opened at once against the scarce server, each writing 64 to 300 octets a
// millisecond with Nagle off (Transfer: smallWrites), in segments far below the MSS. Every client opens in the
// same millisecond, and all their SYNs leave with the neighbour's answer: more than the listen backlog of eight holds
// arrive together, and the rest come again at 1 s (Linux without SYN cookies drops them too) - eight on the clean
// wire in every run (synsPastBacklog): of sixteen SYNs in one millisecond eight are answered in the next, the other
// eight a second later, and none is lost anywhere else (runTransferBetween counts them). Of ten clients two. As many
// as with a neighbour that is known already, where every SYN always left at once.
constexpr std::array burstWires{
  On{               .profile = "clean", .limit = 10s},
  On{            .profile = "loss 5 %", .limit = 60s},
  On{.profile = "reorder 20 % by 3 ms", .limit = 15s},
};

constexpr std::array scenarios{
  // Seed 5 is where a zero-window probe the peer took was first seen dropped.
  Scenario{.name      = "board",
           .size      = Size::board,
           .bytes     = 150'000,
           .readAPass = 0,
           .clients   = 1,
           .rounds    = 1,
           .seeds     = 5,
           .wires     = boardWires},
  // 100 bytes a millisecond: the reader takes a fraction of what the wire brings, the window is shut most of the
  // time, and every window update and every probe has the bad wire to cross.
  Scenario{.name      = "slow reader",
           .size      = Size::board,
           .bytes     = 40'000,
           .readAPass = 100,
           .clients   = 1,
           .rounds    = 1,
           .seeds     = 4,
           .wires     = slowReaderWires},
  Scenario{.name      = "roomy",
           .size      = Size::roomy,
           .bytes     = 1'000'000,
           .readAPass = 0,
           .clients   = 1,
           .rounds    = 1,
           .seeds     = 3,
           .wires     = roomyWires},
  // Three clients, forty connections each, one straight after the other: 120 handshakes and closes on the bad
  // wire, with four connections for all of it - a new one needs the slot of one that is still lingering. On a lossy
  // wire a handshake completes while all four are still closing, and the full pool is said (Tcp::reportPoolFull).
  Scenario{.name      = "churn",
           .size      = Size::board,
           .bytes     = 3000,
           .readAPass = 0,
           .clients   = 3,
           .rounds    = 40,
           .seeds     = 3,
           .wires     = churnWires,
           .provokes  = "tcp: connection pool full"},
  Scenario{.name      = "scarce",
           .size      = Size::scarce,
           .bytes     = 150'000,
           .readAPass = 0,
           .clients   = 6,
           .rounds    = 1,
           .seeds     = 3,
           .wires     = scarceWires},
  Scenario{.name            = "scarce, ten clients",
           .size            = Size::scarce,
           .bytes           = 150'000,
           .readAPass       = 0,
           .clients         = 10,
           .rounds          = 1,
           .synsPastBacklog = 2,
           .seeds           = 3,
           .wires           = crowdedWires},
  Scenario{.name      = "scarce client, roomy server",
           .size      = Size::scarceClient,
           .bytes     = 150'000,
           .readAPass = 0,
           .clients   = 6,
           .rounds    = 1,
           .seeds     = 3,
           .wires     = roomyPeerWires},
  Scenario{.name      = "roomy client, scarce server",
           .size      = Size::scarceServer,
           .bytes     = 150'000,
           .readAPass = 0,
           .clients   = 6,
           .rounds    = 1,
           .seeds     = 3,
           .wires     = roomyPeerWires},
  Scenario{.name            = "roomy client, scarce server, ten clients",
           .size            = Size::scarceServer,
           .bytes           = 150'000,
           .readAPass       = 0,
           .clients         = 10,
           .rounds          = 1,
           .synsPastBacklog = 2,
           .seeds           = 3,
           .wires           = roomyPeerWires},
  Scenario{.name            = "small writes, burst",
           .size            = Size::scarceServer,
           .bytes           = 20'000,
           .readAPass       = 0,
           .clients         = 16,
           .rounds          = 1,
           .smallWrites     = true,
           .audit           = true,
           .synsPastBacklog = 8,
           .seeds           = 3,
           .wires           = burstWires},
  Scenario{.name            = "small writes, burst, scarce",
           .size            = Size::scarce,
           .bytes           = 20'000,
           .readAPass       = 0,
           .clients         = 16,
           .rounds          = 1,
           .smallWrites     = true,
           .audit           = true,
           .synsPastBacklog = 8,
           .seeds           = 3,
           .wires           = burstWires},
  Scenario{.name       = "scarce, late reader",
           .size       = Size::scarce,
           .bytes      = 150'000,
           .readAPass  = 0,
           .clients    = 6,
           .rounds     = 1,
           .lateReader = true,
           .seeds      = 3,
           .wires      = lateReaderWires},
};

template<typename Io = SocketIo>
[[nodiscard]] Outcome transfer(Scenario const&           scenario,
                               On const&                 on,
                               bool                      family6,
                               std::uint64_t             seed,
                               char const*               capture = nullptr,
                               std::chrono::milliseconds stride  = 1ms) {
    Wire<FuzzClock, Io> wire{seed};
    if(capture != nullptr && !wire.capture(capture)) {
        std::printf("  cannot write %s\n", capture);
    }
    return runTransfer(Setup{.size            = scenario.size,
                             .bytes           = scenario.bytes,
                             .readAPass       = scenario.readAPass,
                             .clients         = scenario.clients,
                             .rounds          = scenario.rounds,
                             .lateReader      = scenario.lateReader,
                             .smallWrites     = scenario.smallWrites,
                             .audit           = scenario.audit,
                             .synsPastBacklog = scenario.synsPastBacklog,
                             .spec            = profileNamed(on.profile).spec,
                             .limit           = on.limit,
                             .idleStride      = stride},
                       wire,
                       family6,
                       seed);
}

// The wire's ports as queues in memory (MemoryFrames.hpp, what fuzz_sim runs on) are the same wire: a run is the
// same run on either - as long, with as many timeouts and repairs, with the same end.
void theWireInMemoryIsTheSameWire(std::uint64_t seed) {
    std::size_t cells = 0;
    std::size_t alike = 0;
    std::string firstDifference;
    auto const& scenario = scenarios[0];
    for(auto const& on : scenario.wires) {
        for(bool const family6 : {false, true}) {
            auto const sockets = transfer<SocketIo>(scenario, on, family6, seed);
            auto const memory  = transfer<MemoryIo>(scenario, on, family6, seed);
            ++cells;
            if(sockets.took == memory.took && sockets.timeouts == memory.timeouts
               && sockets.fastRetransmits == memory.fastRetransmits
               && sockets.probes == memory.probes && sockets.exact == memory.exact
               && explain(sockets) == explain(memory))
            {
                ++alike;
            } else if(firstDifference.empty()) {
                firstDifference = std::string{on.profile} + (family6 ? ", IPv6: " : ", IPv4: ")
                                + std::to_string(sockets.took.count()) + " ms / "
                                + std::to_string(sockets.timeouts) + " timeouts on socket pairs, "
                                + std::to_string(memory.took.count()) + " ms / "
                                + std::to_string(memory.timeouts) + " in memory";
            }
        }
    }
    check(cells != 0 && alike == cells,
          "the wire in memory is the same wire: " + std::to_string(alike) + " of "
            + std::to_string(cells) + " runs of '" + std::string{scenario.name}
            + "' alike in time, timeouts, repairs and end");
    if(!firstDifference.empty()) { std::printf("      %s\n", firstDifference.c_str()); }
}

// The loop itself (run(), SimNet.hpp): every millisecond is a pass - and with a stride an idle wire is crossed in
// steps that double up to it, the clock stopping at the limit and not behind it.
void theLoopStepsAMillisecondOrStrides() {
    FuzzClock::reset();
    Wire<FuzzClock, MemoryIo> wire{std::uint64_t{1}};
    unsigned                  passes = 0;
    auto const                count  = [&] { ++passes; };
    auto const                never  = [] { return false; };
    auto const                start  = FuzzClock::now();
    bool const                ended  = run(wire, 100ms, count, never, 1);
    check(!ended && passes == 101 && FuzzClock::now() - start == 100ms,
          "the loop: a hundred milliseconds are 101 passes, one a millisecond");
    passes             = 0;
    auto const again   = FuzzClock::now();
    bool const strides = run(wire, 100ms, count, never, 1, 16ms);
    // At 0, then 2, 4, 8 and 16 ms further each time: 2, 6, 14, 30, 46, 62, 78, 94 - and the 6 that are left.
    check(!strides && passes == 10 && FuzzClock::now() - again == 100ms,
          "with a stride of 16 ms an idle wire is crossed in 10 passes, and the clock stops at the "
          "limit");
}

// A fuzzer's run is mostly waiting, and crosses that in strides (fuzz_sim). What a stride must not change: what
// every run is asked, and - where the wire has a limit - the bytes within it. The first frame makes the step a
// millisecond again, so the transfer itself is no slower; a loop that stayed in strides would take seconds for
// the clean wire's 184 ms. (On a wire without a limit the time says nothing: at 20 % loss it is between ten
// seconds and ten minutes from one seed to the next, a millisecond at a time as well.)
void aClockInStridesEndsTheSameWay(std::uint64_t seed) {
    std::size_t cells = 0;
    std::size_t good  = 0;
    std::string firstTrouble;
    auto const& scenario = scenarios[0];
    for(auto const& on : scenario.wires) {
        for(bool const family6 : {false, true}) {
            auto const strides = transfer<MemoryIo>(scenario, on, family6, seed, nullptr, 64ms);
            ++cells;
            if(on.limit.has_value() ? strides.good(true) : strides.safe()) {
                ++good;
            } else if(firstTrouble.empty()) {
                firstTrouble = std::string{on.profile} + (family6 ? ", IPv6: " : ", IPv4: ")
                             + explain(strides) + " after " + std::to_string(strides.took.count())
                             + " ms";
            }
        }
    }
    check(cells != 0 && good == cells,
          "a clock in strides of 64 ms while nothing moves: " + std::to_string(good) + " of "
            + std::to_string(cells) + " runs of '" + std::string{scenario.name}
            + "' as good as a millisecond at a time, each within its wire's limit");
    if(!firstTrouble.empty()) { std::printf("      %s\n", firstTrouble.c_str()); }
}

// The echo, except that the first connection to have had `after` bytes echoed is reset (the application's abort:
// a RST) - and its client fails, honestly, without its bytes.
template<typename Port>
class EchoResettingOne {
public:
    EchoResettingOne(Port        port,
                     std::size_t after)
      : port_{port}
      , after_{after} {}

    template<typename Tick>
    void service(Tick const& /* tick */) {
        port_.service([&](auto& connection) {
            std::size_t const moved = pipe(connection, connection);
            if(reset_) { return; }
            auto echoed = std::ranges::find(echoed_, &connection, &Echoed::stream);
            if(echoed == echoed_.end()) {
                echoed = echoed_.insert(echoed_.end(), {&connection, 0});
            }
            echoed->bytes += moved;
            if(echoed->bytes >= after_) {
                reset_ = true;
                connection.abort();
            }
        });
    }

private:
    struct Echoed {
        void const* stream;
        std::size_t bytes;
    };

    Port                port_;
    std::size_t         after_;
    std::vector<Echoed> echoed_{};
    bool                reset_{false};
};

template<typename Port>
EchoResettingOne(Port,
                 std::size_t) -> EchoResettingOne<Port>;

// A client of the crowd that fails before its bytes are back must not hold the late reader up: the late reader reads
// once every other client is done - back, or ended without them. It waited for "back" alone, so it read nothing for
// ever, and never saw its own connection end either (a client looks at its connection only when nothing received is
// left unread): seed 98 of 'scarce, late reader' at 5 % loss neither finished nor failed in 900 s, every connection
// of both nodes closed since its 42nd second. Here deterministically, on a clean wire, with two clients that read
// and the late reader: the server resets the first of the two once it has echoed 12 000 of its 30 000 bytes - the
// late reader's echo stalls at its two windows (8 KiB), so the reset can only be one of the readers' - and the late
// reader, which reads nothing until both are done (its window shut meanwhile), has to read all of its own then. And
// "done" is "back", not "ended": the reader that has its bytes lingers ten seconds before its client says CLOSED
// (TIME-WAIT), and the late reader starts inside that linger. A second each; the clock's limit, a minute, is half the
// server's user timeout, which would end the stalled echo (and the late reader's connection, unseen) at 120 s.
void aFailedClientDoesNotHoldUpTheLateReader() {
    FuzzClock::reset();
    FuzzClock::advance(5s);
    Wire<FuzzClock, MemoryIo> wire{std::uint64_t{1}};
    auto client = std::make_unique<Station<ClientConfig<BoardSizing>, MemoryIo>>(wire, 3);
    auto server = std::make_unique<Station<ServerConfig<BoardSizing>, MemoryIo>>(wire, 4);
    EchoResettingOne echo{server->node.tcp(echoPort), 12'000};
    ServiceGroup     serverGroup{server->node, echo};
    Crowd            job{client->node,
                         IpAddr{ServerConfig<BoardSizing>::ipConfig.ownIp},
                         3,
                         30'000,
                         0,
                         1,
                         1,
                         true};
    ServiceGroup     clientGroup{client->node, job};
    auto const&      one  = job.client(0);
    auto const&      two  = job.client(1);
    auto const&      late = job.client(2);
    auto const       done
      = [](auto const& reader) { return reader.allBackAt().has_value() || reader.ended(); };
    bool       readEarly    = false;   // before both readers were done
    bool       readInLinger = false;   // while one of them was done and not yet ended
    auto const began        = FuzzClock::now();
    bool const ended        = run(
      wire,
      60s,
      [&] {
          (void)clientGroup.poll();
          (void)serverGroup.poll();
          if(late.received() != 0) {
              readEarly    = readEarly || !done(one) || !done(two);
              readInLinger = readInLinger || !one.ended() || !two.ended();
          }
      },
      [&] { return job.ended(); });
    auto const took
      = std::chrono::duration_cast<std::chrono::milliseconds>(FuzzClock::now() - began);
    auto const& reset = one.failedHonestly() ? one : two;
    auto const& whole = one.failedHonestly() ? two : one;
    check(ended && reset.failedHonestly() && reset.reason() == TcpCloseReason::peerRst
            && whole.exact() && late.exact() && !readEarly && readInLinger,
          "a client that fails does not hold the late reader up: ended after " + seconds(took)
            + " s; the readers: " + one.describe() + "; " + two.describe() + "; the late reader: "
            + late.describe() + (readEarly ? "; READ BEFORE BOTH WERE DONE" : "")
            + (late.received() != 0 && !readInLinger ? "; WAITED FOR THE OTHERS TO END" : ""));
}

// The other half of "done": a client with all its bytes back is done, though its connection has not ended - it closed
// first and lingers (TIME-WAIT, ten seconds). The late reader starts then. Waiting for the others' ends instead held
// the late reader about ten seconds longer: inside the clean wire's limit, and at 5 % loss half of 100 runs gave up
// where 7 did, which that cell allows - no other check of the default run saw it. The plain echo, two clients, the
// clean wire: the late reader reads nothing before the first has all its bytes, and starts while the first's
// connection is still to end.
void theLateReaderStartsOnceTheOthersHaveTheirBytes() {
    FuzzClock::reset();
    FuzzClock::advance(5s);
    Wire<FuzzClock, MemoryIo> wire{std::uint64_t{1}};
    auto         client = std::make_unique<Station<ClientConfig<BoardSizing>, MemoryIo>>(wire, 3);
    auto         server = std::make_unique<Station<ServerConfig<BoardSizing>, MemoryIo>>(wire, 4);
    Echo         echo{server->node.tcp(echoPort)};
    ServiceGroup serverGroup{server->node, echo};
    Crowd        job{client->node,
                     IpAddr{ServerConfig<BoardSizing>::ipConfig.ownIp},
                     2,
                     30'000,
                     0,
                     1,
                     1,
                     true};
    ServiceGroup clientGroup{client->node, job};
    auto const&  first      = job.client(0);
    auto const&  late       = job.client(1);
    bool         beforeBack = false;   // the late reader read before the first had its bytes
    bool         lingering  = false;   // ... and once it had, before its connection ended
    bool const   ended      = run(
      wire,
      60s,
      [&] {
          (void)clientGroup.poll();
          (void)serverGroup.poll();
          bool const read = late.received() != 0;
          beforeBack      = beforeBack || (read && !first.allBackAt().has_value());
          lingering       = lingering || (read && !first.ended());
      },
      [&] { return job.ended(); });
    check(ended && job.exact() && !beforeBack && lingering,
          "the late reader starts once the others have their bytes, not at their ends: the first: "
            + first.describe() + "; the late reader: " + late.describe()
            + (beforeBack ? "; READ BEFORE THE FIRST HAD ITS BYTES" : "")
            + (lingering ? "" : "; WAITED FOR THE FIRST'S END"));
}

// One cell of the table: a scenario, a wire, a family, `count` seeds from `first`.
// Small writes (Scenario::smallWrites) leave as segments of their own: none held back for Nagle, and the client node
// sends at least as many segments as writes of the largest size would make.
[[nodiscard]] bool wroteSmall(Scenario const& scenario,
                              Outcome const&  outcome) {
    return !scenario.smallWrites
        || (outcome.clientNagleHeld == 0
            && std::size_t{outcome.clientSegments} * NetSim::smallWriteMost
                 >= scenario.clients * scenario.bytes);
}

void cell(Scenario const& scenario,
          On const&       on,
          bool            family6,
          std::uint64_t   first,
          std::uint64_t   count) {
    std::vector<std::chrono::milliseconds> times;
    std::uint32_t                          timeouts   = 0;
    std::uint32_t                          fast       = 0;
    std::uint32_t                          probes     = 0;
    std::uint32_t                          gaveUp     = 0;
    std::uint32_t                          holdsEnded = 0;
    std::uint32_t                          runsEnding = 0;   // runs in which a hold ended
    bool                                   good       = true;
    std::string                            firstFail  = {};
    for(std::uint64_t seed = first; seed < first + count; ++seed) {
        auto const outcome = transfer(scenario, on, family6, seed);
        if(!outcome.good(on.limit.has_value()) && firstFail.empty()) {
            firstFail = "seed " + std::to_string(seed) + ": " + explain(outcome)
                      + "\n      again: test_sim_tcp --scenario '" + std::string{scenario.name}
                      + "' --profile '" + std::string{on.profile} + "' --family "
                      + (family6 ? "6" : "4") + " --seed " + std::to_string(seed)
                      + " --pcap sim.pcap";
        }
        if(!wroteSmall(scenario, outcome) && firstFail.empty()) {
            firstFail = "seed " + std::to_string(seed) + ": the small writes left in "
                      + std::to_string(outcome.clientSegments) + " segments, "
                      + std::to_string(outcome.clientNagleHeld) + " held for Nagle";
        }
        good = good && outcome.good(on.limit.has_value()) && wroteSmall(scenario, outcome);
        timeouts += outcome.timeouts;
        fast += outcome.fastRetransmits;
        probes += outcome.probes;
        if(!outcome.exact) { ++gaveUp; }
        holdsEnded += outcome.holdsEnded;
        if(outcome.holdsEnded != 0) { ++runsEnding; }
        times.push_back(outcome.took);
    }
    std::ranges::sort(times);
    std::string line = std::string{scenario.name} + ", " + std::string{on.profile}
                     + (family6 ? ", IPv6: " : ", IPv4: ") + std::to_string(count) + " seeds, "
                     + seconds(times.front()) + " / " + seconds(times[times.size() / 2]) + " / "
                     + seconds(times.back()) + " s; " + std::to_string(timeouts) + " timeouts, "
                     + std::to_string(fast) + " fast retransmits";
    if(probes != 0) { line += ", " + std::to_string(probes) + " window probes"; }
    if(gaveUp != 0) { line += "; " + std::to_string(gaveUp) + " gave up, saying so"; }
    // A number, not a failure: each held-back acknowledgement given up is reneging the peer sees (Tcp::holdEnds).
    if(holdsEnded != 0) {
        line += "; " + std::to_string(holdsEnded) + " holds ended in " + std::to_string(runsEnding)
              + " runs";
    }
    check(good, line);
    if(!good) { std::printf("      %s\n", firstFail.c_str()); }
}

// Seeds a wider run once found failing, run again on every run of everything: the default table's few seeds a cell
// need not reach them. The scenario, the wire, the family, the seed - and what it found, for the line it prints.
struct OnceFailed {
    std::string_view scenario;
    std::string_view profile;
    bool             family6;
    std::uint64_t    seed;
    std::string_view found;
};

// The three it held before (1010 of 'scarce, late reader' at 5 % loss, IPv4, RACK taking SACKs of the original
// flight for proof; 98 of the same cell, both families, the late reader waiting for a client that had failed) pass on
// the current draws with their fix switched off, and no seed of 1..300 of that cell fails with it off. Their fixes
// are held by test_tcp_loss_probe's RFC 8985 6.2 mutants and aFailedClientDoesNotHoldUpTheLateReader.
//
// The ones here failed on RtoAudit, the oracle, not on the stack: each timeout waited for an acknowledgement that
// came only in a segment the server had to refuse as old (RtoAudit.hpp). 107: the client's zero-window probe octet
// was taken, its acknowledgement lost, and the client's next acknowledgement numbered from before the octet. 77: the
// acknowledgement rode only on the client's fast retransmission of a segment held back on the wire, which arrived
// after the original. Since RFC 6298 (5.7) - the first data's timeout of 3 s after a handshake that timed out - 107
// takes another path in both families and passes with the rule off; 77 still needs it.
//
// The burst cells' three: 9, a stack bug - the listen backlog judged a half-open's age from its SYN, and a newer SYN
// took over one whose first SYN-ACK was lost and repeated (TcpBacklog::take); the peer's acknowledgement then met no
// connection, drew a RST, and the connection ended. 27 and 85 failed on the oracles: 27, a timeout the scarce
// client's hold of the octet before a reported block explains (RtoAudit::stallsOf); 85, the server's repeat of data
// an acknowledgement had covered - that acknowledgement came behind a repeat refused as old whose TSval
// Tcp::recordRepeat recorded (RFC 7323 section 4.3 (2) as written), and PAWS dropped it (FlowCheck). 45, the oracle
// too: the segment PAWS dropped behind such a repeat carried a window from beyond a hole, and FlowCheck let it set
// SND.WL1 - the window of the segment that filled the hole, sent later, was then not the peer's to it, and the
// server's data inside that window past its edge (FlowCheck::updateWindows, test_flow_check). The same check read
// Last.ACK.sent from the wire, behind the station's own in a run: data sent again below an acknowledgement PAWS had
// dropped (seed 78 of both burst cells, IPv4, on other draws of the wire; test_flow_check holds it). 45 reached that
// window over IPv6 until a ring of a direction that has ended came to give its reservation back
// (TcpConnection::finishReservations); then 789 over IPv4 did, until a receive ring came to take a segment from the
// arena's floor (ResolvedTraits::tcpArenaRxFirst) - with the window rule off, none of 1 to 1600 of that cell fails now,
// over either family: the drawing is kept, test_flow_check holds the rule.
constexpr std::array onceFailed{
  OnceFailed{                      "board",
             "loss 20 %", false,
             107,                         "RtoAudit: an acknowledgement in a segment refused as old" },
  OnceFailed{                      "board",
             "loss 20 %",  true,
             107,                         "RtoAudit: an acknowledgement in a segment refused as old" },
  OnceFailed{                      "roomy",
             "reorder 20 % by 3 ms",  true,
             77,                         "RtoAudit: an acknowledgement in a segment refused as old"  },
  OnceFailed{        "small writes, burst",
             "loss 5 %", false,
             9,    "a half-open whose SYN-ACK was repeated taken over by a newer SYN (TcpBacklog)"   },
  OnceFailed{"small writes, burst, scarce",
             "loss 5 %", false,
             27,                "RtoAudit: a timeout behind the receiver's hold (tcp_rx_held_back)"  },
  OnceFailed{        "small writes, burst",
             "reorder 20 % by 3 ms",  true,
             85, "FlowCheck: an acknowledgement dropped by PAWS behind a repeat that set TS.Recent"  },
  OnceFailed{"small writes, burst, scarce",
             "reorder 20 % by 3 ms", false,
             789,           "FlowCheck: a window dropped by PAWS behind a repeat that set TS.Recent" },
  OnceFailed{                      "roomy",
             "jitter 8 ms", false,
             2043,                 "FlowCheck: a window read behind a repeat refused in the same run"},
  OnceFailed{                      "board",
             "jitter 8 ms", false,
             1004,                     "both: data discarded, its acknowledgement too old, no answer"},
  OnceFailed{                      "churn",
             "everything",  true,
             1030,                   "RtoAudit: a SYN that met the connection before it on the ports"},
  OnceFailed{                      "churn",
             "everything",  true,
             1208,                           "RtoAudit: a SYN that overtook the last acknowledgement"},
  OnceFailed{                      "churn",
             "everything",  true,
             2239,                           "RtoAudit: the same, and the limit held the answer back"},
  OnceFailed{                      "churn",
             "everything", false,
             5289,                           "RtoAudit: the same, long after its connection was gone"},
  OnceFailed{                      "churn",
             "everything",  true,
             4654,                   "FlowCheck: an IPv6 packet of another version is owed no answer"},
};

void seedsThatOnceFailed() {
    for(auto const& known : onceFailed) {
        auto const scenario = std::ranges::find(scenarios, known.scenario, &Scenario::name);
        if(scenario == std::ranges::end(scenarios)) {
            check(false,
                  "a seed that once failed names a scenario there is: "
                    + std::string{known.scenario});
            continue;
        }
        auto const on = std::ranges::find(scenario->wires, known.profile, &On::profile);
        if(on == std::ranges::end(scenario->wires)) {
            check(false,
                  "a seed that once failed names a wire there is: " + std::string{known.profile});
            continue;
        }
        auto const outcome = transfer(*scenario, *on, known.family6, known.seed);
        check(outcome.good(on->limit.has_value()),
              "seed " + std::to_string(known.seed) + " of '" + std::string{known.scenario} + "', "
                + std::string{known.profile} + (known.family6 ? ", IPv6" : ", IPv4")
                + " again: " + explain(outcome));
        std::printf("      it once found: %s\n", std::string{known.found}.c_str());
        if(!scenario->provokes.empty()) { (void)UcLogShim::taken(scenario->provokes); }
    }
}

// On a wire without a limit the end of a connection has what the stack may take for it (closeTakes): the wire loses
// every FIN of the side that closes first for its first 40 s. It is sent again 51 s after the first, and the ten
// seconds of TIME-WAIT behind it end past the minute that a wire with a limit gives.
void aCloseThatTakesLongerThanAMinuteIsWaitedFor() {
    auto const&                          scenario = scenarios[0];
    Wire<FuzzClock, MemoryIo>            wire{1};
    std::optional<std::size_t>           closer{};
    std::optional<FuzzClock::time_point> closedAt{};
    std::optional<FuzzClock::time_point> lastFin{};
    wire.tamper([&](std::size_t port, std::span<std::byte> frame) {
        auto const segment = WireCheck::FlowCheck::read(frame);
        bool const fin     = segment && segment->fin;
        if(fin && !closer) {
            closer   = port;
            closedAt = FuzzClock::now();
        }
        if(closer != port) { return; }
        if(fin) { lastFin = FuzzClock::now(); }
        bool const lost = fin && FuzzClock::now() - *closedAt < 40s;
        wire.impair(port, {.loss = lost ? Chance::always() : Chance::never()});
    });
    auto const outcome
      = runTransfer(Setup{.size = scenario.size, .bytes = scenario.bytes}, wire, false, 1);
    auto const took = closedAt && lastFin ? *lastFin - *closedAt : FuzzClock::duration{};
    check(outcome.safe() && outcome.exact && took > 50s && took < 60s,
          "a FIN lost for 40 s, and TIME-WAIT behind the one that arrives: waited for ("
            + explain(outcome) + ", the last FIN "
            + seconds(std::chrono::duration_cast<std::chrono::milliseconds>(took))
            + " s after the first)");
}

// Black-hole detection reads three timeouts in a row as a reason to try the segment size, not to halve it
// (Tcp::suspectBlackHole): at 20 % loss each way, with one segment in flight after a timeout (RFC 5681 section 3.1),
// three in a row come in most transfers of the board's cell. In 20 runs (seeds 1 to 10) the halving that followed them
// at once came 67 times, in 16 of them (1448 -> 718 -> 353 ..., each smaller size more rounds with the same odds).
// Seeds 1 to 30, both families: sizes are put on trial, and hardly one is halved.
//
// Not none: three tries in a row are lost by chance too, one trial in 200, and that is what RFC 8899 section 4.3 takes
// for a black hole ("Successive loss of probes"). Over seeds 1 to 1000 it came in 18 of 2000 runs: in eleven seeds,
// seven of them over IPv4 and IPv6 alike, as the wire's losses go by the number of the frame. So one frame more before
// the transfer gives every seed another run, and with none allowed the check fails after every fourth such change. With
// six it does after one in some thousand, and a halving at the first lost try, 17 in 60 runs, still fails it.
constexpr std::uint32_t runsHalvedByChance = 6;

void randomLossHalvesNothing() {
    auto const&    scenario = scenarios[0];
    constexpr auto on = std::ranges::find(boardWires, std::string_view{"loss 20 %"}, &On::profile);
    static_assert(on != std::ranges::end(boardWires),
                  "the scenario 'board' has the wire 'loss 20 %'");
    std::uint32_t halvings = 0;
    std::uint32_t trials   = 0;
    std::uint32_t halved   = 0;
    bool          safe     = true;
    for(bool const family6 : {false, true}) {
        for(std::uint64_t seed = 1; seed <= 30; ++seed) {
            auto const outcome = transfer(scenario, *on, family6, seed);
            safe               = safe && outcome.safe();
            halvings += outcome.halvings;
            trials += outcome.trials;
            halved += outcome.halvings != 0 ? 1U : 0U;
        }
    }
    check(safe && trials != 0 && halved <= runsHalvedByChance,
          "random loss is no black hole: 60 runs of 'board' at 20 % loss, " + std::to_string(trials)
            + " sizes put on trial, " + std::to_string(halvings) + " halved (in "
            + std::to_string(halved) + " runs)");
}

// And a path that drops every frame over 1000 octets, telling nobody: the size is halved where it has to be, on
// the clean wire and beside 5 % loss, and every byte arrives in time - which the size never halved could not do.
void aBlackHoleIsStillFound() {
    Scenario const& scenario = scenarios[0];
    for(bool const lossy : {false, true}) {
        ImpairmentSpec spec = profileNamed("black hole at 1000 B").spec;
        if(lossy) { spec.loss = Chance::percent(5); }
        for(bool const family6 : {false, true}) {
            std::uint32_t halvings = 0;
            bool          good     = true;
            std::string   firstFail;
            for(std::uint64_t seed = 1; seed <= 3; ++seed) {
                Wire<FuzzClock, SocketIo> wire{seed};
                auto const                outcome = runTransfer(
                  Setup{.size = scenario.size, .bytes = scenario.bytes, .spec = spec, .limit = 60s},
                  wire,
                  family6,
                  seed);
                halvings += outcome.halvings;
                bool const ok = outcome.good(true) && outcome.halvings >= 2;
                if(!ok && firstFail.empty()) {
                    firstFail = "seed " + std::to_string(seed) + ": " + explain(outcome) + ", "
                              + std::to_string(outcome.halvings) + " halved in "
                              + seconds(outcome.took) + " s";
                }
                good = good && ok;
            }
            check(good,
                  std::string{"a black hole over 1000 octets"} + (lossy ? " beside 5 % loss" : "")
                    + (family6 ? ", IPv6" : ", IPv4") + ": both ends halve their size ("
                    + std::to_string(halvings) + " in 3 runs), every byte in 60 s");
            if(!firstFail.empty()) { std::printf("      %s\n", firstFail.c_str()); }
        }
    }
}

// Ten clients against the scarce node on the clean wire, at transfer sizes beside the cell's 150 000 octets. While a
// connection counted among the ones keeping an arena reservation before it had taken one (Tcp::mayReserve) - an open
// in SYN-SENT, and the connection asking at its own third leg - over IPv6 13 of 29 sizes from 100 000 to 200 000
// octets did not finish within the wire's 15 s: a connection refused its reservation at the third leg held no receive
// block, its window shut while send queues filled the arena, until the server's user timeout ended the echo. These
// three were among them; each ends in under 3 s now. The cell's own size had finished in 1.5 s all the same.
//
// The rings of a slot never used starting with a reservation again (half of that bug: a slot's first connection
// counted among the reserving from SYN-SENT on) no longer stops those three since the timer changes of RFC 6298
// section 5.7; over IPv6 at 220 000 octets and over IPv4 at 100 000 it did - the run ended neither finished nor
// failed, and FlowCheck found the client's new data past the right edge of the window the server offered (the sizes
// of `--bytes` from 60 000 to 250 000, the clean wire, seeds 1 to 3: the clean wire is the same at every seed) -
// until a ring of a direction that has ended came to give its reservation back (TcpConnection::finishReservations):
// then no size from 60 000 to 300 000 in steps of 5 000 in either family, and test_tcp_reserving and
// test_tcp_abort_purge find it. Each ends in 2 to 3.5 s.
void tenClientsFinishAtOtherSizes() {
    auto const scenario
      = std::ranges::find(scenarios, std::string_view{"scarce, ten clients"}, &Scenario::name);
    if(scenario == std::ranges::end(scenarios)) {
        check(false, "the scenario 'scarce, ten clients' is there");
        return;
    }

    struct Sized {
        bool        family6;
        std::size_t bytes;
    };

    for(auto const [family6, bytes] :
        {
          Sized{ true, 110'000UZ},
          Sized{ true, 140'000UZ},
          Sized{ true, 170'000UZ},
          Sized{ true, 220'000UZ},
          Sized{false, 100'000UZ}
    })
    {
        Scenario sized      = *scenario;
        sized.bytes         = bytes;
        auto const& on      = sized.wires.front();
        auto const  outcome = transfer(sized, on, family6, 1);
        check(outcome.good(on.limit.has_value()),
              "ten clients, " + std::string{on.profile} + (family6 ? ", IPv6" : ", IPv4")
                + ", seed 1, " + std::to_string(bytes) + " octets: " + explain(outcome));
    }
}

// Acknowledgements that cross their sender's own zero-window probe octet: a few clients that read some octets a
// millisecond, on wires that lose nothing. An end persists against the other's shut window; the timer sends the probe
// octet at SND.UNA, which leaves SND.NXT where it was (BSD's persist rule, Tcp::resendOldest), and what it
// acknowledges until the octet's own acknowledgement is back goes out at SND.NXT - at the probe octet (Tcp::sendAck).
// Where the other's window had opened, it takes the octet and acknowledges it - RCV.WUP one past the octet -, and an
// acknowledgement read after that ends before RCV.WUP: not acceptable (RFC 9293 section 3.10.7.4; Linux v6.12,
// tcp_sequence), answered and dropped - with a second one within tcpOutOfWindowAckInterval the answer is held back
// (tcp_out_of_window_limited; Linux: tcp_validate_incoming, tcp_oow_rate_limited). Where the window was still shut, it
// lies at RCV.NXT and is taken. In every run each segment without data that is refused is such a crossing, one the
// other end read behind its RCV.WUP (ProbeCrossings::refusable), and the quiet wire's check excuses those and the
// answers to them, nothing else (SimTransfer.hpp).
//
// Which run has one is a matter of milliseconds: every change in when the stack probes, answers, repairs or lends an
// arena block moves it, and a size pinned by hand is silent after the next one. So lengths and readers' speeds are gone
// through - not seeds, these wires draw nothing - until all three have been seen: a refusal in five runs, an answer
// held back, and a crossing that was taken; the runs up to there are held to all of the above.
void acknowledgementsCrossTheProbeOctet() {
    struct Cell {
        std::string_view wire;
        std::size_t      clients;
    };

    constexpr std::array cells{
      Cell{        .wire = "delay 100 ms", .clients = 2},
      Cell{        .wire = "delay 100 ms", .clients = 4},
      Cell{               .wire = "clean", .clients = 2},
      Cell{.wire = "1 Mbit/s, queue of 8", .clients = 2}
    };
    auto const scenario = std::ranges::find(scenarios, std::string_view{"scarce"}, &Scenario::name);
    if(scenario == std::ranges::end(scenarios)) {
        check(false, "the scenario 'scarce' is there");
        return;
    }
    Scenario      slow     = *scenario;
    std::uint32_t runs     = 0;
    std::uint32_t refusing = 0;   // runs with an acknowledgement refused
    std::uint32_t refused  = 0;
    std::uint32_t taken    = 0;   // at a probe octet, and acceptable
    std::uint32_t heldBack = 0;   // answers to refused ones held back
    std::string   firstTrouble;
    auto const    allSeen = [&] { return refusing >= 5 && heldBack != 0 && taken != 0; };
    for(slow.bytes = 60'000; slow.bytes <= 200'000 && !allSeen(); slow.bytes += 20'000) {
        for(slow.readAPass = 4; slow.readAPass <= 12 && !allSeen(); ++slow.readAPass) {
            for(auto const& cell : cells) {
                slow.clients = cell.clients;
                for(bool const family6 : {false, true}) {
                    auto const outcome = transfer<MemoryIo>(slow,
                                                            On{.profile = cell.wire, .limit = 60s},
                                                            family6,
                                                            1);
                    ++runs;
                    refusing += outcome.emptyRefused != 0 ? 1U : 0U;
                    refused += outcome.emptyRefused;
                    taken += outcome.crossedAProbe - outcome.crossedRefusable;
                    heldBack += outcome.answersHeldBack;
                    if(firstTrouble.empty()
                       && (!outcome.good(true) || outcome.emptyRefused != outcome.crossedRefusable))
                    {
                        firstTrouble = std::string{cell.wire} + ", " + std::to_string(cell.clients)
                                     + " clients, " + std::to_string(slow.bytes) + " octets, "
                                     + std::to_string(slow.readAPass) + " octets a millisecond, IPv"
                                     + (family6 ? "6: " : "4: ")
                                     + std::to_string(outcome.emptyRefused) + " refused, "
                                     + std::to_string(outcome.crossedRefusable) + " refusable; "
                                     + explain(outcome);
                    }
                }
            }
        }
    }
    check(firstTrouble.empty(),
          "slow readers: what is refused crossed a probe octet that was taken, in each of "
            + std::to_string(runs) + " runs");
    if(!firstTrouble.empty()) { std::printf("      %s\n", firstTrouble.c_str()); }
    check(allSeen(),
          "and they had such crossings: " + std::to_string(refused) + " refused in "
            + std::to_string(refusing) + " runs, " + std::to_string(heldBack)
            + " answers held back, " + std::to_string(taken) + " taken");
}

[[nodiscard]] std::uint64_t number(char const* text) {
    std::uint64_t value = 0;
    (void)std::from_chars(text, text + std::strlen(text), value);
    return value;
}

// After a cell: what its scenario says on purpose taken, and nothing else said - checked here, at the cell, rather
// than only by the log gate at the program's end.
void saidOnlyItsOwn(Scenario const& scenario,
                    On const&       on,
                    bool            family6) {
    if(!scenario.provokes.empty()) { (void)UcLogShim::taken(scenario.provokes); }
    if(UcLogShim::unexpected() != 0) {
        check(false,
              std::string{scenario.name} + ", " + std::string{on.profile} + ", IPv"
                + (family6 ? "6" : "4")
                + ": a warning or error line its scenario does not provoke");
        (void)UcLogShim::taken("");
    }
}

}   // namespace

int main(int   argc,
         char* argv[]) {
    std::uint64_t    first        = 1;
    std::uint64_t    count        = 0;   // zero: each scenario's own
    std::string_view onlyScenario = {};
    std::string_view onlyProfile  = {};
    int              family       = 0;
    char const*      capture      = nullptr;
    bool             single       = false;
    std::size_t      bytes        = 0;   // zero: each scenario's own
    for(int i = 1; i < argc; ++i) {
        std::string_view const option = argv[i];
        if(option == "--seeds" && i + 2 < argc) {
            first = number(argv[++i]);
            count = std::max<std::uint64_t>(1, number(argv[++i]));
        } else if(option == "--seed" && i + 1 < argc) {
            first  = number(argv[++i]);
            count  = 1;
            single = true;
        } else if(option == "--scenario" && i + 1 < argc) {
            onlyScenario = argv[++i];
        } else if(option == "--profile" && i + 1 < argc) {
            onlyProfile = argv[++i];
        } else if(option == "--family" && i + 1 < argc) {
            family = static_cast<int>(number(argv[++i]));
        } else if(option == "--pcap" && i + 1 < argc) {
            capture = argv[++i];
        } else if(option == "--bytes" && i + 1 < argc) {
            bytes = static_cast<std::size_t>(number(argv[++i]));
        } else {
            std::printf(
              "usage: test_sim_tcp [--seeds FIRST COUNT] [--scenario NAME] [--profile NAME] "
              "[--family 4|6] [--bytes N] [--seed N [--pcap FILE]]\n");
            return 2;
        }
    }

    std::printf(
      "simulation: an echo between two nodes; simulated seconds until the last byte is "
      "back (least / median / most)\n");
    bool ran = false;
    for(Scenario scenario : scenarios) {
        if(!onlyScenario.empty() && scenario.name != onlyScenario) { continue; }
        if(bytes != 0) { scenario.bytes = bytes; }
        for(auto const& on : scenario.wires) {
            if(!onlyProfile.empty() && on.profile != onlyProfile) { continue; }
            for(bool const family6 : {false, true}) {
                if((family == 4 && family6) || (family == 6 && !family6)) { continue; }
                ran = true;
                if(!single) {
                    cell(scenario, on, family6, first, count != 0 ? count : scenario.seeds);
                    saidOnlyItsOwn(scenario, on, family6);
                    continue;
                }
                auto const outcome = transfer(scenario, on, family6, first, capture);
                std::printf(
                  "  %s, %s, IPv%c, seed %llu: %s; %s s, %u timeouts, %u fast "
                  "retransmits, %u window probes, %u holds ended\n",
                  std::string{scenario.name}.c_str(),
                  std::string{on.profile}.c_str(),
                  family6 ? '6' : '4',
                  static_cast<unsigned long long>(first),
                  explain(outcome).c_str(),
                  seconds(outcome.took).c_str(),
                  outcome.timeouts,
                  outcome.fastRetransmits,
                  outcome.probes,
                  outcome.holdsEnded);
                check(outcome.good(on.limit.has_value()), "that run");
                check(wroteSmall(scenario, outcome),
                      "its small writes left as segments of their own: "
                        + std::to_string(outcome.clientSegments) + " segments, "
                        + std::to_string(outcome.clientNagleHeld) + " held for Nagle");
                saidOnlyItsOwn(scenario, on, family6);
            }
        }
    }
    if(!ran) {
        std::printf("nothing of that name; the scenarios and their wires:\n");
        for(auto const& scenario : scenarios) {
            std::printf("  '%s':", std::string{scenario.name}.c_str());
            for(auto const& on : scenario.wires) {
                std::printf(" '%s'", std::string{on.profile}.c_str());
            }
            std::printf("\n");
        }
        return 2;
    }

    // On a run of everything: the first scenario once more, with the wire's ports in memory beside it.
    if(onlyScenario.empty() && onlyProfile.empty() && family == 0 && !single) {
        seedsThatOnceFailed();
        tenClientsFinishAtOtherSizes();
        acknowledgementsCrossTheProbeOctet();
        aFailedClientDoesNotHoldUpTheLateReader();
        theLateReaderStartsOnceTheOthersHaveTheirBytes();
        aCloseThatTakesLongerThanAMinuteIsWaitedFor();
        randomLossHalvesNothing();
        aBlackHoleIsStillFound();
        theWireInMemoryIsTheSameWire(first);
        theLoopStepsAMillisecondOrStrides();
        aClockInStridesEndsTheSameWay(first);
    }

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

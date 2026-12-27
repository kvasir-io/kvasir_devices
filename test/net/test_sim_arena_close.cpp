// What closing connections keep of a shared arena, simulated as a throughput matrix runs a 10BASE-T1S
// device (SimChips.hpp, `tc6`): a mixed cell - four downloads beside four uploads - ends, the peer lets go of every
// connection as a host's program does when it ends (a download with data unread: a reset; or a FIN; an upload: a FIN
// behind what it still has queued), the UDP cells take their 15 s, and then one upload starts. Both shapes of the 32
// blocks: one reserved a ring for eight connections, two for six.
//
// While the connections close, no ring whose direction has ended - the peer's FIN came, the application closed or
// let go - holds a block with nothing in it (TcpConnection::finishReservations); after the UDP cells nothing at all
// is held, and the upload moves as fast as on a device that ran nothing before.
//
// Neither shape slows the upload here. What slowed one beside it, in both shapes alike and not with the ring unshared:
// connections that send a segment now and then take turns at the link's receive ring of two frames (Tcp::giveTurns),
// and the room a turn offered one with nothing to send counted for tcpReceivingFor, 250 ms - two or four of them
// sending a segment every 300 ms held the two turns, and the upload moved 1.37 and 0.04 Mbit/s. Now it counts for
// a round trip's timeout, not tcpDelayedAck at least on a ring of two (Tcp::offeredAgain): the checks at the end,
// and the table. And connections whose application reads nothing, their receive ring full, counted as waiting for a
// turn they could not be given - now they have no part (Tcp::hasPart). Whether that is what slowed a device after
// its mixed cell is not shown here: the uploads of that cell end within a second, and no shape held anything after
// it. What is: connections whose sender stopped and kept them open held their places among the reserving ones for as
// long as they stayed open - now one that finds every place taken takes the place of one not heard for a
// retransmission timeout (Tcp::yieldPlace), and only then: given back unasked, the blocks went to the rings of
// connections that read nothing.
//
//   test_sim_arena_close              the checks
//   test_sim_arena_close --census     the same, and what each of the server's connections holds when the upload starts
//   test_sim_arena_close --trickles   the table: upload/1 beside 0 to 4 connections sending a segment every T

#include "MemoryFrames.hpp"
#include "SimChips.hpp"
#include "SimTransfer.hpp"

#include <array>
#include <chrono>
#include <cstdio>
#include <map>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace {

using namespace NetSim;

// The manual clock in microseconds.
struct FineClock {
    using duration   = std::chrono::microseconds;
    using time_point = std::chrono::time_point<FineClock, duration>;

    static inline time_point current{};

    static time_point now() { return current; }

    static void advance(duration by) { current += by; }

    static void reset() { current = time_point{}; }
};

int failures = 0;
int checks   = 0;

void check(bool               ok,
           std::string const& what) {
    ++checks;
    if(!ok) { ++failures; }
    std::printf("  %-100s %s\n", what.c_str(), ok ? "ok" : "FAILED");
}

// The 10BASE-T1S device's sizing (SimChips.hpp: two frames of its receive buffer shared) with the arena's
// reservation as `Reserved` blocks a ring for `Reserving` connections - 1 x 8 as the T1S traits ship it, 2 x 6 the
// other shape of the same 32 blocks.
template<std::size_t Reserved,
         std::size_t Reserving,
         std::size_t Floor      = T1sSizing<2 * 1448>::tcp.arenaFloorBlocks,
         std::size_t ReservedRx = Reserved,
         std::size_t Blocks     = T1sSizing<2 * 1448>::tcp.arenaBlocks>
struct T1sArena : T1sSizing<2 * 1448> {
    static constexpr TcpSizing tcp = [] {
        TcpSizing sizing                    = T1sSizing<2 * 1448>::tcp;
        sizing.arenaReservedBlocksPerConn   = Reserved;
        sizing.arenaReservedRxBlocksPerConn = ReservedRx;
        sizing.arenaReservingConnections    = Reserving;
        sizing.arenaFloorBlocks             = Floor;
        sizing.arenaBlocks                  = Blocks;
        return sizing;
    }();
};

constexpr std::uint16_t sinkPort   = echoPort;
constexpr std::uint16_t sourcePort = 9;
constexpr std::uint64_t sourceSeed = 1;

// What arrives is taken at once.
template<typename Port>
class Sink {
public:
    explicit Sink(Port port) : port_{port} {}

    template<typename Tick>
    void service(Tick const& /* tick */) {
        port_.service([&](auto& connection) {
            for(;;) {
                std::array<std::byte, 2048> chunk{};
                auto const                  got = connection.receive(std::span<std::byte>{chunk});
                if(got.empty()) { break; }
                bytes += got.size();
            }
        });
    }

    std::size_t bytes{};

private:
    Port port_;
};

// A stream as fast as it is taken.
template<typename Port>
class Source {
public:
    explicit Source(Port port) : port_{port} {}

    template<typename Tick>
    void service(Tick const& /* tick */) {
        port_.service([&](auto& connection) {
            for(;;) {
                std::array<std::byte, 1024> chunk{};
                auto const                  room = std::min(connection.sendSpace(), chunk.size());
                if(room == 0) { break; }
                for(std::size_t k = 0; k < room; ++k) { chunk[k] = streamByte(sourceSeed, k); }
                if(connection.send(std::span<std::byte const>{chunk}.first(room)) < room) { break; }
            }
        });
    }

private:
    Port port_;
};

// The port whose application reads nothing: what arrives stays in the receive ring.
constexpr std::uint16_t unreadPort = 5001;

template<typename Port>
class Unread {
public:
    explicit Unread(Port port) : port_{port} {}

    template<typename Tick>
    void service(Tick const& /* tick */) {
        port_.service([](auto& /* connection */) {});
    }

private:
    Port port_;
};

// The port that sends back what arrives (pipe), as the device's echo service does.
constexpr std::uint16_t echoBackPort = 2007;

enum class Kind : std::uint8_t { upload, download, trickle, unread, echoUnread };

template<typename Sizing>
class Bench {
public:
    using ClientStation = Station<ClientConfig<RoomyPeerSizing>, MemoryIo, FineClock>;
    using ServerStation
      = Station<ServerConfig<Sizing>, MemoryIo, FineClock, DeviceIo<FineClock, MemoryIo>>;
    using Client = typename ClientStation::Node::Client;

    explicit Bench(std::uint64_t seed)
      : wire_{(FineClock::reset(),
               FineClock::advance(std::chrono::seconds{5}),
               seed)}
      , client_{std::make_unique<ClientStation>(wire_,
                                                seed * 2 + 1)}
      , server_{std::make_unique<ServerStation>(wire_,
                                                seed * 2 + 2)}
      , serverEnd_{wire_.stationEnd(server_->port)} {
        DeviceSpec spec = tc6.bus;
        medium_.emplace(spec.lineByteTime, lineOverheadBytes);
        spec.medium = &*medium_;
        bus_.emplace(spec);
        DeviceIo<FineClock, MemoryIo>::attach(serverEnd_, *bus_);
        wire_.impair(client_->port, {.jitter = 50us, .medium = &*medium_, .mediumSide = 0});
        wire_.impair(server_->port, {.jitter = 50us});
    }

    Bench(Bench const&)            = delete;
    Bench& operator=(Bench const&) = delete;

    ~Bench() { DeviceIo<FineClock, MemoryIo>::detach(serverEnd_); }

    // `uploads` and `downloads` at once for `lasting`; what the sink took then.
    std::size_t run(std::size_t               uploads,
                    std::size_t               downloads,
                    std::chrono::milliseconds lasting) {
        start(uploads, downloads, 0);
        std::size_t const before = sink_.bytes;
        passFor(lasting, true);
        return sink_.bytes - before;
    }

    // One upload beside `trickles` connections that each send one full segment every `every` and nothing else, as
    // a sender does that has little to send or waits long between its segments; what of the upload the sink took.
    std::size_t runBeside(std::size_t               trickles,
                          std::chrono::milliseconds every,
                          std::chrono::milliseconds lasting) {
        start(1, 0, trickles);
        trickleEvery_            = every;
        std::size_t const before = sink_.bytes;
        trickled_                = 0;
        passFor(lasting, true);
        return sink_.bytes - before - std::min(trickled_, sink_.bytes - before);
    }

    // One upload beside `unread` uploads to a port whose application reads nothing (Unread): what of the upload the
    // sink took.
    std::size_t runBesideUnread(std::size_t               unread,
                                std::chrono::milliseconds lasting) {
        start(1, 0, 0, unread);
        std::size_t const before = sink_.bytes;
        passFor(lasting, true);
        return sink_.bytes - before;
    }

    // `echoes` connections to the port that sends back what arrives (Echo), whose peer sends as fast as it may and
    // reads nothing - its window closes, and the device's send ring is left with what it echoes - for `filling`;
    // then one upload beside them for `lasting`: what of the upload the sink took.
    std::size_t runBesideEchoUnread(std::size_t               echoes,
                                    std::chrono::milliseconds filling,
                                    std::chrono::milliseconds lasting) {
        start(0, 0, 0, 0, echoes);
        passFor(filling, true);
        std::size_t const before = sink_.bytes;
        addUploads(1, lasting);
        return sink_.bytes - before;
    }

    // `stopped` connections whose sender sends one full segment and then nothing while it keeps them open, as a host's
    // upload does that sits behind a window or whose program waits; after `quiet`, `uploads` uploads beside them.
    void startStopped(std::size_t               stopped,
                      std::chrono::milliseconds quiet) {
        start(0, 0, stopped);
        trickleEvery_ = std::chrono::hours{1};
        stopped_      = stopped;
        passFor(100ms, true);
        wakeStopped(quiet);
    }

    void addUploads(std::size_t               uploads,
                    std::chrono::milliseconds lasting) {
        for(std::size_t i = 0; i < uploads; ++i) {
            kinds_.push_back(Kind::upload);
            lastTrickle_.emplace_back();
            jobs_.push_back(std::make_unique<Client>(client_->node.tcpClient({})));
            (void)jobs_.back()->connect(IpAddr{ServerConfig<Sizing>::ipConfig.ownIp}, sinkPort);
        }
        passFor(lasting, true);
    }

    // `unread` uploads to the port whose application reads nothing (Unread) opened beside what runs, for `lasting`.
    void addUnread(std::size_t               unread,
                   std::chrono::milliseconds lasting) {
        for(std::size_t i = 0; i < unread; ++i) {
            kinds_.push_back(Kind::unread);
            lastTrickle_.emplace_back();
            jobs_.push_back(std::make_unique<Client>(client_->node.tcpClient({})));
            (void)jobs_.back()->connect(IpAddr{ServerConfig<Sizing>::ipConfig.ownIp}, unreadPort);
        }
        passFor(lasting, true);
    }

    // `unread` uploads to that port sending for `filling` - their rings full by then - and then one upload beside them:
    // the octets it moved in `lasting`.
    std::size_t runAfterUnread(std::size_t               unread,
                               std::chrono::milliseconds filling,
                               std::chrono::milliseconds lasting) {
        start(0, 0, 0, unread);
        passFor(filling, true);
        std::size_t const before = sink_.bytes;
        addUploads(1, lasting);
        return sink_.bytes - before;
    }

    // The stopped ones become uploads: they send as fast as they may, for `lasting`.
    void wakeStoppedAsUploads(std::chrono::milliseconds lasting) {
        for(std::size_t i = 0; i < stopped_; ++i) { kinds_[i] = Kind::upload; }
        passFor(lasting, true);
    }

    // The server's twin of the client's connection `job`: its RCV.NXT (0 when there is none).
    [[nodiscard]] std::uint32_t twinRcvNxt(std::size_t job) {
        std::uint16_t const port = jobs_[job]->stream().localPort();
        for(auto const& connection : server_->stack().tcp.conns) {
            if(connection.state == TcpState::closed || connection.remotePort != port) { continue; }
            return connection.rcvNxt.value();
        }
        return 0;
    }

    // `quiet` connections to the sink opened, which send nothing.
    void addQuiet(std::size_t quiet) {
        trickleEvery_ = std::chrono::hours{1};
        for(std::size_t i = 0; i < quiet; ++i) {
            kinds_.push_back(Kind::trickle);
            lastTrickle_.push_back(FineClock::now());
            jobs_.push_back(std::make_unique<Client>(client_->node.tcpClient({})));
            (void)jobs_.back()->connect(IpAddr{ServerConfig<Sizing>::ipConfig.ownIp}, sinkPort);
        }
    }

    // `downloads` and `unread` (uploads to Unread) opened, nothing else.
    void open(std::size_t downloads,
              std::size_t unread) {
        start(0, downloads, 0, unread);
    }

    // The stopped ones send a segment again.
    void wakeStopped(std::chrono::milliseconds lasting) {
        for(std::size_t i = 0; i < stopped_; ++i) {
            std::array<std::byte, 1448> chunk{};
            (void)jobs_[i]->stream().send(std::span<std::byte const>{chunk});
        }
        passFor(lasting, true);
    }

    // The server's twins of the client's connections [from, to): blocks they hold, and how many hold a reservation.
    struct Twins {
        std::size_t blocks{};
        std::size_t reserving{};
        std::size_t count{};
    };

    [[nodiscard]] Twins twins(std::size_t from,
                              std::size_t to) {
        Twins result;
        for(std::size_t i = from; i < to; ++i) {
            std::uint16_t const port = jobs_[i]->stream().localPort();
            for(auto const& connection : server_->stack().tcp.conns) {
                if(connection.state == TcpState::closed || connection.remotePort != port) {
                    continue;
                }
                ++result.count;
                result.blocks += connection.arenaBlocksHeld();
                if(connection.holdsReservation()) { ++result.reserving; }
            }
        }
        return result;
    }

    // Blocks the send ring of the server's twin of the client's connection `job` holds.
    [[nodiscard]] std::size_t twinSendBlocks(std::size_t job) {
        std::uint16_t const port = jobs_[job]->stream().localPort();
        for(auto const& connection : server_->stack().tcp.conns) {
            if(connection.state == TcpState::closed || connection.remotePort != port) { continue; }
            return connection.tx.blocksHeld();
        }
        return 0;
    }

    // Which of the server's twins of the client's connections [from, to) hold a reservation, one bit each.
    [[nodiscard]] std::uint32_t reservingSet(std::size_t from,
                                             std::size_t to) {
        std::uint32_t set = 0;
        for(std::size_t i = from; i < to; ++i) {
            if(twins(i, i + 1).reserving != 0) { set |= 1U << (i - from); }
        }
        return set;
    }

    // Nobody sends, looking every 5 ms: whether the twins of [from, to) holding a reservation stayed the same ones.
    [[nodiscard]] bool placesStay(std::chrono::milliseconds lasting,
                                  std::size_t               from,
                                  std::size_t               to) {
        std::uint32_t const first = reservingSet(from, to);
        for(auto left = lasting; left.count() > 0; left -= 5ms) {
            passFor(5ms, false);
            if(reservingSet(from, to) != first) { return false; }
        }
        return true;
    }

    // The server's twin of the client's connection `job` queues `octets` to send, and one pass goes by - less than a
    // round trip: whether the twin then holds a reservation.
    [[nodiscard]] bool queuedAndReserving(std::size_t job,
                                          std::size_t octets) {
        std::uint16_t const port = jobs_[job]->stream().localPort();
        for(auto& connection : server_->stack().tcp.conns) {
            if(connection.state == TcpState::closed || connection.remotePort != port) { continue; }
            std::array<std::byte, 1024> chunk{};
            (void)connection.send(
              std::span<std::byte const>{chunk}.first(std::min(octets, chunk.size())));
            passFor(100us, false);
            return connection.holdsReservation();
        }
        return false;
    }

    // Looking every 5 ms at the twins of [from, to) while the jobs move (or, `moving` false, nobody sends): the fewest
    // that held a reservation.
    [[nodiscard]] std::size_t watchingReserving(std::chrono::milliseconds lasting,
                                                std::size_t               from,
                                                std::size_t               to,
                                                bool                      moving) {
        std::size_t fewest = to - from;
        for(auto left = lasting; left.count() > 0; left -= 5ms) {
            passFor(5ms, moving);
            fewest = std::min(fewest, twins(from, to).reserving);
        }
        return fewest;
    }

    // `trickles` connections to the sink opened beside what runs, each sending a full segment every `every` once the
    // jobs move.
    void addTrickles(std::size_t               trickles,
                     std::chrono::milliseconds every) {
        trickleEvery_ = every;
        for(std::size_t i = 0; i < trickles; ++i) {
            kinds_.push_back(Kind::trickle);
            lastTrickle_.emplace_back();
            jobs_.push_back(std::make_unique<Client>(client_->node.tcpClient({})));
            (void)jobs_.back()->connect(IpAddr{ServerConfig<Sizing>::ipConfig.ownIp}, sinkPort);
        }
    }

    // The peer lets go as a host's socket does when its program ends: a download with data unread draws a reset
    // (Linux: tcp_close, data_was_unread), an upload closes behind what it still has queued and finishes by itself.
    void letGo(bool resetDownloads) {
        for(std::size_t i = 0; i < jobs_.size(); ++i) {
            if(kinds_[i] == Kind::download && resetDownloads) {
                jobs_[i]->stream().abort();
            } else {
                jobs_[i]->stream().close();
            }
            jobs_[i]->stream().reset();
        }
        jobs_.clear();
        kinds_.clear();
    }

    // The jobs send and read as they do in a cell.
    void move(std::chrono::milliseconds lasting) { passFor(lasting, true); }

    // Nobody sends; the stacks go on with what they have.
    void idle(std::chrono::milliseconds lasting) { passFor(lasting, false); }

    // The same, looking every 5 ms at the blocks rings hold for a direction that has ended with nothing in them
    // (idleBlocks): the most seen.
    std::size_t idleWatching(std::chrono::milliseconds lasting) {
        std::size_t most = 0;
        for(auto left = lasting; left.count() > 0; left -= 5ms) {
            passFor(5ms, false);
            most = std::max(most, idleBlocks());
        }
        return most;
    }

    // Blocks held by an empty ring whose direction has ended: the receive ring of a connection the peer's FIN
    // ended or whose handle is gone, the send ring of one the application closed or let go
    // (TcpConnection::receivesMore, sendsMore). They hold nothing and will be given nothing.
    [[nodiscard]] std::size_t idleBlocks() {
        std::size_t idle = 0;
        for(auto const& connection : server_->stack().tcp.conns) {
            if(connection.state == TcpState::closed) { continue; }
            bool const receivingEnded = !connection.used || connection.peerHasClosed();
            bool const sendingEnded   = !connection.used || connection.closeRequested;
            if(receivingEnded && connection.rx.empty()) { idle += connection.rx.blocksHeld(); }
            if(sendingEnded && connection.tx.empty()) { idle += connection.tx.blocksHeld(); }
        }
        return idle;
    }

    [[nodiscard]] auto& server() { return *server_; }

    // Arena blocks the server's connections hold, all of them.
    [[nodiscard]] std::size_t blocksHeld() {
        std::size_t held = 0;
        for(auto const& connection : server_->stack().tcp.conns) {
            held += connection.arenaBlocksHeld();
        }
        return held;
    }

    void census() {
        for(auto const& connection : server_->stack().tcp.conns) {
            if(connection.state == TcpState::closed && connection.arenaBlocksHeld() == 0) {
                continue;
            }
            std::printf(
              "    port %5u -> %5u  state %2u  used %d  reserved rx %zu tx %zu  holds %zu + %zu "
              "blocks"
              "  (rx %zu octets, tx %zu)\n",
              static_cast<unsigned>(connection.remotePort),
              static_cast<unsigned>(connection.localPort),
              static_cast<unsigned>(connection.state),
              connection.used ? 1 : 0,
              connection.rx.reserved(),
              connection.tx.reserved(),
              connection.rx.blocksHeld(),
              connection.tx.blocksHeld(),
              connection.rx.size(),
              connection.tx.size());
        }
    }

private:
    void start(std::size_t uploads,
               std::size_t downloads,
               std::size_t trickles,
               std::size_t unread     = 0,
               std::size_t echoUnread = 0) {
        kinds_.clear();
        jobs_.clear();
        kinds_.insert(kinds_.end(), uploads, Kind::upload);
        kinds_.insert(kinds_.end(), downloads, Kind::download);
        kinds_.insert(kinds_.end(), trickles, Kind::trickle);
        kinds_.insert(kinds_.end(), unread, Kind::unread);
        kinds_.insert(kinds_.end(), echoUnread, Kind::echoUnread);
        lastTrickle_.assign(kinds_.size(), FineClock::time_point{});
        for(Kind const kind : kinds_) {
            jobs_.push_back(std::make_unique<Client>(client_->node.tcpClient({})));
            (void)jobs_.back()->connect(IpAddr{ServerConfig<Sizing>::ipConfig.ownIp},
                                        kind == Kind::download     ? sourcePort
                                        : kind == Kind::unread     ? unreadPort
                                        : kind == Kind::echoUnread ? echoBackPort
                                                                   : sinkPort);
        }
    }

    void passFor(std::chrono::microseconds lasting,
                 bool                      moving) {
        auto const end = FineClock::now() + lasting;
        while(FineClock::now() < end) {
            for(unsigned turn = 0; turn < 4; ++turn) {
                (void)clientGroup_.poll();
                for(std::size_t i = 0; i < jobs_.size(); ++i) {
                    jobs_[i]->service(Tick<FineClock>{FineClock::now()});
                    auto& stream = jobs_[i]->stream();
                    if(!stream || !moving) { continue; }
                    if(kinds_[i] == Kind::trickle) {
                        if(FineClock::now() - lastTrickle_[i] >= trickleEvery_) {
                            std::array<std::byte, 1448> chunk{};
                            std::size_t const           taken
                              = stream.send(std::span<std::byte const>{chunk});
                            trickled_ += taken;
                            if(taken != 0) { lastTrickle_[i] = FineClock::now(); }
                        }
                        continue;
                    }
                    if(kinds_[i] == Kind::upload || kinds_[i] == Kind::unread
                       || kinds_[i] == Kind::echoUnread)
                    {
                        for(;;) {
                            std::array<std::byte, 1024> chunk{};
                            auto const room = std::min(stream.sendSpace(), chunk.size());
                            if(room == 0) { break; }
                            if(stream.send(std::span<std::byte const>{chunk}.first(room)) < room) {
                                break;
                            }
                        }
                    } else {
                        for(;;) {
                            std::array<std::byte, 2048> chunk{};
                            if(stream.receive(std::span<std::byte>{chunk}).empty()) { break; }
                        }
                    }
                }
                DeviceIo<FineClock, MemoryIo>::flush(serverEnd_);
                if(bus_ && bus_->begin(FineClock::now())) {
                    DeviceIo<FineClock, MemoryIo>::sendFirst(serverEnd_,
                                                             server_->eth(),
                                                             Kvasir::Linux::Direction::out);
                    (void)serverGroup_.poll();
                    bus_->passed(FineClock::now());
                }
                wire_.pass(FineClock::now());
                FineClock::advance(25us);
            }
        }
    }

    Wire<FineClock, MemoryIo>              wire_;
    std::unique_ptr<ClientStation>         client_;
    std::unique_ptr<ServerStation>         server_;
    int                                    serverEnd_;
    std::optional<Medium>                  medium_;
    std::optional<Device<FineClock>>       bus_;
    Sink<decltype(server_->node.tcp(0))>   sink_{server_->node.tcp(sinkPort)};
    Source<decltype(server_->node.tcp(0))> source_{server_->node.tcp(sourcePort)};
    Unread<decltype(server_->node.tcp(0))> unread_{server_->node.tcp(unreadPort)};
    Echo<decltype(server_->node.tcp(0))>   echo_{server_->node.tcp(echoBackPort)};
    ServiceGroup<typename ServerStation::Node,
                 decltype(sink_),
                 decltype(source_),
                 decltype(unread_),
                 decltype(echo_)>
      serverGroup_{server_->node, sink_, source_, unread_, echo_};
    ServiceGroup<typename ClientStation::Node> clientGroup_{client_->node};
    std::vector<Kind>                          kinds_;
    std::vector<std::unique_ptr<Client>>       jobs_;
    std::vector<FineClock::time_point>         lastTrickle_;
    std::chrono::milliseconds                  trickleEvery_{};
    std::size_t                                trickled_{};
    std::size_t                                stopped_{};
};

struct AfterMixed {
    std::size_t
      idleWhileClosing{};   // the most blocks rings of ended directions held empty, the second after
    std::size_t   heldAfterGap{};   // arena blocks held when the upload starts
    double        megabits{};       // the upload's
    std::uint32_t windowClosed{};   // zero windows the server advertised during it
};

constexpr std::chrono::milliseconds cell{10'000};
// Between the mixed cell and the next round's first upload: udp-download and udp-upload, 5 s each, and what the
// matrix does around a cell (counters before and after).
constexpr std::chrono::milliseconds udpCells{15'000};
constexpr std::chrono::milliseconds closing{1'000};

[[nodiscard]] double rate(std::size_t bytes) {
    return static_cast<double>(bytes) * 8e-6 / std::chrono::duration<double>(cell).count();
}

// The matrix's sequence: the mixed cell, the peer letting go, the UDP cells, upload/1.
template<typename Sizing>
[[nodiscard]] AfterMixed afterMixed(std::uint64_t seed,
                                    bool          resetDownloads,
                                    bool          census) {
    Bench<Sizing> bench{seed};
    AfterMixed    result;
    (void)bench.run(4, 4, cell);
    bench.letGo(resetDownloads);
    result.idleWhileClosing = bench.idleWatching(closing);
    bench.idle(udpCells - closing);
    result.heldAfterGap = bench.blocksHeld();
    if(census) { bench.census(); }
    auto const closedBefore = bench.server().stats().tcpRxWindowClosed;
    result.megabits         = rate(bench.run(1, 0, cell));
    result.windowClosed     = bench.server().stats().tcpRxWindowClosed - closedBefore;
    return result;
}

template<typename Sizing>
[[nodiscard]] double alone() {
    Bench<Sizing> bench{1};
    return rate(bench.run(1, 0, cell));
}

// Both ways the host's downloads may end: a reset (data unread), a FIN.
template<typename Sizing>
void theArenaComesBack(char const* shape,
                       bool        census) {
    double const fresh = alone<Sizing>();
    for(bool const reset : {true, false}) {
        auto const  result = afterMixed<Sizing>(1, reset, census);
        std::string what
          = std::string{shape} + ", the downloads ended with a " + (reset ? "reset" : "FIN");
        std::printf(
          "  %s: %zu idle blocks while closing, %zu held after the gap; upload/1 %.2f Mbit/s "
          "(alone %.2f), "
          "%u zero windows\n",
          what.c_str(),
          result.idleWhileClosing,
          result.heldAfterGap,
          result.megabits,
          fresh,
          result.windowClosed);
        check(
          result.idleWhileClosing == 0,
          what
            + ": while the connections close, no empty ring of an ended direction holds a block");
        check(result.heldAfterGap == 0,
              what + ": after the UDP cells' 15 s the server holds no block");
        check(result.megabits > 0.9 * fresh, what + ": upload/1 then moves as fast as alone");
    }
}

// One upload beside two and four connections that send a segment every 300 ms and every 50 ms, at the T1S traits'
// 1 x 8: the turns they are given and do not use go back after a round trip's timeout (Tcp::offeredAgain), and the
// upload moves at least half as fast as alone - counted for tcpReceivingFor, 1.37 and 0.04 Mbit/s against 8.34 at
// 300 ms. At 50 ms two rules more show: with tcpDelayedAck at least though all that was offered had come, the turns
// were held 40 ms of 50, and with the upload's acknowledgement left to the delayed one's timer once no more turns are
// taken (Tcp::heldForNoTurn), it stood still for as long - 1.08 and 0.21 Mbit/s with both, now 5.84 and 4.67.
void theTricklesGiveTheirTurnsBack() {
    double const fresh = alone<T1sArena<1, 8>>();
    for(auto const every : {300ms, 50ms}) {
        for(std::size_t const trickles : {2U, 4U}) {
            Bench<T1sArena<1, 8>> bench{1};
            double const          megabits = rate(bench.runBeside(trickles, every, cell));
            std::array<char, 32>  said{};
            std::snprintf(said.data(), said.size(), "%.2f of %.2f Mbit/s", megabits, fresh);
            check(megabits > 0.5 * fresh,
                  "upload/1 beside " + std::to_string(trickles)
                    + " connections sending a segment every " + std::to_string(every.count())
                    + " ms: at least half as fast as alone (" + said.data() + ")");
        }
    }
}

// The 10BASE-T1S device's sizing over an arena of half as much again: rings of two connections nobody reads do not
// fill what it lends.
struct T1sRoomyArena : T1sSizing<2 * 1448> {
    static constexpr TcpSizing tcp = [] {
        TcpSizing sizing   = T1sSizing<2 * 1448>::tcp;
        sizing.arenaBlocks = sizing.arenaBlocks * 3 / 2;
        return sizing;
    }();
};

// One upload beside one and two uploads whose application reads nothing, over a roomy arena: those have no room
// for a segment left, are given no turn and hold nothing of the link's receive ring, so they have no part there either
// (Tcp::hasPart) - counted as waiting for a turn without a time limit, they took the upload to 4.58 and 4.57 Mbit/s
// against 8.34 alone, and three of them to 0.01. (Over the T1S traits' arena two of them fill what it lends, and the
// upload is left what theUnreadLeaveTheUploadASegment asks for.)
void theUnreadHaveNoPart() {
    double const fresh = alone<T1sRoomyArena>();
    for(std::size_t const unread : {1U, 2U}) {
        Bench<T1sRoomyArena> bench{1};
        double const         megabits = rate(bench.runBesideUnread(unread, cell));
        std::array<char, 32> said{};
        std::snprintf(said.data(), said.size(), "%.2f of %.2f Mbit/s", megabits, fresh);
        check(megabits > 0.8 * fresh,
              "upload/1 beside " + std::to_string(unread)
                + " more whose application reads nothing: nearly as fast as alone (" + said.data()
                + ")");
    }
}

// One upload beside three uploads whose application reads nothing, at the T1S traits' 1 x 8: their receive rings grow
// down to the arena's floor, and what is left is the upload's reservation and the floor. A reservation of one block
// of 1 KiB backs no segment of 1448 octets, and a ring that held it took nothing from the floor: a window of 1024
// octets a round trip - 3.99 Mbit/s against 8.34 alone. A receive ring holding less than a segment may take the rest
// from the floor (ResolvedTraits::tcpArenaRxFirst, ArenaRing's FirstBlocks).
// The same with the three, or four, there first, their rings full when the upload opens: its reservation of a block a
// ring took two of the floor's four, and the other two are kept for rings holding nothing. Its receive ring found no
// second block and moved 4.08 Mbit/s, 4.17 with one block from the floor, until the grown rings left one block more
// (ArenaRing::grownFloor): 6.3.
// The same, 6.5, beside two to five: rings grow down to the floor and what is owed to reservations
// (BufferArena::owed), and each that comes finds its own two blocks and the rest of a segment. Grown into what was
// owed, two of them left an upload blocks to spare (8.35), four took its second segment (4.13) and six all of it: it
// moved nothing in 10 s. With six and the upload one place among the reserving eight is free, and the arena lends
// little beside it: 4.1.
void theUnreadLeaveTheUploadASegment(bool census) {
    double const fresh = alone<T1sArena<1, 8>>();
    for(auto const& [unread, part] :
        {
          std::pair{2U, 0.7},
          std::pair{3U, 0.7},
          std::pair{4U, 0.7},
          std::pair{6U, 0.4}
    })
    {
        Bench<T1sArena<1, 8>> bench{1};
        double const          megabits = rate(bench.runAfterUnread(unread, 3000ms, cell));
        if(census) { bench.census(); }
        std::array<char, 96> said{};
        std::snprintf(said.data(),
                      said.size(),
                      "at least %.0f %% as fast as alone (%.2f of %.2f Mbit/s)",
                      100.0 * part,
                      megabits,
                      fresh);
        check(megabits > part * fresh,
              "upload/1 opened once " + std::to_string(unread)
                + " more, whose application reads nothing, have filled their rings: "
                + said.data());
    }
    Bench<T1sArena<1, 8>> bench{1};
    double const          megabits = rate(bench.runBesideUnread(3, cell));
    if(census) { bench.census(); }
    std::array<char, 32> said{};
    std::snprintf(said.data(), said.size(), "%.2f of %.2f Mbit/s", megabits, fresh);
    check(
      megabits > 0.7 * fresh,
      std::string{
        "upload/1 beside 3 more whose application reads nothing: at least 70 % as fast as alone ("}
        + said.data() + ")");
}

// One upload beside an echo connection whose peer sends and stops reading, at the T1S traits' 1 x 8: the peer's
// window closes, and what the echo service queues after that cannot leave. A send ring may not take blocks from the
// arena for octets past a segment beyond the peer's right edge (TcpConnection::sendGrowth): unbounded, the echo
// connection held 27 of the 32 blocks, 16 of them in its send ring.
void theEchoWhosePeerStopsReadingIsBounded(bool census) {
    double const          fresh = alone<T1sArena<1, 8>>();
    Bench<T1sArena<1, 8>> bench{1};
    double const          megabits = rate(bench.runBesideEchoUnread(1, 3000ms, cell));
    auto const            echo     = bench.twins(0, 1);
    auto const            sendRing = bench.twinSendBlocks(0);
    if(census) { bench.census(); }
    std::array<char, 32> said{};
    std::snprintf(said.data(), said.size(), "%.2f of %.2f Mbit/s", megabits, fresh);
    check(echo.count == 1 && sendRing <= 3,
          "an echo whose peer reads nothing: its send ring holds at most 3 blocks ("
            + std::to_string(sendRing) + ", " + std::to_string(echo.blocks) + " in all)");
    check(megabits > 0.7 * fresh,
          std::string{"upload/1 beside it: at least 70 % as fast as alone ("} + said.data() + ")");
}

// One upload beside seven such connections, every other place: their rings hold all there is to lend, and the upload
// has what its own place was promised. Of 44 blocks of 1 KiB, one of them to receive with, it moved 4.0 Mbit/s here,
// its peer sending whatever fits the window; a peer that waits for room for a segment (RFC 1122 section 4.2.3.4)
// sends one probe a persist timeout. Promised two (TcpSizing::arenaReservedRxBlocksPerConn), of eight blocks more, a
// segment always fits.
void aPlaceOfASegmentCarriesTheUpload(bool census) {
    using Segment        = T1sArena<1, 8, T1sSizing<2 * 1448>::tcp.arenaFloorBlocks, 2, 52>;
    double const   fresh = alone<Segment>();
    Bench<Segment> bench{1};
    double const   megabits = rate(bench.runBesideEchoUnread(7, 3000ms, cell));
    auto const     upload   = bench.twins(7, 8);
    if(census) { bench.census(); }
    std::array<char, 32> said{};
    std::snprintf(said.data(), said.size(), "%.2f of %.2f Mbit/s", megabits, fresh);
    check(upload.reserving == 1 && upload.blocks >= 2,
          "two blocks promised to receive with: an upload beside seven whose peers read nothing "
          "holds them ("
            + std::to_string(upload.blocks) + " in all)");
    check(megabits > 0.7 * fresh,
          std::string{"and is at least 70 % as fast as alone ("} + said.data() + ")");
}

// Four connections whose sender sent a segment and then stopped, kept open - as the host's uploads of a starved mixed
// cell sat behind the device's window with their data unsent - and four uploads opened two seconds later, in both
// shapes of the arena: an upload that finds every place taken takes the place of a stopped one (Tcp::yieldPlace), so
// every upload holds a reservation, the stopped ones keep the places left, and one that queues octets again takes a
// place back from another stopped one. Kept, the stopped ones held four of the six places of 2 x 6, and two of the
// uploads got no reservation at all.
template<std::size_t Reserved,
         std::size_t Reserving>
void theStoppedYieldTheirPlaces(char const* shape) {
    Bench<T1sArena<Reserved, Reserving>> bench{1};
    bench.startStopped(4, 2000ms);
    std::string const what     = std::string{shape} + ": ";
    std::size_t const leftOver = std::min<std::size_t>(4, Reserving - 4);
    bench.addUploads(4, 1000ms);
    auto const uploads = bench.twins(4, 8);
    check(uploads.count == 4 && uploads.reserving == 4,
          what + "every one of four uploads opened beside four stopped ones holds a reservation ("
            + std::to_string(uploads.reserving) + ")");
    auto const stopped = bench.twins(0, 4);
    check(stopped.count == 4 && stopped.reserving == leftOver,
          what + "the stopped ones keep the places left (" + std::to_string(stopped.reserving)
            + ")");
    check(bench.placesStay(1000ms, 0, 4),
          what + "the same stopped ones keep them: a stopped one takes no other's place");
    std::size_t yielded = 0;
    while(yielded + 1 < 4 && bench.twins(yielded, yielded + 1).reserving != 0) { ++yielded; }
    check(leftOver == 4 || bench.queuedAndReserving(yielded, 100),
          what
            + "one that gave its place up and queues octets takes a stopped one's place at once");
    bench.wakeStopped(20ms);
    auto const woken = bench.twins(0, 4);
    check(woken.reserving == leftOver,
          what + "the stopped ones send again: as many as there are places hold a reservation ("
            + std::to_string(woken.reserving) + ")");
}

// The same without a floor (arenaFloorBlocks 0): there the reservation is all that lets a connection move its next
// octet once another has queued into every other block, and a stopped one keeps its place (Tcp::yieldPlace).
void withoutAFloorTheStoppedKeepTheirPlaces() {
    Bench<T1sArena<2, 6, 0>> bench{1};
    bench.startStopped(4, 2000ms);
    bench.addUploads(4, 1000ms);
    auto const stopped = bench.twins(0, 4);
    check(stopped.count == 4 && stopped.reserving == 4,
          "2 x 6 without a floor: the stopped ones keep their places beside four uploads ("
            + std::to_string(stopped.reserving) + ")");
}

// Six connections whose sender stopped, then three uploads into the port whose application reads nothing - their
// receive rings grow down to the arena's floor - and then the six upload as fast as they may for 10 s: each of them
// moves. Given back as soon as their peers stopped, the reservations went to the unread rings, and four of the six
// found the arena at its floor and moved nothing beside two that took it.
template<std::size_t Reserved,
         std::size_t Reserving>
void theWokenAllMove(char const* shape) {
    Bench<T1sArena<Reserved, Reserving>> bench{1};
    bench.startStopped(6, 2000ms);
    bench.addUnread(3, 3000ms);
    std::array<std::uint32_t, 6> before{};
    for(std::size_t i = 0; i < before.size(); ++i) { before[i] = bench.twinRcvNxt(i); }
    bench.wakeStoppedAsUploads(10000ms);
    std::size_t least = ~std::size_t{0};
    std::string each;
    for(std::size_t i = 0; i < before.size(); ++i) {
        std::size_t const moved = static_cast<std::uint32_t>(bench.twinRcvNxt(i) - before[i]);
        least                   = std::min(least, moved);
        each += " " + std::to_string(moved);
    }
    check(least != 0,
          std::string{shape}
            + ": six uploads whose sender had stopped, beside three unread, each move:" + each);
}

// A download whose reader stopped reading, and an upload into the port whose application reads nothing, beside seven
// connections that open and send nothing - every place is taken, and one of them has none: the peer of either is heard
// only when it answers or sends a probe, ever further apart, but octets wait on each - queued to send, or unread - and
// neither gives its place up (Tcp::peerStopped).
void theWaitingKeepTheirReservations() {
    Bench<T1sArena<1, 8>> bench{1};
    bench.open(1, 1);
    bench.move(500ms);
    bench.addQuiet(7);
    std::size_t const fewest = bench.watchingReserving(8000ms, 0, 2, false);
    check(bench.twins(0, 2).count == 2 && fewest == 2,
          "a download nobody reads and an upload into a port that reads nothing, every place "
          "taken: both hold their reservation for 8 s (fewest "
            + std::to_string(fewest) + ")");
}

// Every place is taken and a connection wants one, for 8 s: one whose peer is heard every 50 ms, its rings empty in
// between, keeps its place, and so does an upload into the port whose application reads nothing - its peer heard
// only at its probes, ever further apart, but octets wait on it (Tcp::peerStopped). Eight such senders first and the
// unread upload wanting a place; then the unread upload first and eight senders, one of them wanting.
void theHeardKeepTheirPlaces() {
    {
        Bench<T1sArena<1, 8>> bench{1};
        bench.addTrickles(8, 50ms);
        bench.move(3000ms);
        bench.addUnread(1, 100ms);
        std::size_t const fewest = bench.watchingReserving(8000ms, 0, 8, true);
        check(fewest == 8,
              "eight heard every 50 ms, an unread upload wanting one: all keep theirs (fewest "
                + std::to_string(fewest) + ")");
    }
    {
        Bench<T1sArena<1, 8>> bench{1};
        bench.addUnread(1, 500ms);
        bench.addTrickles(8, 50ms);
        bench.move(3000ms);
        std::size_t const fewest = bench.watchingReserving(8000ms, 0, 1, true);
        check(fewest == 1,
              "an unread upload, eight heard every 50 ms, one wanting: it keeps its own (fewest "
                + std::to_string(fewest) + ")");
    }
}

// One upload beside connections that send a segment now and then (Bench::runBeside), 10 s, in both shapes of the
// arena and with the link's receive ring not shared (linkRxBytes 0): Mbit/s of the upload.
void besideTrickles() {
    std::printf(
      "upload/1 beside N connections sending one segment every T: Mbit/s of the upload\n"
      "   T        N |  1 x 8   2 x 6   ring not shared\n");
    for(auto const every : {50ms, 300ms, 1000ms}) {
        for(std::size_t const trickles : {0U, 1U, 2U, 4U}) {
            Bench<T1sArena<1, 8>> one{1};
            Bench<T1sArena<2, 6>> two{1};
            Bench<T1sSizing<0>>   unshared{1};
            double const          a = rate(one.runBeside(trickles, every, cell));
            double const          b = rate(two.runBeside(trickles, every, cell));
            double const          c = rate(unshared.runBeside(trickles, every, cell));
            std::printf("%5lld ms %4zu | %6.2f  %6.2f  %6.2f\n",
                        static_cast<long long>(every.count()),
                        trickles,
                        a,
                        b,
                        c);
        }
    }
}

}   // namespace

int main(int   argc,
         char* argv[]) {
    // Four downloads and four uploads opened at once fill the staging ring in front of the transmit memory of two
    // frames: a SYN-ACK is not sent, and its SYN comes again (test_sim_ring_segment, --device).
    UcLogShim::allow("tcp: SYN-ACK could not be sent (link backpressure)");
    bool const census = argc > 1 && std::string_view{argv[1]} == "--census";
    if(argc > 1 && std::string_view{argv[1]} == "--trickles") {
        besideTrickles();
        return 0;
    }
    std::printf("A 10BASE-T1S device after the mixed cell: the arena as an idle device has it\n");
    theArenaComesBack<T1sArena<1, 8>>("1 x 8", census);
    theArenaComesBack<T1sArena<2, 6>>("2 x 6", census);
    std::printf("Connections that send a segment now and then beside an upload\n");
    theTricklesGiveTheirTurnsBack();
    std::printf("Connections whose application reads nothing beside an upload\n");
    theUnreadHaveNoPart();
    theUnreadLeaveTheUploadASegment(census);
    std::printf("An echo connection whose peer stops reading beside an upload\n");
    theEchoWhosePeerStopsReadingIsBounded(census);
    aPlaceOfASegmentCarriesTheUpload(census);
    std::printf("Connections whose sender stopped\n");
    theStoppedYieldTheirPlaces<1, 8>("1 x 8");
    theStoppedYieldTheirPlaces<2, 6>("2 x 6");
    withoutAFloorTheStoppedKeepTheirPlaces();
    theWokenAllMove<1, 8>("1 x 8");
    theWokenAllMove<2, 6>("2 x 6");
    theWaitingKeepTheirReservations();
    theHeardKeepTheirPlaces();
    std::printf("%d checks\n%s\n", checks, failures == 0 ? "all checks passed" : "FAILURES");
    return failures == 0 ? 0 : 1;
}

// Several downloads at once, on the devices of SimChips.hpp: does each get its part of the link?
//
// The stack serves its connections one after the other, and what one of them sends takes room the next one finds gone:
// the frames of the driver's staging ring, the blocks of the shared arena its send ring grows into. Always in the same
// order, the first connections took what the link let go in a pass and the last ones got nothing, for as long as the
// first had something to send: beside four uploads the last of four downloads stood still for seconds.
//
// Measured of every connection by itself: the octets it moved, as a part of an even share, and the longest time it
// moved none. And of small requests beside the downloads, the longest time one waited for its answer.
//
//   test_sim_downloads                          the checks
//   test_sim_downloads --table [SEEDS] [LOAD] [CHIP]   1 to 8 downloads alone, beside four uploads, beside a request
//                                               every 20 ms: Mbit/s, the least and the most of an even share, the
//                                               longest standstill; LOAD, CHIP: only the rows whose names begin so

#include "MemoryFrames.hpp"
#include "SimChips.hpp"
#include "SimTransfer.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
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
    std::printf("  %-120s %s\n", what.c_str(), ok ? "ok" : "FAILED");
}

// A peer that acknowledges every segment as it comes, as a Linux client does that sets TCP_QUICKACK after every read.
struct AckEachPeer : RoomyPeerSizing {
    static constexpr std::chrono::milliseconds tcpDelayedAck{0};
};

constexpr std::uint16_t sinkPort    = 9;
constexpr std::uint16_t sourcePort  = 19;
constexpr std::size_t   requestSize = 64;

// What arrives is taken at once.
template<typename Port>
class Sink {
public:
    explicit Sink(Port port) : port_{port} {}

    template<typename Tick>
    void service(Tick const& /* tick */) {
        port_.service([](auto& connection) {
            std::array<std::byte, 2048> chunk{};
            while(!connection.receive(std::span<std::byte>{chunk}).empty()) {}
        });
    }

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
        port_.service([](auto& connection) {
            std::array<std::byte, 1024> const chunk{};
            while(auto const room = std::min(connection.sendSpace(), chunk.size())) {
                if(connection.send(std::span{chunk}.first(room)) < room) { break; }
            }
        });
    }

private:
    Port port_;
};

struct Load {
    std::size_t downloads{};
    std::size_t uploads{};
    std::size_t
      requests{};   // connections that send a request of 64 octets every 20 ms and wait for its echo
};

enum class Kind : std::uint8_t { download, upload, request };

// What the connections of one kind moved.
struct Moved {
    double                    megabits{};   // together
    double                    least{};      // the least of an even share
    double                    most{};       // the most
    std::chrono::milliseconds still{};      // the longest time one of them moved nothing
};

struct Result {
    Moved                     down{};
    Moved                     up{};
    std::chrono::milliseconds answer{};      // the longest time a request waited for its echo
    std::uint32_t             frames{};      // sent by the device
    std::uint32_t             refused{};     // segments its staging ring did not take
    std::uint32_t             held{};        // new data that waited for room there
    std::vector<std::size_t>  downloads{};   // each one's octets, in the order they were opened
};

template<typename Sizing, typename Peer>
class Bench {
public:
    using ClientStation = Station<ClientConfig<Peer>, MemoryIo, FineClock>;
    using ServerStation
      = Station<ServerConfig<Sizing>, MemoryIo, FineClock, DeviceIo<FineClock, MemoryIo>>;
    using Client = typename ClientStation::Node::Client;

    Bench(Chip const&               chip,
          std::chrono::microseconds delay,
          std::uint64_t             seed)
      : wire_{(FineClock::reset(),
               FineClock::advance(5s),
               seed)}
      , client_{std::make_unique<ClientStation>(wire_,
                                                seed * 2 + 1)}
      , server_{std::make_unique<ServerStation>(wire_,
                                                seed * 2 + 2)}
      , serverEnd_{wire_.stationEnd(server_->port)}
      , medium_{chip.bus.lineByteTime,
                lineOverheadBytes}
      , bus_{on(chip)} {
        DeviceIo<FineClock, MemoryIo>::attach(serverEnd_, bus_);
        if(chip.segment) {
            wire_.impair(client_->port,
                         {.delay = delay, .jitter = 50us, .medium = &medium_, .mediumSide = 0});
            wire_.impair(server_->port, {.delay = delay, .jitter = 50us});
        } else {
            wire_.impair(client_->port,
                         {.delay = delay, .jitter = 50us, .byteTime = megabits(100)});
            wire_.impair(server_->port,
                         {.delay = delay, .jitter = 50us, .byteTime = megabits(100)});
        }
    }

    Bench(Bench const&)            = delete;
    Bench& operator=(Bench const&) = delete;

    ~Bench() { DeviceIo<FineClock, MemoryIo>::detach(serverEnd_); }

    // The load's connections open, the downloads first, and run for half a second; then what they do in `lasting`.
    Result run(Load                      load,
               std::chrono::milliseconds lasting) {
        open(load.downloads, Kind::download);
        open(load.uploads, Kind::upload);
        open(load.requests, Kind::request);
        passFor(500ms);
        for(auto& job : jobs_) {
            job.before = job.moved;
            job.since  = FineClock::now();
            job.still  = {};
        }
        auto const& stats   = server_->stats();
        auto const  frames  = stats.framesSent;
        auto const  refused = stats.tcpSegmentsRefused;
        auto const  held    = stats.tcpSendBackpressure;
        passFor(lasting);
        Result result{.down      = movedBy(Kind::download, lasting),
                      .up        = movedBy(Kind::upload, lasting),
                      .answer    = longest(Kind::request),
                      .frames    = stats.framesSent - frames,
                      .refused   = stats.tcpSegmentsRefused - refused,
                      .held      = stats.tcpSendBackpressure - held,
                      .downloads = {}};
        for(auto const& job : jobs_) {
            if(job.kind == Kind::download) { result.downloads.push_back(job.moved - job.before); }
        }
        return result;
    }

    [[nodiscard]] std::optional<std::string> finding() const {
        if(auto const& found = client_->wireFinding()) { return "client: " + *found; }
        if(auto const& found = server_->wireFinding()) { return "server: " + *found; }
        return std::nullopt;
    }

private:
    struct Job {
        std::unique_ptr<Client>   client;
        Kind                      kind{};
        std::size_t               moved{};    // octets: read here, or acknowledged by the device
        std::size_t               before{};   // when the measuring began
        FineClock::time_point     since{};    // the last step
        std::chrono::microseconds still{};    // the longest time without one
        FineClock::time_point     nextAt{};   // a request's
        std::size_t               owed{};     // octets of the echo still to come
    };

    [[nodiscard]] DeviceSpec on(Chip const& chip) {
        DeviceSpec spec = chip.bus;
        if(chip.segment) { spec.medium = &medium_; }
        return spec;
    }

    void open(std::size_t count,
              Kind        kind) {
        for(; count != 0; --count) {
            jobs_.push_back({.client = std::make_unique<Client>(client_->node.tcpClient({})),
                             .kind   = kind,
                             .since  = FineClock::now()});
            (void)jobs_.back().client->connect(IpAddr{ServerConfig<Sizing>::ipConfig.ownIp},
                                               kind == Kind::download ? sourcePort
                                               : kind == Kind::upload ? sinkPort
                                                                      : echoPort);
            passFor(5ms);
        }
    }

    [[nodiscard]] std::chrono::milliseconds longest(Kind kind) const {
        std::chrono::microseconds most{};
        for(auto const& job : jobs_) {
            if(job.kind != kind) { continue; }
            bool const waits = kind != Kind::request || job.owed != 0;
            most = std::max({most, job.still, waits ? FineClock::now() - job.since : 0us});
        }
        return std::chrono::duration_cast<std::chrono::milliseconds>(most);
    }

    [[nodiscard]] Moved movedBy(Kind                      kind,
                                std::chrono::milliseconds lasting) const {
        std::size_t count = 0;
        std::size_t all   = 0;
        std::size_t least = ~std::size_t{0};
        std::size_t most  = 0;
        for(auto const& job : jobs_) {
            if(job.kind != kind) { continue; }
            std::size_t const octets = job.moved - job.before;
            ++count;
            all += octets;
            least = std::min(least, octets);
            most  = std::max(most, octets);
        }
        if(all == 0) { return {.still = longest(kind)}; }
        auto const part = [&](std::size_t octets) {
            return static_cast<double>(octets * count) / static_cast<double>(all);
        };
        return {.megabits
                = static_cast<double>(all) * 8e-6 / std::chrono::duration<double>(lasting).count(),
                .least = part(least),
                .most  = part(most),
                .still = longest(kind)};
    }

    // `octets` more of the job's: a step.
    static void step(Job&        job,
                     std::size_t octets) {
        if(octets == 0) { return; }
        job.moved += octets;
        job.still = std::max(job.still, FineClock::now() - job.since);
        job.since = FineClock::now();
    }

    // The octets the device has acknowledged of an upload.
    [[nodiscard]] std::size_t acknowledged(Job const& job) {
        for(auto const& connection : client_->stack().tcp.conns) {
            if(connection.state == TcpState::established
               && connection.localPort == job.client->stream().localPort())
            {
                return connection.sndUna - connection.iss;
            }
        }
        return 0;
    }

    void moveJobs() {
        for(auto& job : jobs_) {
            job.client->service(Tick<FineClock>{FineClock::now()});
            auto& stream = job.client->stream();
            if(!stream) { continue; }
            if(job.kind == Kind::upload) {
                std::array<std::byte, 1024> const chunk{};
                while(auto const room = std::min(stream.sendSpace(), chunk.size())) {
                    if(stream.send(std::span{chunk}.first(room)) < room) { break; }
                }
                if(auto const at = acknowledged(job); at > job.moved) { step(job, at - job.moved); }
                continue;
            }
            std::array<std::byte, 2048> chunk{};
            std::size_t                 came = 0;
            while(auto const got = stream.receive(std::span<std::byte>{chunk}).size()) {
                came += got;
            }
            if(job.kind == Kind::download) {
                step(job, came);
                continue;
            }
            if(job.owed != 0) {
                job.owed -= std::min(job.owed, came);
                if(job.owed == 0) { step(job, requestSize); }
            } else if(FineClock::now() >= job.nextAt && stream.sendSpace() >= requestSize) {
                std::array<std::byte, requestSize> const request{};
                (void)stream.send(std::span{request});   // sized: there is room
                job.owed   = requestSize;
                job.since  = FineClock::now();
                job.nextAt = FineClock::now() + 20ms;
            }
        }
    }

    void passFor(std::chrono::microseconds lasting) {
        auto const end = FineClock::now() + lasting;
        while(FineClock::now() < end) {
            (void)clientGroup_.poll();
            moveJobs();
            DeviceIo<FineClock, MemoryIo>::flush(serverEnd_);
            if(bus_.begin(FineClock::now())) {
                DeviceIo<FineClock, MemoryIo>::sendFirst(serverEnd_,
                                                         server_->eth(),
                                                         Kvasir::Linux::Direction::out);
                (void)serverGroup_.poll();
                bus_.passed(FineClock::now());
            }
            wire_.pass(FineClock::now());
            FineClock::advance(25us);
        }
    }

    Wire<FineClock, MemoryIo>              wire_;
    std::unique_ptr<ClientStation>         client_;
    std::unique_ptr<ServerStation>         server_;
    int                                    serverEnd_;
    Medium                                 medium_;
    Device<FineClock>                      bus_;
    Sink<decltype(server_->node.tcp(0))>   sink_{server_->node.tcp(sinkPort)};
    Source<decltype(server_->node.tcp(0))> source_{server_->node.tcp(sourcePort)};
    Echo<decltype(server_->node.tcp(0))>   echo_{server_->node.tcp(echoPort)};
    ServiceGroup<typename ServerStation::Node, decltype(sink_), decltype(source_), decltype(echo_)>
                                               serverGroup_{server_->node, sink_, source_, echo_};
    ServiceGroup<typename ClientStation::Node> clientGroup_{client_->node};
    std::vector<Job>                           jobs_;
};

// Each device: its chip, a stack sized as its boards size it, how far the peer is.
template<typename Visitor>
void eachDevice(Visitor&& visit) {
    visit.template operator()<ChipSizing<16384, 2, true>>(w5500, 0us);
    visit.template operator()<ChipSizing<13312, 8, true>>(ch390, 0us);
    visit.template operator()<T1sSizing<2 * 1448>>(tc6, 0us);
    visit.template operator()<RadioSizing<16, 4>>(radio, 2000us);
}

[[nodiscard]] std::string named(Load const& load) {
    std::string text = "download/" + std::to_string(load.downloads);
    if(load.uploads != 0) { text += "+up" + std::to_string(load.uploads); }
    if(load.requests != 0) { text += "+req" + std::to_string(load.requests); }
    return text;
}

void table(std::uint64_t    seeds,
           std::string_view onlyLoad,
           std::string_view onlyChip) {
    std::printf(
      "chip   load              | down Mbit/s  least  most  still ms | up Mbit/s  least  most  "
      "still ms | answer ms | frames  refused  held | each download's part\n");
    constexpr std::array loads{
      Load{.downloads = 1},
      Load{.downloads = 2},
      Load{.downloads = 4},
      Load{.downloads = 8},
      Load{.downloads = 1, .uploads = 4},
      Load{.downloads = 2, .uploads = 4},
      Load{.downloads = 4, .uploads = 4},
      Load{.downloads = 8, .uploads = 4},
      Load{.downloads = 4, .requests = 1},
      Load{.downloads = 8, .requests = 1},
    };
    for(auto const& load : loads) {
        if(!named(load).starts_with(onlyLoad)) { continue; }
        eachDevice([&]<typename Sizing>(Chip const& chip, std::chrono::microseconds delay) {
            if(!std::string_view{chip.name}.starts_with(onlyChip)) { return; }
            for(std::uint64_t seed = 1; seed <= seeds; ++seed) {
                Bench<Sizing, AckEachPeer> bench{chip, delay, seed};
                Result const               one = bench.run(load, 8s);
                std::string                each;
                std::size_t                all = 0;
                for(auto const octets : one.downloads) { all += octets; }
                for(auto const octets : one.downloads) {
                    char text[16]{};
                    std::snprintf(text,
                                  sizeof text,
                                  " %.2f",
                                  static_cast<double>(octets * one.downloads.size())
                                    / static_cast<double>(std::max<std::size_t>(all, 1)));
                    each += text;
                }
                std::printf(
                  "%-6s %-17s | %11.2f %6.2f %5.2f %9lld | %9.2f %6.2f %5.2f %9lld | %9lld | %6u "
                  "%8u %5u |%s%s\n",
                  chip.name,
                  named(load).c_str(),
                  one.down.megabits,
                  one.down.least,
                  one.down.most,
                  static_cast<long long>(one.down.still.count()),
                  one.up.megabits,
                  one.up.least,
                  one.up.most,
                  static_cast<long long>(one.up.still.count()),
                  static_cast<long long>(one.answer.count()),
                  one.frames,
                  one.refused,
                  one.held,
                  each.c_str(),
                  bench.finding() ? ("  " + *bench.finding()).c_str() : "");
                (void)std::fflush(stdout);
            }
        });
    }
}

// What one download alone moves at least, in Mbit/s: the turns are not paid for with it.
[[nodiscard]] double alone(Chip const& chip) {
    std::string_view const name{chip.name};
    return name == "w5500" ? 33.0 : name == "ch390" ? 28.0 : name == "tc6" ? 8.5 : 23.0;
}

// Four or eight at once, beside uploads or not: four fifths of an even share at least, never still for as long as a
// retransmission timer, and the answer to a small request among them within a tenth of a second.
void testEachHasItsPart() {
    constexpr std::array loads{
      Load{.downloads = 1},
      Load{.downloads = 4},
      Load{.downloads = 8},
      Load{.downloads = 4, .uploads = 4},
      Load{.downloads = 4, .requests = 1},
    };
    eachDevice([&]<typename Sizing>(Chip const& chip, std::chrono::microseconds delay) {
        for(auto const& load : loads) {
            Bench<Sizing, AckEachPeer> bench{chip, delay, 1};
            Result const               one = bench.run(load, 2s);
            char                       text[160]{};
            std::snprintf(text,
                          sizeof text,
                          "%s %s: %.1f Mbit/s, the least %.2f of an even share, still for %lld ms, "
                          "an answer in %lld ms",
                          chip.name,
                          named(load).c_str(),
                          one.down.megabits,
                          one.down.least,
                          static_cast<long long>(one.down.still.count()),
                          static_cast<long long>(one.answer.count()));
            check(one.down.least > 0.8 && one.down.still < 200ms && one.answer < 100ms
                    && (load.downloads != 1 || one.down.megabits > alone(chip)),
                  text);
        }
    });
}

}   // namespace

int main(int   argc,
         char* argv[]) {
    // Connections that open while the staging ring is full: a SYN-ACK is not sent, and its SYN comes again.
    UcLogShim::allow("tcp: SYN-ACK could not be sent (link backpressure)");
    std::span<char*> const arguments{argv, static_cast<std::size_t>(argc)};
    if(arguments.size() > 1 && std::string_view{arguments[1]} == "--table") {
        std::uint64_t seeds = 1;
        if(arguments.size() > 2) {
            std::string_view const text{arguments[2]};
            (void)std::from_chars(text.data(), text.data() + text.size(), seeds);
        }
        table(seeds,
              arguments.size() > 3 ? arguments[3] : "",
              arguments.size() > 4 ? arguments[4] : "");
        return 0;
    }
    std::printf("Downloads beside each other\n");
    testEachHasItsPart();
    std::printf("%d checks\n%s\n", checks, failures == 0 ? "all checks passed" : "FAILURES");
    return failures == 0 ? 0 : 1;
}

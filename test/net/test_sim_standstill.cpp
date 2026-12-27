// A connection that stands still. Beside the others' traffic each one is watched from its opening on: the time in which
// neither an octet of it reaches the receiver's application nor its state changes. Nothing is lost on these wires but
// what the device's own ring drops, so nothing explains a second without progress but a timer somebody waits out - and
// one that is waited out is a frame nobody sent, or one that was refused, or an acknowledgement nobody owed.
//
// Unlike test_sim_shared_ring.cpp's, these connections open one after another WHILE the earlier ones send, and half of
// them close and open again: a handshake beside full rings, not in front of empty ones.

#include "MemoryFrames.hpp"
#include "SimChips.hpp"
#include "SimTransfer.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <span>
#include <string>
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

// The uploads of all runs that closed and had arrived whole.
std::size_t wholeUploads = 0;

void check(bool               ok,
           std::string const& what) {
    ++checks;
    if(!ok) { ++failures; }
    std::printf("  %-100s %s\n", what.c_str(), ok ? "ok" : "FAILED");
}

constexpr std::uint16_t sinkPort   = echoPort;
constexpr std::uint16_t sourcePort = 9;
constexpr std::uint64_t sourceSeed = 1;

// What arrives is taken at once and compared.
template<typename Port>
class Sink {
public:
    explicit Sink(Port port) : port_{port} {}

    template<typename Tick>
    void service(Tick const& /* tick */) {
        port_.service([&](auto& connection) {
            std::size_t& at = positions_[connection.remotePort()];
            for(;;) {
                std::array<std::byte, 2048> chunk{};
                auto const                  got = connection.receive(std::span<std::byte>{chunk});
                if(got.empty()) { break; }
                for(auto const value : got) {
                    if(value != streamByte(0, at)) { exact = false; }
                    ++at;
                }
            }
        });
    }

    bool exact{true};

    // A new connection from a port that an earlier one had: its stream begins again.
    void forget(std::uint16_t from) { positions_.erase(from); }

    // The octets of the connection from this port.
    [[nodiscard]] std::size_t taken(std::uint16_t from) const {
        auto const at = positions_.find(from);
        return at == positions_.end() ? 0 : at->second;
    }

private:
    Port                                 port_;
    std::map<std::uint16_t, std::size_t> positions_{};
};

template<typename Port>
Sink(Port) -> Sink<Port>;

// Sends as fast as it is taken.
template<typename Port>
class Source {
public:
    explicit Source(Port port) : port_{port} {}

    template<typename Tick>
    void service(Tick const& /* tick */) {
        port_.service([&](auto& connection) {
            std::size_t& at = positions_[connection.remotePort()];
            for(;;) {
                std::array<std::byte, 1024> chunk{};
                auto const                  room = std::min(connection.sendSpace(), chunk.size());
                if(room == 0) { break; }
                for(std::size_t k = 0; k < room; ++k) { chunk[k] = streamByte(sourceSeed, at + k); }
                auto const taken = connection.send(std::span<std::byte const>{chunk}.first(room));
                at += taken;
                if(taken < room) { break; }
            }
        });
    }

    void forget(std::uint16_t from) { positions_.erase(from); }

private:
    Port                                 port_;
    std::map<std::uint16_t, std::size_t> positions_{};
};

template<typename Port>
Source(Port) -> Source<Port>;

struct Load {
    std::size_t               uploads{};
    std::size_t               downloads{};
    std::chrono::milliseconds apart{0};   // from one opening to the next
    bool halfClose{false};   // every second one closes after 100 000 octets and opens again
    std::chrono::microseconds delay{0};   // every frame's way across, each direction
};

struct Result {
    std::chrono::milliseconds longest{};   // the longest time a connection stood still
    std::string               who;         // ... which one, and in which state both ends were
    std::size_t               opened{};
    std::size_t               portsAgain{};   // ... from a port that an earlier one of the run had
    std::size_t               stoodStill{};   // how many times one did for a second or more
    std::uint32_t             ringDrops{};
    std::uint32_t             synAcksRefused{};
    std::size_t whole{};   // uploads that closed, and whose every octet had arrived then
    std::size_t cut{};     // ... whose had not
    double      megabits{};
    bool        exact{true};
    std::string finding;
};

template<typename ServerSizing>
[[nodiscard]] Result run(Chip const&               chip,
                         Load const&               load,
                         std::chrono::milliseconds lasting,
                         std::uint64_t             seed) {
    FineClock::reset();
    FineClock::advance(5s);
    Wire<FineClock, MemoryIo> wire{seed};
    using ClientStation = Station<ClientConfig<RoomyPeerSizing>, MemoryIo, FineClock>;
    using ServerStation
      = Station<ServerConfig<ServerSizing>, MemoryIo, FineClock, DeviceIo<FineClock, MemoryIo>>;
    auto client = std::make_unique<ClientStation>(wire, seed * 2 + 1);
    auto server = std::make_unique<ServerStation>(wire, seed * 2 + 2);

    DeviceSpec            spec = chip.bus;
    std::optional<Medium> medium;
    if(chip.segment) {
        medium.emplace(spec.lineByteTime, lineOverheadBytes);
        spec.medium = &*medium;
        wire.impair(client->port,
                    {.delay = load.delay, .jitter = 50us, .medium = &*medium, .mediumSide = 0});
        wire.impair(server->port, {.delay = load.delay, .jitter = 50us});
    } else {
        wire.impair(client->port, {.delay = load.delay, .jitter = 50us, .byteTime = megabits(100)});
        wire.impair(server->port, {.delay = load.delay, .jitter = 50us, .byteTime = megabits(100)});
    }
    Device<FineClock> bus{spec};
    int const         serverEnd = wire.stationEnd(server->port);
    DeviceIo<FineClock, MemoryIo>::attach(serverEnd, bus);

    struct Detach {
        int end;

        explicit Detach(int descriptor) : end{descriptor} {}

        Detach(Detach const&)            = delete;
        Detach& operator=(Detach const&) = delete;

        ~Detach() { DeviceIo<FineClock, MemoryIo>::detach(end); }
    } const detach{serverEnd};

    Sink         sink{server->node.tcp(sinkPort)};
    Source       source{server->node.tcp(sourcePort)};
    ServiceGroup serverGroup{server->node, sink, source};
    ServiceGroup clientGroup{client->node};

    // One pass of the server, once its bus is free, and a quarter of the wire's step of the clock.
    auto const pass = [&] {
        DeviceIo<FineClock, MemoryIo>::flush(serverEnd);
        if(bus.begin(FineClock::now())) {
            DeviceIo<FineClock, MemoryIo>::sendFirst(serverEnd,
                                                     server->eth(),
                                                     Kvasir::Linux::Direction::out);
            (void)serverGroup.poll();
            bus.passed(FineClock::now());
        }
        wire.pass(FineClock::now());
        FineClock::advance(25us);
    };

    auto const address = IpAddr{ServerConfig<ServerSizing>::ipConfig.ownIp};
    using Client       = typename ClientStation::Node::Client;

    struct Job {
        std::unique_ptr<Client> client;
        bool                    download{false};
        bool                    closes{false};
        bool                    open{false};
        std::uint16_t           port{0};
        std::size_t             sent{0};
        std::size_t             received{0};
        std::size_t seen{0};   // the octets, and below the state, it was last seen to change to
        TcpState    state{TcpState::closed};
        FineClock::time_point since{};
    };

    std::vector<Job> jobs(load.uploads + load.downloads);
    for(std::size_t i = 0; i < jobs.size(); ++i) {
        // No timer of the application's own: what stands still is to be seen standing.
        jobs[i].client = std::make_unique<Client>(client->node.tcpClient({.connectTimeout = 0ms}));
        jobs[i].download = i >= load.uploads;
        jobs[i].closes   = load.halfClose && i % 2 == 0;
    }
    {
        // The neighbours know each other before the first SYN: a port nobody listens on, refused.
        auto first = client->node.tcpClient({});
        (void)first.connect(address, 77);
        for(int k = 0; k < 400; ++k) {
            first.service(Tick<FineClock>{FineClock::now()});
            (void)clientGroup.poll();
            pass();
        }
    }

    Result                  result;
    std::size_t             moved = 0;
    std::set<std::uint16_t> ports;
    auto const              open = [&](Job& job) {
        (void)job.client->connect(address, job.download ? sourcePort : sinkPort);
        job.open     = true;
        job.port     = job.client->stream() ? job.client->stream().localPort() : std::uint16_t{0};
        job.sent     = 0;
        job.received = 0;
        job.seen     = 0;
        job.state    = TcpState::closed;
        job.since    = FineClock::now();
        if(job.port == 0) { return; }
        ++result.opened;
        if(!ports.insert(job.port).second) { ++result.portsAgain; }
        sink.forget(job.port);
        source.forget(job.port);
    };
    auto const stateIn = [](auto& station, std::uint16_t port, bool own) {
        for(auto const& c : station.stack().tcp.conns) {
            if(c.state != TcpState::closed && (own ? c.localPort : c.remotePort) == port) {
                return c.state;
            }
        }
        return TcpState::closed;
    };
    auto const stood = [&](std::size_t i) {
        Job const& job = jobs[i];
        auto const time
          = std::chrono::duration_cast<std::chrono::milliseconds>(FineClock::now() - job.since);
        if(time >= 1s) { ++result.stoodStill; }
        if(time <= result.longest) { return; }
        result.longest = time;
        result.who     = std::string{job.download ? "download " : "upload "} + std::to_string(i)
                       + " after " + std::to_string(job.seen) + " octets, client state "
                       + std::to_string(static_cast<int>(job.state)) + ", server state "
                       + std::to_string(static_cast<int>(stateIn(*server, job.port, false)));
    };
    auto const transfer = [&](Job& job) {
        constexpr std::size_t closeAfter = 100'000;
        auto&                 stream     = job.client->stream();
        if(!stream || job.client->state() != Client::State::established) { return; }
        while(!job.download) {
            std::array<std::byte, 1024> chunk{};
            auto const                  left
              = job.closes ? closeAfter - std::min(closeAfter, job.sent) : chunk.size();
            auto const room = std::min({stream.sendSpace(), chunk.size(), left});
            if(room == 0) { break; }
            for(std::size_t k = 0; k < room; ++k) { chunk[k] = streamByte(0, job.sent + k); }
            auto const taken = stream.send(std::span<std::byte const>{chunk}.first(room));
            job.sent += taken;
            if(taken < room) { break; }
        }
        while(job.download) {
            std::array<std::byte, 2048> chunk{};
            auto const                  got = stream.receive(std::span<std::byte>{chunk});
            if(got.empty()) { break; }
            for(auto const value : got) {
                if(value != streamByte(sourceSeed, job.received)) { result.exact = false; }
                ++job.received;
            }
        }
        if(job.closes && std::max(job.sent, job.received) >= closeAfter) { job.client->close(); }
    };

    auto const began = FineClock::now();
    while(FineClock::now() < began + lasting) {
        (void)clientGroup.poll();
        for(std::size_t i = 0; i < jobs.size(); ++i) {
            Job& job = jobs[i];
            if(!job.open) {
                if(FineClock::now() < began + load.apart * static_cast<int>(i)) { continue; }
                open(job);
            }
            job.client->service(Tick<FineClock>{FineClock::now()});
            transfer(job);
        }
        pass();
        for(std::size_t i = 0; i < jobs.size(); ++i) {
            Job& job = jobs[i];
            if(!job.open) { continue; }
            auto const state  = stateIn(*client, job.port, true);
            auto const octets = job.download ? job.received : sink.taken(job.port);
            bool const over   = state == TcpState::closed || state == TcpState::timeWait;
            if(octets == job.seen && state == job.state && !over) { continue; }
            stood(i);
            moved += octets - job.seen;
            job.seen  = octets;
            job.state = state;
            job.since = FineClock::now();
            // Our FIN acknowledged, and so all before it: the application has it all, no octet missing, none twice.
            if(state == TcpState::timeWait && !job.download) {
                ++(octets == job.sent ? result.whole : result.cut);
            }
            // Closed, or refused a place in the client's own table: again.
            if(over) { open(job); }
        }
    }
    for(std::size_t i = 0; i < jobs.size(); ++i) { stood(i); }

    result.megabits
      = static_cast<double>(moved) * 8e-6 / std::chrono::duration<double>(lasting).count();
    result.ringDrops      = bus.ringDrops();
    result.synAcksRefused = server->stats().tcpSynAckDropped;
    result.exact          = result.exact && sink.exact;
    if(auto const& found = client->wireFinding()) { result.finding = " client: " + *found; }
    if(auto const& found = server->wireFinding()) { result.finding += " server: " + *found; }
    return result;
}

template<typename ServerSizing>
void nobodyStandsStill(Chip const&               chip,
                       Load const&               load,
                       std::chrono::milliseconds lasting,
                       std::uint64_t             seeds) {
    for(std::uint64_t seed = 1; seed <= seeds; ++seed) {
        Result const      result = run<ServerSizing>(chip, load, lasting, seed);
        std::string const label  = std::string{chip.name} + ", " + std::to_string(load.uploads)
                                 + " up " + std::to_string(load.downloads) + " down, "
                                 + std::to_string(load.apart.count()) + " ms apart"
                                 + (load.halfClose ? ", half closing" : "") + ", seed "
                                 + std::to_string(seed) + ": ";
        check(result.exact && result.finding.empty(),
              label + "every byte in order" + result.finding);
        check(result.cut == 0,
              label + "every closed upload arrived whole (" + std::to_string(result.whole) + ", "
                + std::to_string(result.cut) + " not)");
        wholeUploads += result.whole;
        check(result.opened >= load.uploads + load.downloads
                && (!load.halfClose || result.opened > load.uploads + load.downloads),
              label + "every one opened (" + std::to_string(result.opened) + ", "
                + std::to_string(result.portsAgain) + " from a port used before)");
        check(result.longest < 1s,
              label + "nobody stands still for a second (longest "
                + std::to_string(result.longest.count()) + " ms, " + result.who + "; "
                + std::to_string(result.stoodStill) + " times; ring drops "
                + std::to_string(result.ringDrops) + ", SYN-ACKs refused "
                + std::to_string(result.synAcksRefused) + ", " + std::to_string(result.megabits)
                + " Mbit/s)");
    }
}

}   // namespace

int main() {
    UcLogShim::allow("tcp: SYN-ACK could not be sent (link backpressure)");
    UcLogShim::allow("tcp: connection pool full");

    // The radio's staging ring was full of the running uploads' acknowledgements when the next one opened: a SYN-ACK
    // refused there waited for its timer, a second and then two more, and was refused again. This load does not get
    // there any more, not even with a frame for every acknowledgement (Tcp::takeOlderAcksPlace left out): it watches
    // for the standstill, whatever brings it. That a refused SYN-ACK is owed is test_tcp_ack_staging's to notice.
    std::printf("uploads opened into running uploads\n");
    nobodyStandsStill<RadioSizing<16, 4>>(radio,
                                          {.uploads = 15, .apart = 20ms, .delay = 2ms},
                                          6s,
                                          2);

    std::printf("eight and sixteen connections, half of them closing and opening again\n");
    for(std::size_t const each : {std::size_t{4}, std::size_t{8}}) {
        Load const load{.uploads = each, .downloads = each, .apart = 5ms, .halfClose = true};
        nobodyStandsStill<ChipSizing<16384, 2, true>>(w5500, load, 4s, 2);
        nobodyStandsStill<ChipSizing<13312, 8, true>>(ch390, load, 4s, 2);
        nobodyStandsStill<T1sSizing<2 * 1448>>(tc6, load, 4s, 2);
    }
    // Few or none of them on the T1S segment, whose uploads are the slowest beside its downloads.
    check(wholeUploads > 100,
          "uploads that closed: " + std::to_string(wholeUploads)
            + ", enough for the check of them");
    std::printf("%d checks\n%s\n", checks, failures == 0 ? "all checks passed" : "FAILURES");
    return failures == 0 ? 0 : 1;
}

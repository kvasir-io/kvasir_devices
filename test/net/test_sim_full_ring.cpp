// A device that floods datagrams, on the chips of SimChips.hpp: do the two neighbours stay known?
//
// A source that sends whenever it may keeps the driver's staging ring full: every pass of the application puts back
// what the pass before has sent. In front of it the device asks its neighbour whether it is there (RFC 4861 section
// 7.3) and answers the neighbour's own question, and none of these frames may be taken for sent when the ring refused
// it: the device gave up a neighbour that sent it thousands of frames a second, and the neighbour the device. Nor may
// a refusal keep a neighbour that has moved: every datagram went to its old hardware address for as long as the ring
// was full.
//
// The device sends datagrams of 1024 octets as fast as they are taken; the peer sends such ones at a rate, which the
// device echoes; a TCP connection sends a request of 64 octets every 20 ms. Both ends take a neighbour for reachable
// for one second instead of 30 (Traits::neighborReachableTime), so that a run of twelve sees the probes a board sees in
// minutes.
//
// The W5500 and the CH390 read or send, not both at once, and their drivers send first: the source left them no turn
// to read, the chip dropped the neighbour's answers with everything else, and the device gave up a neighbour that was
// there - and with the times of a board took the link for silent and restarted the chip (LinkSilence.hpp).
//
//   test_sim_full_ring                    the checks
//   test_sim_full_ring --table [CHIP]     every chip and reserve: the echo alone at 20 Mbit/s, the source beside an
//                                         echo of 2, both with the request and without: what came, the longest pause,
//                                         what the two caches did
//   test_sim_full_ring --board [CHIP]     the source for 90 s beside an echo of 2 and the request, with a board's times
//                                         (a neighbour reachable for 30 s, 5 s before the first probe), with the
//                                         drivers' receive turn and without: when nothing came back, what was read
//   test_sim_full_ring --turns [CHIP]     a receive turn every 20, 10 and 5 ms: what the source loses
//   test_sim_full_ring --longest [CHIP]   the longest wait for an answer beside the source and an echo of 20, 20 seeds

#include "MemoryFrames.hpp"
#include "SimChips.hpp"
#include "SimTransfer.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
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
    std::printf("  %-118s %s\n", what.c_str(), ok ? "ok" : "FAILED");
}

// `Sizing`, its neighbours to be confirmed again after a second, and a socket more for the source.
template<typename Sizing>
struct Brief : Sizing {
    static constexpr UdpSizing                 udp{.sockets     = Sizing::udp.sockets + 1,
                                                   .rxDatagrams = Sizing::udp.rxDatagrams};
    static constexpr std::chrono::milliseconds neighborReachableTime{1000};
    static constexpr std::chrono::milliseconds neighborDelayFirstProbe{500};
};

// A board's times, and the socket more.
template<typename Sizing>
struct AsOnABoard : Sizing {
    static constexpr UdpSizing udp{.sockets     = Sizing::udp.sockets + 1,
                                   .rxDatagrams = Sizing::udp.rxDatagrams};
};

constexpr std::size_t datagramSize = 1024;
constexpr std::size_t requestSize  = 64;

constexpr std::size_t burstDatagramSize = 9;
// In a frame of 60 octets, the shortest there is without its check sequence (RFC 894: 46 octets of data).
constexpr std::size_t smallDatagramSize = 46 - 20 - 8;

// The device's bus: how much a pass reads is its budgets' doing alone, not a bound of the link on frames.
struct BusIo : DeviceIo<FineClock, MemoryIo> {
    static constexpr int receiveBatchFrames = 1024;
};

// Every datagram goes back in the packet it came in.
template<typename Port>
class UdpEcho {
public:
    explicit UdpEcho(Port port) : port_{std::move(port)} {}

    template<typename Tick>
    void service(Tick const& /* tick */) {
        port_.answer(
          [&](auto& datagram) { (void)port_->reply(datagram, std::move(datagram.pkt)); });
    }

private:
    Port port_;
};

constexpr std::uint16_t peersPort  = 5000;
constexpr std::uint16_t sourcePort = 19;

// Datagrams to the peer for as long as they are taken, a ring full of them in a pass; what comes to its port is taken
// and dropped.
template<typename Port>
class UdpSource {
public:
    explicit UdpSource(Port port) : port_{std::move(port)} {}

    bool on{false};

    template<typename Tick>
    void service(Tick const& /* tick */) {
        if(!on || !port_.open()) { return; }
        while(port_->receive()) {}
        std::array<std::byte, datagramSize> const datagram{};
        UdpEndpoint const peer{IpAddr{ClientConfig<BaseNetTraits>::ipConfig.ownIp}, peersPort};
        // A bound beside "taken": one that waits for the neighbour's address is taken as well.
        for(int i = 0; i < burst && ok(port_->sendTo(peer, std::span{datagram})); ++i) {}
    }

private:
    static constexpr int burst = 24;

    Port port_;
};

constexpr std::uint16_t unreadPort   = 4000;
constexpr std::uint16_t uploadPort   = 4011;
constexpr std::uint16_t downloadPort = 4012;

// What comes is counted and thrown away.
template<typename Port>
class TcpSink {
public:
    explicit TcpSink(Port port) : port_{port} {}

    std::size_t taken{};

    template<typename Tick>
    void service(Tick const& /* tick */) {
        port_.service([&](auto& connection) {
            std::array<std::byte, 1448> octets{};
            while(auto const got = connection.receive(std::span<std::byte>{octets}).size()) {
                taken += got;
            }
        });
    }

private:
    Port port_;
};

// Octets for as long as they are taken.
template<typename Port>
class TcpSource {
public:
    explicit TcpSource(Port port) : port_{port} {}

    template<typename Tick>
    void service(Tick const& /* tick */) {
        port_.service([&](auto& connection) {
            std::array<std::byte, 1448> const octets{};
            while(connection.sendSpace() >= octets.size()) {
                (void)connection.send(std::span<std::byte const>{octets});
            }
        });
    }

private:
    Port port_;
};

struct Load {
    unsigned megabits{};   // of datagrams from the peer, echoed
    bool     source{};     // and the device's own
    bool     request{};
    unsigned
         smallPerSecond{};   // datagrams of the peer's in the shortest frames instead of `megabits`
    bool unread{};           // as many again to a port whose application reads nothing
    bool toTheSource{};      // they go to the port of the source, which answers none
    bool streams{};    // and two connections, one that sends to the device and one it sends on
    bool download{};   // or the second of them alone
};

struct Result {
    double                    megabits{};   // of datagrams that came to the peer
    std::chrono::milliseconds pause{};      // the longest time no datagram did
    std::chrono::milliseconds answer{};     // the longest time the request waited
    std::size_t   answers{};   // the requests answered: none on a connection that never opened
    std::uint32_t probes{};
    std::uint32_t lost{};                      // neighbours the device gave up
    std::uint32_t answersLost{};               // its answers the ring did not take
    std::uint32_t lostByPeer{};                // devices the peer gave up
    std::uint32_t echoesRefused{};             // datagrams the ring did not take
    std::uint32_t read{};                      // frames the driver read out of the chip
    std::uint32_t dropped{};                   // frames the chip had no room for
    std::uint32_t restarts{};                  // of the chip, on a silent link's verdict
    std::size_t   asked{};                     // the peer's datagrams
    std::size_t   echoes{};                    // of them that came back
    std::chrono::milliseconds echoPause{};     // the longest time none did
    double                    upload{};        // Mbit/s of the connection that sends to the device
    std::chrono::milliseconds uploadPause{};   // ... the longest time nothing came of it
    double                    download{};
};

template<typename Sizing,
         template<typename> typename Times = Brief,
         typename LinkIo                   = DeviceIo<FineClock, MemoryIo>>
class Bench {
public:
    using ClientStation = Station<ClientConfig<Times<RoomyPeerSizing>>, MemoryIo, FineClock>;
    using ServerStation = Station<ServerConfig<Times<Sizing>>, MemoryIo, FineClock, LinkIo>;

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
      , bringUp_{chip.bringUp}
      , bus_{on(chip)} {
        DeviceIo<FineClock, MemoryIo>::attach(serverEnd_, bus_);
        // While the device's pass is on the bus its peer sends on, and the wire carries (Device::meanwhile).
        bus_.meanwhile([this](FineClock::time_point until) {
            while(FineClock::now() < until) {
                DeviceIo<FineClock, MemoryIo>::flush(serverEnd_);
                FineClock::advance(std::min<FineClock::duration>(25us, until - FineClock::now()));
                wire_.pass(FineClock::now());
                (void)clientGroup_.poll();
                sendAndCount();
            }
        });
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

    // The load for a second and a half, then what it does in `lasting`.
    Result run(Load                      load,
               std::chrono::milliseconds lasting) {
        every_ = std::chrono::nanoseconds{
          load.smallPerSecond != 0 ? 1'000'000'000U / load.smallPerSecond
          : load.megabits == 0     ? 0
                                   : datagramSize * 8 * 1000 / load.megabits};
        octets_       = load.smallPerSecond != 0 ? smallDatagramSize : datagramSize;
        udpSource_.on = load.source;
        unread_       = load.unread;
        to_           = load.toTheSource ? sourcePort : echoPort;
        if(unread_) { check(unreadPort_.open(), "the port nobody reads is open"); }
        if(load.request) { (void)request_.connect(server, echoPort); }
        if(load.streams) { (void)upload_.connect(server, uploadPort); }
        if(load.streams || load.download) { (void)download_.connect(server, downloadPort); }
        nextRequest_ = FineClock::now() + 20ms;
        passFor(1500ms);
        auto const device  = server_->stats();
        auto const peer    = client_->stats();
        auto const read    = bus_.framesRead();
        auto const dropped = bus_.ringDrops();
        came_              = 0;
        cameAt_            = FineClock::now();
        pause_             = {};
        answer_            = {};
        answers_           = 0;
        echoes_            = 0;
        sent_              = 0;
        echoAt_            = FineClock::now();
        echoPause_         = {};
        tcpSink_.taken     = 0;
        uploaded_          = 0;
        uploadedAt_        = FineClock::now();
        uploadPause_       = {};
        downloaded_        = 0;
        passFor(lasting);
        auto const& now  = server_->stats();
        auto const  rate = [&](std::size_t octets) {
            return static_cast<double>(octets) * 8e-6
                 / std::chrono::duration<double>(lasting).count();
        };
        return {.megabits = static_cast<double>(came_ * datagramSize) * 8e-6
                          / std::chrono::duration<double>(lasting).count(),
                .pause    = whole(std::max(pause_, FineClock::now() - cameAt_)),
                .answer  = whole(std::max(answer_, owed_ != 0 ? FineClock::now() - askedAt_ : 0us)),
                .answers = answers_,
                .probes  = now.neighborProbesSent - device.neighborProbesSent,
                .lost    = now.neighborUnreachable - device.neighborUnreachable,
                .answersLost   = now.neighborAnswersRefused - device.neighborAnswersRefused,
                .lostByPeer    = client_->stats().neighborUnreachable - peer.neighborUnreachable,
                .echoesRefused = now.udpSendRefused - device.udpSendRefused,
                .read          = bus_.framesRead() - read,
                .dropped       = bus_.ringDrops() - dropped,
                .restarts      = now.linkSilentRestarts - device.linkSilentRestarts,
                .asked         = sent_,
                .echoes        = echoes_,
                .echoPause     = whole(std::max(echoPause_, FineClock::now() - echoAt_)),
                .upload        = rate(uploaded_),
                .uploadPause   = whole(std::max(uploadPause_, FineClock::now() - uploadedAt_)),
                .download      = rate(downloaded_)};
    }

    // `bursts` of `size` datagrams at once, echoed: how many were sent, and how many came back.
    struct Burst {
        std::size_t   asked{};
        std::size_t   came{};
        std::uint32_t refused{};
    };

    Burst burst(unsigned size,
                int      bursts) {
        burst_ = 1;   // both ends learn the other's hardware address
        passFor(500ms);
        burst_ = 0;
        passFor(200ms);
        came_  = 0;
        asked_ = 0;
        burst_ = size;
        passFor(200ms * bursts - 100ms);
        burst_ = 0;
        passFor(200ms);
        return {asked_, came_, server_->stats().udpSendRefused};
    }

    // The device's source alone, to a peer that says nothing and after three seconds has another hardware address
    // (another machine at its IP address): how long until a datagram comes to it there, if one does within `atMost`.
    std::optional<std::chrono::milliseconds> silentMove(std::chrono::seconds atMost) {
        udpSource_.on = true;
        passFor(3s);
        client_->stack().host.mac = Kvasir::Net::MacAddress{"02:00:00:00:00:77"};
        came_                     = 0;
        auto const moved          = FineClock::now();
        while(FineClock::now() - moved < atMost) {
            passFor(1ms);
            if(came_ != 0) { return whole(FineClock::now() - moved); }
        }
        return std::nullopt;
    }

    [[nodiscard]] std::chrono::nanoseconds longestPass() const { return bus_.longestPass(); }

    [[nodiscard]] std::optional<std::string> finding() const {
        if(auto const& found = client_->wireFinding()) { return "peer: " + *found; }
        if(auto const& found = server_->wireFinding()) { return "device: " + *found; }
        return std::nullopt;
    }

private:
    static constexpr IpAddr server{ServerConfig<Sizing>::ipConfig.ownIp};

    [[nodiscard]] static std::chrono::milliseconds whole(std::chrono::microseconds time) {
        return std::chrono::duration_cast<std::chrono::milliseconds>(time);
    }

    [[nodiscard]] DeviceSpec on(Chip const& chip) {
        DeviceSpec spec = chip.bus;
        if(chip.segment) { spec.medium = &medium_; }
        return spec;
    }

    // The peer's ends of the two connections, and how far the device's has come.
    void stream() {
        upload_.service(Tick<FineClock>{FineClock::now()});
        download_.service(Tick<FineClock>{FineClock::now()});
        std::array<std::byte, 1448> octets{};
        if(upload_.stream()) {
            while(upload_.stream().sendSpace() >= octets.size()) {
                (void)upload_.stream().send(std::span<std::byte const>{octets});
            }
        }
        if(download_.stream()) {
            while(auto const got = download_.stream().receive(std::span<std::byte>{octets}).size())
            {
                downloaded_ += got;
            }
        }
        if(tcpSink_.taken != uploaded_) {
            uploaded_    = tcpSink_.taken;
            uploadPause_ = std::max(uploadPause_, FineClock::now() - uploadedAt_);
            uploadedAt_  = FineClock::now();
        }
    }

    void sendAndCount() {
        if(!flood_.open()) { return; }
        for(; every_ != 0ns && sentFor_ <= FineClock::now(); sentFor_ += every_) {
            std::array<std::byte, datagramSize> const datagram{};
            auto const                                payload = std::span{datagram}.first(octets_);
            if(ok(flood_->sendTo(UdpEndpoint{server, to_}, payload))) { ++sent_; }
            if(unread_) { (void)flood_->sendTo(UdpEndpoint{server, unreadPort}, payload); }
        }
        if(burst_ != 0 && FineClock::now() >= nextBurst_) {
            nextBurst_ = FineClock::now() + 200ms;
            for(unsigned i = 0; i < burst_; ++i) {
                std::array<std::byte, burstDatagramSize> const datagram{};
                if(ok(flood_->sendTo(UdpEndpoint{server, echoPort}, std::span{datagram}))) {
                    ++asked_;
                }
            }
        }
        flood_.service([&](auto& datagram) {
            if(datagram.from.port == echoPort) {
                ++echoes_;
                echoPause_ = std::max(echoPause_, FineClock::now() - echoAt_);
                echoAt_    = FineClock::now();
            }
            ++came_;
            pause_  = std::max(pause_, FineClock::now() - cameAt_);
            cameAt_ = FineClock::now();
        });
        stream();
        request_.service(Tick<FineClock>{FineClock::now()});
        auto& stream = request_.stream();
        if(!stream) { return; }
        std::array<std::byte, requestSize> octets{};
        while(auto const got = stream.receive(std::span<std::byte>{octets}).size()) {
            owed_ -= std::min(owed_, got);
            if(owed_ == 0) {
                ++answers_;
                answer_ = std::max(answer_, FineClock::now() - askedAt_);
            }
        }
        if(owed_ == 0 && FineClock::now() >= nextRequest_ && stream.sendSpace() >= requestSize) {
            owed_        = stream.send(std::span<std::byte const>{octets});
            askedAt_     = FineClock::now();
            nextRequest_ = askedAt_ + 20ms;
        }
    }

    // What a driver does with a silent link's verdict, which this link only takes note of.
    void restartIfSilent() {
        if(server_->stats().linkSilentRestarts == restarts_) { return; }
        restarts_ = server_->stats().linkSilentRestarts;
        while(server_->eth().txStage.front() != nullptr) { server_->eth().txStage.pop(); }
        bus_.restart(FineClock::now() + bringUp_);
    }

    void passFor(std::chrono::microseconds lasting) {
        auto const end = FineClock::now() + lasting;
        while(FineClock::now() < end) {
            (void)clientGroup_.poll();
            sendAndCount();
            DeviceIo<FineClock, MemoryIo>::flush(serverEnd_);
            if(bus_.begin(FineClock::now())) {
                DeviceIo<FineClock, MemoryIo>::sendFirst(serverEnd_,
                                                         server_->eth(),
                                                         Kvasir::Linux::Direction::out);
                (void)serverGroup_.poll();
                bus_.passed(FineClock::now());
                restartIfSilent();
            }
            wire_.pass(FineClock::now());
            FineClock::advance(25us);
        }
    }

    Wire<FineClock, MemoryIo>                 wire_;
    std::unique_ptr<ClientStation>            client_;
    std::unique_ptr<ServerStation>            server_;
    int                                       serverEnd_;
    Medium                                    medium_;
    std::chrono::milliseconds                 bringUp_;
    Device<FineClock>                         bus_;
    UdpEcho<decltype(server_->node.udp(0))>   udpEcho_{server_->node.udp(echoPort)};
    Echo<decltype(server_->node.tcp(0))>      tcpEcho_{server_->node.tcp(echoPort)};
    TcpSink<decltype(server_->node.tcp(0))>   tcpSink_{server_->node.tcp(uploadPort)};
    TcpSource<decltype(server_->node.tcp(0))> tcpSource_{server_->node.tcp(downloadPort)};
    UdpSource<decltype(server_->node.udp(0))> udpSource_{server_->node.udp(sourcePort)};
    ServiceGroup<typename ServerStation::Node,
                 decltype(udpEcho_),
                 decltype(udpSource_),
                 decltype(tcpEcho_),
                 decltype(tcpSink_),
                 decltype(tcpSource_)>
      serverGroup_{server_->node, udpEcho_, udpSource_, tcpEcho_, tcpSink_, tcpSource_};
    ServiceGroup<typename ClientStation::Node> clientGroup_{client_->node};
    decltype(server_->node.udp(0))             unreadPort_{server_->node.udp(unreadPort)};
    decltype(client_->node.udp(0))             flood_{client_->node.udp(peersPort)};
    typename ClientStation::Node::Client       request_{client_->node.tcpClient({})};
    typename ClientStation::Node::Client       upload_{client_->node.tcpClient({})};
    typename ClientStation::Node::Client       download_{client_->node.tcpClient({})};

    std::chrono::nanoseconds every_{};   // 0: nothing from the peer
    std::chrono::time_point<FineClock, std::chrono::nanoseconds> sentFor_{FineClock::now()};
    unsigned                                                     burst_{};
    std::size_t                                                  octets_{datagramSize};
    std::size_t                                                  asked_{};
    std::size_t                                                  sent_{};
    bool                                                         unread_{};
    std::uint16_t                                                to_{echoPort};
    FineClock::time_point                                        nextBurst_{};
    std::size_t                                                  came_{};
    FineClock::time_point                                        cameAt_{};
    std::chrono::microseconds                                    pause_{};
    std::size_t                                                  echoes_{};
    FineClock::time_point                                        echoAt_{};
    std::chrono::microseconds                                    echoPause_{};
    std::uint32_t                                                restarts_{};
    std::size_t                                                  owed_{};
    FineClock::time_point                                        askedAt_{};
    FineClock::time_point                                        nextRequest_{};
    std::chrono::microseconds                                    answer_{};
    std::size_t                                                  answers_{};
    std::size_t                                                  uploaded_{};
    FineClock::time_point                                        uploadedAt_{};
    std::chrono::microseconds                                    uploadPause_{};
    std::size_t                                                  downloaded_{};
};

[[nodiscard]] std::string named(Load const& load) {
    return std::string{load.source ? "source+" : ""} + "echo " + std::to_string(load.megabits)
         + (load.request ? "+request" : "");
}

void table(std::string_view onlyChip) {
    std::printf(
      "chip    reserve  load                | Mbit/s  pause ms  answer ms | probes  neighbour lost "
      " "
      "answers lost  device lost | datagrams refused\n");
    auto const rows = [&]<typename Sizing>(Chip const& chip, std::chrono::microseconds delay) {
        if(!std::string_view{chip.name}.starts_with(onlyChip)) { return; }
        for(Load const load :
            {
              Load{.megabits = 20},
              Load{.megabits = 20, .request = true},
              Load{.megabits = 2, .source = true},
              Load{.megabits = 2, .source = true, .request = true}
        })
        {
            Bench<Sizing> bench{chip, delay, 1};
            Result const  one = bench.run(load, 12s);
            std::printf("%-6s %8zu  %-19s | %6.2f %9lld %10lld | %6u %15u %13u %12u | %17u%s\n",
                        chip.name,
                        Sizing::services.txStagingReserve,
                        named(load).c_str(),
                        one.megabits,
                        static_cast<long long>(one.pause.count()),
                        static_cast<long long>(one.answer.count()),
                        one.probes,
                        one.lost,
                        one.answersLost,
                        one.lostByPeer,
                        one.echoesRefused,
                        bench.finding() ? ("  " + *bench.finding()).c_str() : "");
            (void)std::fflush(stdout);
        }
    };
    rows.operator()<RadioSizing<16, 4>>(radio, 2000us);
    rows.operator()<RadioSizing<16, 0>>(radio, 2000us);
    rows.operator()<ChipSizing<16384, 2, true>>(w5500, 0us);
    rows.operator()<ChipSizing<13312, 8, true>>(ch390, 0us);
    rows.operator()<T1sSizing<2 * 1448>>(tc6, 0us);
}

// The chip without its driver's receive turn: sending first, always.
[[nodiscard]] Chip withoutReceiveTurn(Chip chip) {
    chip.bus.receiveEvery = {};
    return chip;
}

void boardTable(std::string_view onlyChip) {
    auto const row = [&]<typename Sizing>(Chip const& chip) {
        if(!std::string_view{chip.name}.starts_with(onlyChip)) { return; }
        Bench<Sizing, AsOnABoard> bench{chip, 0us, 1};
        Result const one = bench.run({.megabits = 2, .source = true, .request = true}, 90s);
        std::printf(
          "%-6s receive turn %-5s | %6.2f Mbit/s to the peer, longest pause %5lld ms | %6zu "
          "echoes, longest without "
          "%6lld ms | %5zu requests answered, longest %6lld ms | read %6u, dropped %6u | probes "
          "%2u, given up %u, chip "
          "restarts %u%s%s\n",
          chip.name,
          chip.bus.receiveEvery == 0ns ? "none" : "20 ms",
          one.megabits,
          static_cast<long long>(one.pause.count()),
          one.echoes,
          static_cast<long long>(one.echoPause.count()),
          one.answers,
          static_cast<long long>(one.answer.count()),
          one.read,
          one.dropped,
          one.probes,
          one.lost,
          one.restarts,
          bench.finding() ? " | " : "",
          bench.finding().value_or("").c_str());
        (void)std::fflush(stdout);
    };
    row.operator()<ChipSizing<16384, 2, true>>(withoutReceiveTurn(w5500));
    row.operator()<ChipSizing<16384, 2, true>>(w5500);
    row.operator()<ChipSizing<13312, 8, true>>(withoutReceiveTurn(ch390));
    row.operator()<ChipSizing<13312, 8, true>>(ch390);
}

// What the interval between two receive turns costs the source and what it gives the others.
void turnTable(std::string_view onlyChip) {
    auto const rows = [&]<typename Sizing>(Chip const& chip) {
        if(!std::string_view{chip.name}.starts_with(onlyChip)) { return; }
        for(Load const load :
            {
              Load{.megabits = 0, .source = true},
              Load{.megabits = 2, .source = true, .request = true},
              Load{.megabits = 20, .source = true, .request = true}
        })
        {
            for(auto const every : {20ms, 10ms, 5ms}) {
                Chip other{chip};
                other.bus.receiveEvery = every;
                Bench<Sizing>  bench{other, 0us, 1};
                constexpr auto lasting = 12s;
                Result const   one     = bench.run(load, lasting);
                double const   echoed  = static_cast<double>(one.echoes * datagramSize * 8) / 1e6
                                       / static_cast<double>(lasting.count());
                std::printf(
                  "%-6s every %2lld ms, %-22s | source %6.2f Mbit/s, echoes %6.2f | dropped %6u of "
                  "%6u | "
                  "%5zu answers, longest %5lld ms\n",
                  chip.name,
                  static_cast<long long>(every.count()),
                  named(load).c_str(),
                  one.megabits - echoed,
                  echoed,
                  one.dropped,
                  one.dropped + one.read,
                  one.answers,
                  static_cast<long long>(one.answer.count()));
                (void)std::fflush(stdout);
            }
        }
    };
    rows.operator()<ChipSizing<16384, 2, true>>(w5500);
    rows.operator()<ChipSizing<13312, 8, true>>(ch390);
}

// The longest wait for an answer beside the source and more than the ring takes, 20 seeds each.
void longestTable(std::string_view onlyChip) {
    auto const rows = [&]<typename Sizing>(Chip const& chip) {
        if(!std::string_view{chip.name}.starts_with(onlyChip)) { return; }
        for(auto const every : {20ms, 10ms}) {
            Chip other{chip};
            other.bus.receiveEvery = every;
            std::vector<long long> longest;
            for(std::uint64_t seed = 1; seed <= 20; ++seed) {
                Bench<Sizing> bench{other, 0us, seed};
                Result const  one
                  = bench.run({.megabits = 20, .source = true, .request = true}, 12s);
                longest.push_back(static_cast<long long>(one.answer.count()));
            }
            std::printf("%-6s every %2lld ms, longest request of each seed:",
                        chip.name,
                        static_cast<long long>(every.count()));
            for(long long const one : longest) { std::printf(" %lld", one); }
            std::ranges::sort(longest);
            std::printf(" | the 10th %lld, the 19th %lld, the last %lld ms\n",
                        longest[9],
                        longest[18],
                        longest[19]);
            (void)std::fflush(stdout);
        }
    };
    rows.operator()<ChipSizing<16384, 2, true>>(w5500);
    rows.operator()<ChipSizing<13312, 8, true>>(ch390);
}

// A chip that reads or sends: the source leaves its driver the receive turn (DeviceSpec::receiveEvery), and beside it
// the peer's 2 Mbit/s are read whole, its questions and requests answered.
template<typename Sizing,
         template<typename> typename Times = Brief>
void testTheSourceLeavesATurnToRead(Chip const&               chip,
                                    std::chrono::milliseconds lasting) {
    Bench<Sizing, Times> bench{chip, 0us, 1};
    Result const         one = bench.run({.megabits = 2, .source = true, .request = true}, lasting);
    std::string const    name = std::string{chip.name} + ", source+echo 2+request for "
                              + std::to_string(lasting.count()) + " ms: ";
    check(one.echoesRefused > 0,
          name + "the ring is full, " + std::to_string(one.echoesRefused) + " datagrams refused");
    check(one.lost == 0 && one.lostByPeer == 0,
          name + "neither neighbour is given up (" + std::to_string(one.lost) + ", "
            + std::to_string(one.lostByPeer) + ")");
    check(one.restarts == 0,
          name + "the chip is restarted " + std::to_string(one.restarts) + " times");
    check(one.dropped == 0,
          name + std::to_string(one.read) + " frames read, " + std::to_string(one.dropped)
            + " dropped by the chip");
    check(one.echoPause < 200ms,
          name + "the longest time without an echo " + std::to_string(one.echoPause.count())
            + " ms");
    check(one.answers >= static_cast<std::size_t>(lasting / 50ms),
          name + std::to_string(one.answers) + " requests answered");
    check(one.answer < 200ms,
          name + "the longest wait for an answer " + std::to_string(one.answer.count()) + " ms");
    check(!bench.finding(), name + bench.finding().value_or("every frame well formed"));
}

// Nothing but datagrams, in the shortest frames, five times as many as batches of eight would read: a chip's ring full
// of them has no room for the neighbour's answer either, and no connection confirms the neighbour. `lasting` past the
// neighbour's end with a board's times (38 s).
template<typename Sizing>
void testSmallDatagramsLeaveRoomForTheNeighbour(Chip const&               chip,
                                                std::chrono::milliseconds lasting) {
    Bench<Sizing, AsOnABoard, BusIo> bench{chip, 0us, 1};
    Result const      one  = bench.run({.source = true, .smallPerSecond = 2000}, lasting);
    std::string const name = std::string{chip.name} + ", source+2000 small datagrams a second: ";
    check(one.probes != 0 && one.lost == 0 && one.lostByPeer == 0,
          name + std::to_string(one.probes) + " probes, neither neighbour is given up ("
            + std::to_string(one.lost) + ", " + std::to_string(one.lostByPeer) + ")");
    check(one.restarts == 0,
          name + "the chip is restarted " + std::to_string(one.restarts) + " times");
    check(one.dropped == 0,
          name + std::to_string(one.read) + " frames read, " + std::to_string(one.dropped)
            + " dropped by the chip");
    check(one.echoes * 100 >= one.asked * 99,
          name + std::to_string(one.echoes) + " of " + std::to_string(one.asked) + " come back");
    auto const pass = std::chrono::duration_cast<std::chrono::microseconds>(bench.longestPass());
    check(pass < 3ms, name + "the longest pass " + std::to_string(pass.count()) + " us");
    check(!bench.finding(), name + bench.finding().value_or("every frame well formed"));
}

// As many again go to a port whose application reads nothing: neither the source nor the echoes stop for it.
template<typename Sizing>
void testAPortNobodyReadsCostsTheOthersLittle(Chip const&               chip,
                                              std::chrono::milliseconds lasting) {
    std::string const name = std::string{chip.name} + ", source+2000 small datagrams a second";
    auto const        with = [&](bool unread) {
        Bench<Sizing, AsOnABoard, BusIo> bench{chip, 0us, 1};
        return bench.run({.source = true, .smallPerSecond = 2000, .unread = unread}, lasting);
    };
    auto const alone  = with(false);
    auto const beside = with(true);
    check(beside.echoes * 100 >= beside.asked * 99,
          name + " and a port nobody reads: " + std::to_string(beside.echoes) + " of "
            + std::to_string(beside.asked) + " come back");
    check(beside.megabits >= alone.megabits * 0.75,
          name + " and a port nobody reads: " + std::to_string(beside.megabits) + " Mbit/s, "
            + std::to_string(alone.megabits) + " without it");
}

// More small datagrams than the device can answer, and two connections, no source: what waits in the chip must leave a
// full frame its room, or the connection that sends to the device stands still while the echoes go on.
template<typename Sizing>
void testAnUploadGoesOnBesideAFlood(Chip const&               chip,
                                    std::chrono::milliseconds lasting) {
    Bench<Sizing, AsOnABoard, BusIo> bench{chip, 0us, 1};
    Result const      one = bench.run({.smallPerSecond = 9000, .streams = true}, lasting);
    std::string const name
      = std::string{chip.name} + ", 9000 small datagrams a second and two connections: ";
    check(one.upload > 1.0 && one.uploadPause < 1s,
          name + "the upload has " + std::to_string(one.upload) + " Mbit/s, its longest pause "
            + std::to_string(one.uploadPause.count()) + " ms");
    check(one.download > 1.0, name + "the download " + std::to_string(one.download) + " Mbit/s");
}

// Beside the source, small datagrams nobody answers: no answer is refused for them, the source has its place in every
// pass, and what else comes waits behind them in the chip. The receive turn reads all of it, the acknowledgements of a
// download too.
template<typename Sizing>
void testMuchThatNobodyAnswersLeavesADownloadItsShare(Chip const&               chip,
                                                      std::chrono::milliseconds lasting) {
    Bench<Sizing, AsOnABoard, BusIo> bench{chip, 0us, 1};
    Result const                     one = bench.run({.source         = true,
                                                      .request        = true,
                                                      .smallPerSecond = 4000,
                                                      .toTheSource    = true,
                                                      .download       = true},
                                                     lasting);
    std::string const                name
      = std::string{chip.name}
      + ", source, 4000 small datagrams a second to its port, a download and requests: ";
    check(one.lost == 0 && one.lostByPeer == 0 && one.restarts == 0,
          name + "no neighbour is given up, no chip restarted");
    check(one.answer < 100ms,
          name + "the longest wait for an answer " + std::to_string(one.answer.count()) + " ms");
    check(one.dropped == 0,
          name + std::to_string(one.read) + " frames read, " + std::to_string(one.dropped)
            + " dropped by the chip");
    check(one.download > 4.0,
          name + "the download has " + std::to_string(one.download) + " Mbit/s");
    check(!bench.finding(), name + bench.finding().value_or("every frame well formed"));
}

template<typename Sizing>
void testNeitherIsGivenUp(Chip const&               chip,
                          std::chrono::microseconds delay,
                          Load                      load) {
    Bench<Sizing>     bench{chip, delay, 1};
    Result const      one  = bench.run(load, 12s);
    std::string const name = std::string{chip.name} + ", "
                           + std::to_string(Sizing::services.txStagingReserve) + " frames kept, "
                           + named(load) + ": ";
    check(one.echoesRefused > 0,
          name + "the ring is full, " + std::to_string(one.echoesRefused) + " datagrams refused");
    check(one.probes >= 4 && one.lost == 0,
          name + std::to_string(one.probes) + " probes, the peer given up "
            + std::to_string(one.lost) + " times");
    // Without a reserve only our own questions find a place (HostContext::questionWaits), not our answers.
    if(Sizing::services.txStagingReserve != 0) {
        check(one.lostByPeer == 0,
              name + "the device given up " + std::to_string(one.lostByPeer) + " times");
    }
    check(one.pause < 200ms,
          name + "the longest pause " + std::to_string(one.pause.count()) + " ms");
    check(!bench.finding(), name + bench.finding().value_or("every frame well formed"));
}

// More datagrams at once than the ring has room for: the echo leaves in its queue what cannot be answered yet
// (UdpPort::answer). It took all of them out, and the ring refused the last ones - on a board 4 of 25, with 4 of 16
// frames kept. The bursts are read here in more than one pass, as a radio's are. A 10BASE-T1S board has been seen to
// read all 25 in one: the queue of 16 is the limit then (test_udp_answer), with or without a wait.
template<typename Sizing>
void testABurstComesBackWhole(Chip const&               chip,
                              std::chrono::microseconds delay) {
    Bench<Sizing> bench{chip, delay, 1};
    auto const    sent = bench.burst(25, 20);
    check(sent.asked == 500 && sent.came == sent.asked && sent.refused == 0,
          std::string{chip.name} + ", " + std::to_string(Sizing::services.txStagingReserve)
            + " frames kept: 25 datagrams at once, twenty times: " + std::to_string(sent.came)
            + " of " + std::to_string(sent.asked) + " back, " + std::to_string(sent.refused)
            + " refused");
    check(!bench.finding(), std::string{chip.name} + ":   and every frame well formed");
}

// The other half: one that is gone is given up, however full the ring is. Reachable for 1 s, 0.5 s until the first
// probe is due, and 6 s at most of refused ones (3 s where they leave): then everybody is asked.
template<typename Sizing>
void testOneThatMovedIsFound(Chip const&               chip,
                             std::chrono::microseconds delay) {
    Bench<Sizing> bench{chip, delay, 1};
    auto const    found = bench.silentMove(60s);
    check(found && *found < 9s,
          std::string{chip.name} + ", " + std::to_string(Sizing::services.txStagingReserve)
            + " frames kept, source: the peer at its new hardware address is "
            + (found ? "found after " + std::to_string(found->count()) + " ms" : "never found"));
    check(!bench.finding(), std::string{chip.name} + ":   and every frame well formed");
}

}   // namespace

int main(int   argc,
         char* argv[]) {
    std::span<char*> const arguments{argv, static_cast<std::size_t>(argc)};
    // A connection that opens while the ring is full: its SYN-ACK is not sent, and the SYN comes again.
    UcLogShim::allow("tcp: SYN-ACK could not be sent (link backpressure)");
    if(arguments.size() > 1 && std::string_view{arguments[1]} == "--table") {
        table(arguments.size() > 2 ? arguments[2] : "");
        return 0;
    }
    if(arguments.size() > 1 && std::string_view{arguments[1]} == "--turns") {
        turnTable(arguments.size() > 2 ? arguments[2] : "");
        return 0;
    }
    if(arguments.size() > 1 && std::string_view{arguments[1]} == "--longest") {
        longestTable(arguments.size() > 2 ? arguments[2] : "");
        return 0;
    }
    if(arguments.size() > 1 && std::string_view{arguments[1]} == "--board") {
        UcLogShim::allow(
          "net: frames out and nothing in, {} probes unanswered - restarting the link");
        boardTable(arguments.size() > 2 ? arguments[2] : "");
        return 0;
    }
    std::printf("A flood of datagrams in front of the neighbour caches\n");
    testNeitherIsGivenUp<RadioSizing<16, 4>>(radio, 2000us, {.megabits = 2, .source = true});
    testNeitherIsGivenUp<T1sSizing<2 * 1448>>(tc6, 0us, {.megabits = 2, .source = true});
    testABurstComesBackWhole<RadioSizing<16, 4>>(radio, 2000us);
    testABurstComesBackWhole<T1sSizing<2 * 1448>>(tc6, 0us);
    testTheSourceLeavesATurnToRead<ChipSizing<16384, 2, true>>(w5500, 12s);
    testTheSourceLeavesATurnToRead<ChipSizing<13312, 8, true>>(ch390, 12s);
    // A board's times: past the watch's verdict on a silent link (33 s) and the neighbour's end (38 s), twice each.
    testTheSourceLeavesATurnToRead<ChipSizing<16384, 2, true>, AsOnABoard>(w5500, 90s);
    testSmallDatagramsLeaveRoomForTheNeighbour<ChipSizing<16384, 2, true>>(w5500, 45s);
    testSmallDatagramsLeaveRoomForTheNeighbour<ChipSizing<13312, 8, true>>(ch390, 45s);
    testAPortNobodyReadsCostsTheOthersLittle<ChipSizing<16384, 2, true>>(w5500, 12s);
    testAPortNobodyReadsCostsTheOthersLittle<ChipSizing<13312, 8, true>>(ch390, 12s);
    testAnUploadGoesOnBesideAFlood<ChipSizing<16384, 2, true>>(w5500, 12s);
    testAnUploadGoesOnBesideAFlood<ChipSizing<13312, 8, true>>(ch390, 12s);
    testMuchThatNobodyAnswersLeavesADownloadItsShare<ChipSizing<16384, 2, true>>(w5500, 12s);
    testMuchThatNobodyAnswersLeavesADownloadItsShare<ChipSizing<13312, 8, true>>(ch390, 12s);
    // The peer that moved says nothing, which the watch for a silent link sees first.
    UcLogShim::allow("net: frames out and nothing in, {} probes unanswered - restarting the link");
    testOneThatMovedIsFound<RadioSizing<16, 4>>(radio, 2000us);
    testOneThatMovedIsFound<T1sSizing<2 * 1448>>(tc6, 0us);
    std::printf("%d checks\n%s\n", checks, failures == 0 ? "all checks passed" : "FAILURES");
    return failures == 0 ? 0 : 1;
}

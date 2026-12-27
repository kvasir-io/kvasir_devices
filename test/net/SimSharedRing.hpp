#pragma once
// Several connections into one link's receive ring, simulated: what the tests of that ring share. A link chip keeps
// what has arrived in a ring of a few full frames, shared by every connection, and drops what does not fit - and
// nobody is told. A window that fits the ring, offered to each of eight connections, invites eight rings' worth of
// frames at once.
//
// `run` puts a load (`Load`: uploads into the device, echoes, downloads) on a server of `ServerSizing` and says what
// moved and what was dropped (`Result`). Without a device the ring is the wire's queue towards the server; with one
// (`Load::device`, DeviceTime.hpp) it is the chip's, behind the chip's bus. Each kind of link has a test of its own:
//
//   test_sim_shared_ring    the ring by itself: the wire's queue
//   test_sim_ring_chips     the wired chips, W5500 and CH390
//   test_sim_ring_segment   a 10BASE-T1S segment
//   test_sim_ring_radio     the CYW43's radio

#include "MemoryFrames.hpp"
#include "SimChips.hpp"
#include "SimTransfer.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <map>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace NetSim::SharedRing {

// The manual clock in microseconds.
struct FineClock {
    using duration   = std::chrono::microseconds;
    using time_point = std::chrono::time_point<FineClock, duration>;

    static inline time_point current{};

    static time_point now() { return current; }

    static void advance(duration by) { current += by; }

    static void reset() { current = time_point{}; }
};

inline int failures = 0;
inline int checks   = 0;

inline void check(bool               ok,
                  std::string const& what) {
    ++checks;
    if(!ok) { ++failures; }
    std::printf("  %-100s %s\n", what.c_str(), ok ? "ok" : "FAILED");
}

// A test's last lines, and what its main returns.
[[nodiscard]] inline int finish() {
    std::printf("%d checks\n%s\n", checks, failures == 0 ? "all checks passed" : "FAILURES");
    return failures == 0 ? 0 : 1;
}

constexpr std::size_t ringFrames     = 10;
constexpr std::size_t segmentPayload = 1448;   // an Ethernet MSS less the timestamp option

// A peer that acknowledges every segment as it comes: the PC of the boards' throughput matrix. Its clients set
// TCP_QUICKACK after every read (what Linux does then: QuickAckPeerSizing in test_sim_ring_segment). A download answers
// no data with data of its own, so each segment, read before the next one is through the device's bus, draws an
// acknowledgement: in the boards' downloads as many frames received as sent. One echo alone does nearly the same
// (15 500 frames without octets beside 17 500 segments in 10 s on the W5500's board, 13 800 beside 12 000 on the
// CH390's); eight take their acknowledgements along (a frame without octets in fifty). A client of this stack's own
// delays them, and every acknowledgement is a frame the device reads.
struct AckEachPeerSizing : RoomyPeerSizing {
    static constexpr std::chrono::milliseconds tcpDelayedAck{0};
};

struct Result {
    double megabits{};           // what the uploads delivered
    double echoMegabits{};       // what came back to the echoes' senders
    double downMegabits{};       // what the downloads delivered
    double answeredMegabits{};   // what the uploads that were answered once delivered
    double slowest{};   // the slowest connection's part of an even share, the worst of the kinds
    // The longest time one of them took no step - and the longest one waited for its first octet, from the opening: an
    // upload that loses its whole first flight stands until its sender's timer, and a pause begins with an octet.
    std::chrono::milliseconds pause{};
    std::chrono::milliseconds firstOctet{};
    // The longest of an upload that is not the opening's (OpeningFlight) - and the uploads whose first flight the ring
    // dropped whole, which nothing but their sender's timer repairs, and those that lost its last segment alone: no
    // acknowledgement comes for it, and a loss probe waits as long as the timer, the peer may be holding one back
    // (RFC 8985 section 7.2).
    std::chrono::milliseconds pauseMoving{};
    std::uint32_t             flightsLost{};
    std::uint32_t             flightsCut{};
    std::uint32_t             dropped{};
    std::uint32_t             droppedLater{};   // after the first second
    std::uint32_t             timeouts{};
    std::uint32_t             timeoutsLater{};   // after the first two seconds
    double                    slowestLater{};    // the slowest's part after the first two seconds
    std::chrono::milliseconds pauseLater{};   // the longest that ended after the first two seconds
    std::uint32_t             frames{};       // every frame the server sent
    std::uint32_t             framesIn{};     // every frame the server received
    std::uint32_t             pureAcks{};   // of them: TCP segments without octets, flags ACK only
    std::uint32_t acksUnprompted{};         // of those: sent in a server pass that took in no frame
    std::uint32_t windowUpdates{};
    bool          exact{true};
    std::string   finding{};
    std::uint16_t smallestSynWindow{0xffff};   // what the server's SYN-ACKs offered, the least
    std::uint32_t resetsSent{};                // by the server
    std::uint32_t halfOpensRecycled{};         // taken over in the server's backlog
    std::uint32_t synsDropped{};               // the server's backlog full of young handshakes
    std::uint32_t txWaits{};   // frames the device wrote while its chip's transmit memory was full
    std::uint32_t sendOkWaits{};   // frames that waited on the bus for the one before to be out
    std::uint32_t
      leftToNext{};   // frames a pass left to the next: its budget spent, or a frame held
    std::uint32_t chainsCut{};   // chains the command queue's budget cut, gone on in the next pass
    std::uint32_t chainCuts{};   // as the drivers count them (Device::driverChainCuts, chain_cuts)
    // The octets the server's windows still let the connections that send to it bring, all of them together - from
    // what of theirs has arrived to the right edge each was last offered - at the most, after the first two seconds
    // (an unscaled window field: every sizing here receives into 64 KiB at most).
    std::uint32_t offeredLater{};
    // The largest window field of those, after the first two seconds.
    std::uint16_t largestWindowLater{};
    // The echoes' answers, by how far the acknowledgement each carried went past the one before: not at all, one
    // segment, two or more (a pass that took the two segments of a 2-frame window at once answers in pairs).
    std::array<std::uint32_t, 3> echoAckSteps{};
    std::uint32_t clientPureAcks{};   // segments of the client's to the echo without octets
    // The device's transmit side: frames its staging ring refused (the drivers' tx_drops), segments TCP could not
    // hand on, of them new data (tcp_send_backpressure), writes the chip refused for want of bus credit and the frames
    // of the header alone read to learn it (DeviceSpec::creditFrames), and allocations the packet pool refused.
    std::uint32_t stageDrops{};
    std::uint32_t segmentsRefused{};
    std::uint32_t sendBackpressure{};
    std::uint32_t creditWaits{};
    std::uint32_t creditReads{};
    std::uint32_t poolExhausted{};
    // The small echoes (Load::smallEchoEvery): how many came back, the longest one from its SYN to the last octet, and
    // the SYN-ACKs that found no room.
    std::uint32_t             smallEchoes{};
    std::chrono::milliseconds smallEchoLongest{};
    std::uint32_t             synAcksDropped{};
};

// The server's three services: what arrives at `sinkPort` is taken at once and compared, `echoPort` sends back what
// it receives, `sourcePort` sends a stream as fast as it is taken.
constexpr std::uint16_t sinkPort   = echoPort;
constexpr std::uint16_t echoesPort = 8;
constexpr std::uint16_t sourcePort = 9;
constexpr std::uint16_t greetPort
  = 10;   // a sink that first sends each connection one octet, as a reply would (Load::answerEvery: and again)
constexpr std::uint64_t sourceSeed = 1;

template<typename Port>
class Sink {
public:
    explicit Sink(Port port) : port_{port} {}

    template<typename Tick>
    void service(Tick const& tick) {
        if(!reading) { return; }
        port_.service([&](auto& connection) {
            auto const                     from = connection.remotePort();
            std::array<std::byte, 1> const hello{std::byte{0x2a}};
            if(greets && !positions_.contains(from)) {
                if(connection.send(std::span<std::byte const>{hello}) == 0) { return; }
            }
            std::size_t&      at     = positions_[from];
            std::size_t const before = at;
            for(;;) {
                std::array<std::byte, 2048> chunk{};
                auto const                  got = connection.receive(std::span<std::byte>{chunk});
                if(got.empty()) { break; }
                for(auto const value : got) {
                    if(value != streamByte(0, at)) { exact = false; }
                    ++at;
                }
            }
            if(answerEvery != 0 && at / answerEvery != before / answerEvery) {
                (void)connection.send(std::span<std::byte const>{hello});
            }
            if(statusEvery != 0ms && tick.now - toldAt_[from] >= statusEvery) {
                toldAt_[from] = tick.now;
                (void)connection.send(std::span<std::byte const>{hello});
            }
        });
    }

    bool        exact{true};
    bool        reading{true};
    bool        greets{false};
    std::size_t answerEvery{
      0};   // an octet for each so many received, as for a request that is whole; 0: none
    std::chrono::milliseconds statusEvery{
      0};   // an octet by the clock, whatever is received; 0: none

    [[nodiscard]] auto const& positions() const { return positions_; }

private:
    Port                                           port_;
    std::map<std::uint16_t, std::size_t>           positions_{};
    std::map<std::uint16_t, FineClock::time_point> toldAt_{};
};

template<typename Port>
Sink(Port) -> Sink<Port>;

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

private:
    Port                                 port_;
    std::map<std::uint16_t, std::size_t> positions_{};
};

template<typename Port>
Source(Port) -> Source<Port>;

// What runs at once: `uploads` send to the sink, `echoes` send to the echo and read it back, `downloads` read the
// source, `idle` more are open and send nothing.
struct Load {
    std::size_t uploads{};
    std::size_t echoes{};
    std::size_t downloads{};
    std::size_t idle{};
    std::size_t
      talkers{};   // send the sink 100 octets ten times a second: always a receiver, hardly a sender
    std::size_t answered{};      // uploads to `greetPort`: answered once, then nothing
    std::size_t answerEvery{};   // or again for each so many octets; 0: not
    bool        asks{false};     // and those wait for each answer before they send so many more
    std::chrono::milliseconds statusEvery{
      0};                   // the server sends them an octet so often, by its clock; 0: not
    bool together{false};   // every SYN at once, not in groups of eight
    std::optional<DeviceSpec>
      device{};   // the server's bus (DeviceTime.hpp); none: infinitely fast
    // The device's line is a half-duplex segment (a 10BASE-T1S one): the client's frames take turns with its own on
    // one medium of the line's speed (Impairment.hpp, Medium).
    bool segment{false};
    // Every frame's way across, each direction: a radio's air and its access point.
    std::chrono::microseconds delay{0};
    // Beside the rest a small echo so often: a connection opened, 64 octets there and back, closed. 0: none.
    std::chrono::milliseconds smallEchoEvery{0};
};

enum class Kind : std::uint8_t { upload, echo, download, idle, answered, talker };

// How the peer of a device sends on one connection: the client's stack is this one, but a board's peer is a Linux
// host, and the two differ in what they do with a window that ends inside a segment (Linux v7.3,
// net/ipv4/tcp_output.c). Linux sends nothing while its next segment does not fit whole (tcp_snd_wnd_test); once it
// does, everything that fits goes, the window's rest as a cut segment behind the whole ones (tcp_mss_split_point,
// TCP_NODELAY set). This stack sends such a rest by itself as well (RFC 1122 section 4.2.3.4), and is in step with
// the window's edge again after it; a Linux host stays out of step and cuts a segment out of every window it is
// offered. What puts it out of step is its application: the boards' bench client writes 4096 octets at a time, and
// the first write goes out as two segments and a rest.
//
// The boards show both states: in one run in six of a CH390's single upload the segments carry a tenth less on
// average for all of the 10 s, in the others they are whole. Here a connection that got out of step stays so - the
// PC's irregularities that bring most of the boards' back are not in this model.
class LinuxSender {
public:
    static constexpr std::size_t writeBytes = 4096;
    static constexpr std::size_t bufferBytes
      = 65536;                                  // the application writes on while fewer wait
    static constexpr auto probeAfter = 200ms;   // TCP_RTO_MIN: tcp_probe_timer's first

    // An acknowledgement, as it reached the host: its number and its window. The first is the SYN's.
    void acknowledged(std::uint32_t number,
                      std::uint32_t window) {
        if(!connected_) {
            connected_ = true;
            first_     = number;
        }
        auto const upTo = number - first_;
        if(static_cast<std::int32_t>(upTo - acknowledged_) < 0) { return; }
        acknowledged_ = upTo;
        edge_         = upTo + window;
    }

    // How many octets go out now, `sent` of the stream gone before; asked once a turn of the application.
    [[nodiscard]] std::size_t letsGo(std::size_t           sent,
                                     FineClock::time_point now) {
        if(!connected_) { return 0; }   // connect() has not returned: nothing is written yet
        std::size_t const waiting = written_ - sent;
        std::size_t const room    = edge_ > sent ? edge_ - sent : 0;
        if(waiting < bufferBytes) { written_ += writeBytes; }
        bool const fits = std::min(waiting, segmentPayload) <= room;
        if(waiting == 0 || fits || acknowledged_ != sent) {
            stoodSince_ = now;
            return fits ? std::min(waiting, room) : 0;
        }
        if(now - stoodSince_ < probeAfter) { return 0; }
        // Nothing under way, and what is open is less than a segment: the timer sends into it (tcp_write_wakeup; into a
        // shut window an empty probe, which is left out: no window update is lost on the way here).
        stoodSince_ = now;
        return room;
    }

private:
    bool                  connected_{false};
    std::uint32_t         first_{};   // the number of the stream's first octet
    std::uint32_t         acknowledged_{};
    std::uint32_t         edge_{};
    std::size_t           written_{};
    FineClock::time_point stoodSince_{};
};

// What an upload sent before the first acknowledgement of its octets: as much as its SYN-ACK offered. While the uploads
// open these meet in the ring, and the ring drops what it has no room for. Told from every later wait by what the wire
// saw, and by nothing the stack says of itself.
struct OpeningFlight {
    // Whatever is repaired without a timer has been by then.
    static constexpr std::chrono::milliseconds settled{50};

    std::uint32_t first{};     // the sequence number of the first octet
    std::uint32_t offered{};   // the SYN-ACK's window
    std::uint32_t sent{};      // the end of what was sent
    std::uint32_t arrived{};   // and of what arrived, in order or not
    // The octets the pause being looked at stands at, since when, and whether it is the opening's.
    std::size_t                             at{};
    std::optional<std::chrono::nanoseconds> since{};
    bool                                    judged{false};
    bool                                    opening{false};

    // Octets of it were dropped and nothing came behind them, so that the server has nothing to acknowledge: all of
    // it, or its last segment. With two missing at the end a loss probe goes after two round trips.
    [[nodiscard]] bool lostItsEnd() const {
        std::uint32_t const inOrder = first + static_cast<std::uint32_t>(at);
        auto const          missing = static_cast<std::int32_t>(sent - inOrder);
        return at < offered && missing > 0 && static_cast<std::int32_t>(arrived - inOrder) <= 0
            && (at == 0 || missing <= std::int32_t{segmentPayload});
    }

    void stepped(Result&                  result,
                 std::size_t              octets,
                 std::chrono::nanoseconds now) {
        // Judged once it has lasted long enough to be told; until then it counts when it ends.
        auto const pause
          = std::chrono::duration_cast<std::chrono::milliseconds>(now - since.value_or(now));
        if(octets != at || !since) {
            if(!opening) { result.pauseMoving = std::max(result.pauseMoving, pause); }
            at      = octets;
            since   = now;
            judged  = false;
            opening = false;
            return;
        }
        if(pause < settled) { return; }
        if(!judged) {
            judged  = true;
            opening = lostItsEnd();
            if(opening) { ++(at == 0 ? result.flightsLost : result.flightsCut); }
        }
        if(!opening) { result.pauseMoving = std::max(result.pauseMoving, pause); }
    }
};

template<typename ServerSizing,
         typename PeerSizing = RoomyPeerSizing>
[[nodiscard]] Result run(Load                      load,
                         std::chrono::milliseconds lasting,
                         std::uint64_t             seed,
                         bool                      readerStops = false) {
    FineClock::reset();
    FineClock::advance(5s);
    Wire<FineClock, MemoryIo> wire{seed};
    auto                      client
      = std::make_unique<Station<ClientConfig<PeerSizing>, MemoryIo, FineClock>>(wire,
                                                                                 seed * 2 + 1);
    auto server = std::make_unique<
      Station<ServerConfig<ServerSizing>, MemoryIo, FineClock, DeviceIo<FineClock, MemoryIo>>>(
      wire,
      seed * 2 + 2);
    // With a device: its bus is the bottleneck and its link chip's ring the queue, the wire runs at its own speed.
    // Without: the wire to the server is the bus, its queue the ring.
    std::optional<Device<FineClock>> bus;
    int const                        serverEnd = wire.stationEnd(server->port);
    std::optional<Medium>            medium;
    if(load.device) {
        DeviceSpec spec = *load.device;
        if(load.segment) {
            medium.emplace(spec.lineByteTime, lineOverheadBytes);
            spec.medium = &*medium;
        }
        bus.emplace(spec);
        DeviceIo<FineClock, MemoryIo>::attach(serverEnd, *bus);
    }

    struct Detach {
        int end;

        explicit Detach(int descriptor) : end{descriptor} {}

        Detach(Detach const&)            = delete;
        Detach& operator=(Detach const&) = delete;

        ~Detach() { DeviceIo<FineClock, MemoryIo>::detach(end); }
    } const detach{serverEnd};

    // A little jitter: without it every run of the same number of uploads is one and the same.
    // On a segment both take turns on its medium: the server's frames come from it once through.
    if(medium) {
        wire.impair(client->port,
                    {.delay = load.delay, .jitter = 50us, .medium = &*medium, .mediumSide = 0});
        wire.impair(server->port, {.delay = load.delay, .jitter = 50us});
    } else if(bus) {
        // A cable: two acknowledgements 5 us apart do not change places in their jitter, as the older one's shut
        // window behind the update that opened it would stop the client until its persist timer.
        ImpairmentSpec const cable{.jitter = 50us, .inOrder = true, .byteTime = megabits(100)};
        wire.impair(client->port, cable);
        wire.impair(server->port, cable);
    } else {
        wire.impair(client->port,
                    {.jitter = 50us, .byteTime = megabits(40), .queueFrames = ringFrames});
        wire.impair(server->port, {.jitter = 50us, .byteTime = megabits(100)});
    }
    // A pass of the server: with a device, only when its bus is free, and its frames leave when their bus time is.
    auto const serverPass = [&](auto& group) {
        if(bus) {
            DeviceIo<FineClock, MemoryIo>::flush(serverEnd);
            if(!bus->begin(FineClock::now())) { return; }
            DeviceIo<FineClock, MemoryIo>::sendFirst(serverEnd,
                                                     server->eth(),
                                                     Kvasir::Linux::Direction::out);
        }
        (void)group.poll();
        if(bus) { bus->passed(FineClock::now()); }
    };
    // The step of the clock: with a device, a quarter of the wire's, so that its passes are not rounded up to it.
    auto const step = [&] {
        if(bus) {
            wire.pass(FineClock::now());
            FineClock::advance(25us);
        }
    };

    // What the ring dropped: the wire's queue in front of the server, or the device's ring.
    auto const ringDrops
      = [&] { return bus ? bus->ringDrops() : wire.impairment(client->port).queueDrops; };

    Result        result;
    std::uint32_t acksThisPass = 0;
    // Of each connection that sends to the server, by its port: the right edge it was last offered, and the end of
    // what of it arrived; what lies between, summed over them while `counting` (Result::offeredLater).
    std::map<std::uint16_t, std::uint32_t> edges;
    std::map<std::uint16_t, std::uint32_t> arrived;
    bool                                   counting = false;
    auto const                             promised = [&] {
        if(!counting) { return; }
        std::uint32_t sum = 0;
        for(auto const& [from, edge] : edges) {
            auto const at = arrived.find(from);
            if(at == arrived.end()) { continue; }
            auto const left = static_cast<std::int32_t>(edge - at->second);
            if(left > 0) { sum += static_cast<std::uint32_t>(left); }
        }
        result.offeredLater = std::max(result.offeredLater, sum);
    };
    auto const isReceiving = [](std::uint16_t port) {
        return port == sinkPort || port == echoesPort || port == greetPort;
    };
    auto const word32 = [](std::span<std::byte const> frame, std::size_t at) {
        std::uint32_t value = 0;
        for(std::size_t k = 0; k < 4; ++k) {
            value = (value << 8U) | std::to_integer<std::uint32_t>(frame[at + k]);
        }
        return value;
    };
    // Every frame the server sends (Ethernet, IPv4 of 20 octets, TCP: flags at 13, window at 14): the SYN-ACKs'
    // windows, and the segments that carry nothing but an acknowledgement.
    std::map<std::uint16_t, std::uint32_t> echoAcks;
    std::map<std::uint16_t, OpeningFlight> flights;   // the uploads' by their port
    auto const                             octetsEnd = [&word32](std::span<std::byte const> frame) {
        auto const total  = (std::to_integer<std::uint32_t>(frame[16]) << 8U)
                          | std::to_integer<std::uint32_t>(frame[17]);
        auto const header = (std::to_integer<std::uint32_t>(frame[46]) >> 4U) * 4U;
        return word32(frame, 38) + total - 20U - header;
    };
    wire.tamper([&, serverPort = server->port](std::size_t port, std::span<std::byte> frame) {
        if(frame.size() < 54 || frame[12] != std::byte{0x08} || frame[13] != std::byte{0x00}
           || frame[23] != std::byte{6})
        {
            return;
        }
        auto const word = [&](std::size_t at) {
            return static_cast<std::uint16_t>((std::to_integer<unsigned>(frame[at]) << 8U)
                                              | std::to_integer<unsigned>(frame[at + 1]));
        };
        if(port != serverPort) {
            if(auto const flight = flights.find(word(34));
               flight != flights.end() && word(36) == sinkPort)
            {
                auto const end = octetsEnd(frame);
                if(static_cast<std::int32_t>(end - flight->second.sent) > 0) {
                    flight->second.sent = end;
                }
            }
            return;
        }
        auto const flags = std::to_integer<unsigned>(frame[47]);
        if((flags & 0x12U) == 0x12U && word(34) == sinkPort) {
            auto const first = word32(frame, 42);
            flights.try_emplace(
              word(36),
              OpeningFlight{.first = first, .offered = word(48), .sent = first, .arrived = first});
        }
        if((flags & 0x12U) == 0x12U) {
            result.smallestSynWindow = std::min(result.smallestSynWindow, word(48));
        }
        auto const tcpLength = static_cast<std::size_t>(word(16)) - 20U;
        auto const tcpHeader
          = static_cast<std::size_t>(std::to_integer<unsigned>(frame[46]) >> 4U) * 4U;
        if(flags == 0x10U && tcpLength == tcpHeader) {
            ++result.pureAcks;
            ++acksThisPass;
        }
        if(word(34) == echoesPort && tcpLength > tcpHeader && (flags & 0x10U) != 0) {
            auto const ack           = word32(frame, 42);
            auto const [last, fresh] = echoAcks.try_emplace(word(36), ack);
            auto const advance       = static_cast<std::int32_t>(ack - last->second);
            last->second             = ack;
            std::size_t const index  = fresh || advance <= 0                      ? 0
                                     : advance < 2 * std::int32_t{segmentPayload} ? 1
                                                                                  : 2;
            ++result.echoAckSteps[index];
        }
        if((flags & 0x10U) != 0 && isReceiving(word(34))) {
            edges[word(36)] = word32(frame, 42) + word(48);
            if(counting) {
                result.largestWindowLater = std::max(result.largestWindowLater, word(48));
            }
            promised();
        }
    });
    std::map<std::uint16_t, LinuxSender> senders;   // the client's connections by their port
    // What of each upload arrived at the server, and which acknowledgements at the client (Ethernet, IPv4 of 20 octets,
    // TCP: sequence number at 38).
    wire.onDelivered([&, clientPort = client->port](std::size_t                port,
                                                    std::span<std::byte const> frame,
                                                    FineClock::time_point) {
        if(frame.size() < 54 || frame[12] != std::byte{0x08} || frame[13] != std::byte{0x00}
           || frame[23] != std::byte{6})
        {
            return;
        }
        auto const word = [&](std::size_t at) {
            return static_cast<std::uint16_t>((std::to_integer<unsigned>(frame[at]) << 8U)
                                              | std::to_integer<unsigned>(frame[at + 1]));
        };
        if(port != clientPort) {
            if((std::to_integer<unsigned>(frame[47]) & 0x10U) != 0) {
                senders[word(36)].acknowledged(word32(frame, 42), word(48));
            }
            return;
        }
        if(!isReceiving(word(36))) { return; }
        std::size_t const tcpHeader
          = static_cast<std::size_t>(std::to_integer<unsigned>(frame[46]) >> 4U) * 4U;
        if(word(36) == echoesPort && std::to_integer<unsigned>(frame[47]) == 0x10U
           && static_cast<std::size_t>(word(16)) - 20U == tcpHeader)
        {
            ++result.clientPureAcks;
        }
        auto const end
          = word32(frame, 38)
          + static_cast<std::uint32_t>(static_cast<std::size_t>(word(16)) - 20U - tcpHeader);
        if(auto const flight = flights.find(word(34));
           flight != flights.end() && word(36) == sinkPort
           && static_cast<std::int32_t>(end - flight->second.arrived) > 0)
        {
            flight->second.arrived = end;
        }
        auto const [at, fresh] = arrived.try_emplace(word(34), end);
        if(!fresh && static_cast<std::int32_t>(end - at->second) > 0) { at->second = end; }
        promised();
    });
    Sink   sink{server->node.tcp(sinkPort)};
    Echo   echo{server->node.tcp(echoesPort)};
    Source source{server->node.tcp(sourcePort)};
    Sink   greeter{server->node.tcp(greetPort)};
    greeter.greets      = true;
    greeter.answerEvery = load.answerEvery;
    greeter.statusEvery = load.statusEvery;
    ServiceGroup serverGroup{server->node, sink, echo, source, greeter};
    ServiceGroup clientGroup{client->node};

    using Client = typename Station<ClientConfig<PeerSizing>, MemoryIo, FineClock>::Node::Client;
    std::vector<Kind> kinds;
    auto const        add = [&](std::size_t count, Kind kind) {
        for(; count != 0; --count) { kinds.push_back(kind); }
    };
    add(load.uploads, Kind::upload);
    add(load.echoes, Kind::echo);
    add(load.downloads, Kind::download);
    add(load.idle, Kind::idle);
    add(load.talkers, Kind::talker);
    add(load.answered, Kind::answered);
    std::vector<std::unique_ptr<Client>> jobs;
    std::vector<std::size_t>             sent(kinds.size());
    std::vector<std::size_t>             received(kinds.size());
    std::vector<FineClock::time_point>   talked(kinds.size());
    bool                                 clientExact = true;
    for(std::size_t i = 0; i < kinds.size(); ++i) {
        jobs.push_back(std::make_unique<Client>(client->node.tcpClient({})));
        // The first one's question for the server's address answered before the others ask: what waits for an answer
        // has room for a few frames only, and a SYN lost there comes again after a second. The SYNs in groups of
        // eight: more at once than the ring has frames lose the last ones, and one that comes again a second later
        // finds the ring full of the others' first flights.
        auto const          ready = FineClock::now()
                                  + (i == 0                                     ? 20ms
                                     : load.together                            ? 0ms
                                     : (i + 1) % 8 == 0 && i + 1 < kinds.size() ? 1ms
                                                                                : 0ms);
        std::uint16_t const to    = kinds[i] == Kind::echo     ? echoesPort
                                  : kinds[i] == Kind::download ? sourcePort
                                  : kinds[i] == Kind::answered ? greetPort
                                                               : sinkPort;
        (void)jobs.back()->connect(IpAddr{ServerConfig<ServerSizing>::ipConfig.ownIp}, to);
        while(FineClock::now() < ready) {
            (void)clientGroup.poll();
            jobs.back()->service(Tick<FineClock>{FineClock::now()});
            serverPass(serverGroup);
            wire.pass(FineClock::now());
            FineClock::advance(100us);
        }
    }

    struct Seen {
        std::size_t           bytes{};
        FineClock::time_point since{};
    };

    // Progress: an upload's at the sink, by its port; an echo's or a download's at the client, by its index.
    std::map<std::uint16_t, Seen>        seen;
    std::map<std::uint16_t, Seen>        seenGreeted;
    std::vector<Seen>                    seenHere(kinds.size());
    auto const                           began = FineClock::now();
    auto const                           end   = began + lasting;
    std::uint32_t                        droppedEarly{};
    std::uint32_t                        timeoutsEarly{};
    std::map<std::uint16_t, std::size_t> early;   // what each upload had moved after two seconds
    auto const                           framesBefore  = server->stats().framesSent;
    auto const                           updatesBefore = server->stats().tcpWindowUpdatesSent;
    auto const                           inBefore      = server->stats().framesReceived;
    result.pureAcks                                    = 0;
    result.acksUnprompted                              = 0;
    auto const waitsForFirst                           = [&] {
        result.firstOctet = std::max(
          result.firstOctet,
          std::chrono::duration_cast<std::chrono::milliseconds>(FineClock::now() - began));
    };
    auto const stepped = [&](Seen& last, std::size_t bytes) {
        if(last.bytes != bytes || last.since == FineClock::time_point{}) {
            last = {.bytes = bytes, .since = FineClock::now()};
        } else if(bytes == 0) {
            waitsForFirst();
        } else {
            auto const pause = std::chrono::duration_cast<std::chrono::milliseconds>(
              FineClock::now() - last.since);
            result.pause = std::max(result.pause, pause);
            if(FineClock::now() - began >= 2s) {
                result.pauseLater = std::max(result.pauseLater, pause);
            }
        }
    };
    std::optional<Client> small;
    std::size_t           smallBack = 0;
    bool                  smallSent = false;
    auto                  smallAt   = began;
    auto const            smallEcho = [&] {
        auto const now = FineClock::now();
        if(!small) {
            if(now < smallAt) { return; }
            small.emplace(client->node.tcpClient({}));
            (void)small->connect(IpAddr{ServerConfig<ServerSizing>::ipConfig.ownIp}, echoesPort);
            smallAt   = now;
            smallBack = 0;
            smallSent = false;
        }
        constexpr std::array<std::byte, 64> octets{};
        small->service(Tick<FineClock>{now});
        if(!small->stream()) { return; }
        auto& stream = small->stream();
        if(!smallSent && *small) {
            smallSent = stream.send(std::span<std::byte const>{octets}) == octets.size();
        }
        std::array<std::byte, 64> back{};
        smallBack += stream.receive(std::span<std::byte>{back}).size();
        result.smallEchoLongest
          = std::max(result.smallEchoLongest,
                     std::chrono::duration_cast<std::chrono::milliseconds>(now - smallAt));
        if(smallBack >= octets.size()) {
            ++result.smallEchoes;
            small.reset();
            smallAt = std::max(smallAt + load.smallEchoEvery, now);
        }
    };
    auto const clientTurn = [&] {
        (void)clientGroup.poll();
        for(std::size_t i = 0; i < jobs.size(); ++i) {
            jobs[i]->service(Tick<FineClock>{FineClock::now()});
            auto& stream = jobs[i]->stream();
            if(!stream) { continue; }
            if(kinds[i] == Kind::talker && FineClock::now() - talked[i] >= 100ms) {
                std::array<std::byte, 100> chunk{};
                for(std::size_t k = 0; k < chunk.size(); ++k) {
                    chunk[k] = streamByte(0, sent[i] + k);
                }
                sent[i] += stream.send(std::span<std::byte const>{chunk});
                talked[i] = FineClock::now();
            }
            if(kinds[i] == Kind::answered) {
                for(;;) {
                    std::array<std::byte, 256> chunk{};
                    auto const                 got = stream.receive(std::span<std::byte>{chunk});
                    if(got.empty()) { break; }
                    received[i] += got.size();
                }
            }
            if(kinds[i] == Kind::upload || kinds[i] == Kind::echo || kinds[i] == Kind::answered) {
                // Behind a device the client is its board's peer; else it hands its stack all that finds room.
                std::size_t left = stream.sendSpace();
                if(bus) {
                    stream.setNodelay(true);
                    left = senders[stream.localPort()].letsGo(sent[i], FineClock::now());
                }
                // One request for the greeting, and the next for each answer.
                if(kinds[i] == Kind::answered && load.asks) {
                    left = std::min(left, (received[i] * load.answerEvery) - sent[i]);
                }
                while(left != 0) {
                    std::array<std::byte, 1024> chunk{};
                    auto const                  room = std::min(left, chunk.size());
                    for(std::size_t k = 0; k < room; ++k) { chunk[k] = streamByte(0, sent[i] + k); }
                    auto const taken = stream.send(std::span<std::byte const>{chunk}.first(room));
                    sent[i] += taken;
                    left -= taken;
                    if(taken < room) { break; }
                }
            }
            if(kinds[i] == Kind::echo || kinds[i] == Kind::download) {
                std::uint64_t const from = kinds[i] == Kind::echo ? 0 : sourceSeed;
                for(;;) {
                    std::array<std::byte, 2048> chunk{};
                    auto const                  got = stream.receive(std::span<std::byte>{chunk});
                    if(got.empty()) { break; }
                    for(auto const value : got) {
                        if(value != streamByte(from, received[i])) { clientExact = false; }
                        ++received[i];
                    }
                }
            }
        }
        if(load.smallEchoEvery != 0ms) { smallEcho(); }
    };
    // While the device's pass is on the bus its peer sends on, and the wire carries (Device::meanwhile).
    if(bus) {
        bus->meanwhile([&](FineClock::time_point until) {
            while(FineClock::now() < until) {
                DeviceIo<FineClock, MemoryIo>::flush(serverEnd);
                FineClock::advance(std::min<FineClock::duration>(25us, until - FineClock::now()));
                wire.pass(FineClock::now());
                clientTurn();
                client->checkReported();
                client->checkFlows();
            }
        });
    }
    while(FineClock::now() < end) {
        // Nothing is read between the second and the third second: the queues fill, the windows shut. A pause is
        // counted from where the reading goes on.
        auto const into = FineClock::now() - began;
        if(readerStops && into >= 2s && into < 3s) {
            sink.reading = false;
            seen.clear();
        } else {
            sink.reading = true;
        }
        if(into < 1s) { droppedEarly = ringDrops(); }
        counting = into >= 2s;
        if(into < 2s) {
            timeoutsEarly = client->stats().tcpRetransmitTimeouts;
            early         = sink.positions();
        }
        for(unsigned turn = 0; turn < 4; ++turn) {
            clientTurn();
            // An acknowledgement in a pass that took in nothing was held (or the delayed one's timer ran out).
            auto const taken = server->stats().framesReceived;
            acksThisPass     = 0;
            serverPass(serverGroup);
            if(server->stats().framesReceived == taken) { result.acksUnprompted += acksThisPass; }
            client->checkReported();
            server->checkReported();
            client->checkFlows();
            server->checkFlows();
            step();
        }
        if(!bus) { wire.pass(FineClock::now()); }
        for(auto const& [from, bytes] : sink.positions()) { stepped(seen[from], bytes); }
        for(auto& [from, flight] : flights) {
            if(!sink.reading) {
                flight.since.reset();
                continue;
            }
            auto const at = sink.positions().find(from);
            flight.stepped(result,
                           at == sink.positions().end() ? 0 : at->second,
                           FineClock::now().time_since_epoch());
        }
        if(sink.positions().size() < load.uploads || greeter.positions().size() < load.answered) {
            waitsForFirst();
        }
        for(auto const& [from, bytes] : greeter.positions()) { stepped(seenGreeted[from], bytes); }
        if(!(readerStops && into >= 2s && into < 3s)) {
            for(std::size_t i = 0; i < kinds.size(); ++i) {
                if(kinds[i] == Kind::echo || kinds[i] == Kind::download) {
                    stepped(seenHere[i], received[i]);
                }
            }
        }
        if(!bus) { FineClock::advance(100us); }
    }
    auto const rate = [&](std::size_t bytes) {
        return static_cast<double>(bytes) * 8e-6 / std::chrono::duration<double>(lasting).count();
    };
    // The share of the slowest of `count` that moved `least` of `total`.
    auto const share
      = [](std::size_t count, std::size_t moved, std::size_t least, std::size_t total) {
            if(count == 0) { return 1.0; }
            if(moved < count || total == 0) { return 0.0; }
            return static_cast<double>(least * count) / static_cast<double>(total);
        };
    std::size_t total = 0;
    std::size_t least = ~std::size_t{0};
    std::size_t moved = 0;
    for(auto const& [from, bytes] : sink.positions()) {
        if(bytes == 0) { continue; }
        ++moved;
        total += bytes;
        least = std::min(least, bytes);
    }
    std::size_t totalLater = 0;
    std::size_t leastLater = ~std::size_t{0};
    for(auto const& [from, bytes] : sink.positions()) {
        std::size_t const later = bytes - (early.contains(from) ? early.at(from) : 0);
        totalLater += later;
        leastLater = std::min(leastLater, later);
    }
    result.slowestLater
      = sink.positions().size() < load.uploads || totalLater == 0
        ? 0.0
        : static_cast<double>(leastLater * load.uploads) / static_cast<double>(totalLater);
    result.megabits = rate(total);
    result.slowest  = share(load.uploads, moved, least, total);
    for(Kind const kind : {Kind::echo, Kind::download}) {
        std::size_t kindTotal = 0;
        std::size_t kindLeast = ~std::size_t{0};
        std::size_t kindMoved = 0;
        std::size_t count     = 0;
        for(std::size_t i = 0; i < kinds.size(); ++i) {
            if(kinds[i] != kind) { continue; }
            ++count;
            if(received[i] == 0) { continue; }
            ++kindMoved;
            kindTotal += received[i];
            kindLeast = std::min(kindLeast, received[i]);
        }
        (kind == Kind::echo ? result.echoMegabits : result.downMegabits) = rate(kindTotal);
        result.slowest = std::min(result.slowest, share(count, kindMoved, kindLeast, kindTotal));
    }
    result.dropped            = ringDrops();
    result.droppedLater       = result.dropped - droppedEarly;
    result.timeouts           = client->stats().tcpRetransmitTimeouts;
    result.timeoutsLater      = result.timeouts - timeoutsEarly;
    result.frames             = server->stats().framesSent - framesBefore;
    result.framesIn           = server->stats().framesReceived - inBefore;
    result.windowUpdates      = server->stats().tcpWindowUpdatesSent - updatesBefore;
    std::size_t answeredTotal = 0;
    for(auto const& [from, bytes] : greeter.positions()) { answeredTotal += bytes; }
    result.answeredMegabits  = rate(answeredTotal);
    result.resetsSent        = server->stats().tcpResetsSent;
    result.halfOpensRecycled = server->stats().tcpHalfOpenRecycled;
    result.synsDropped       = server->stats().tcpSynsBacklogFull;
    result.txWaits           = bus ? bus->txWaits() : 0;
    result.sendOkWaits       = bus ? bus->sendOkWaits() : 0;
    result.leftToNext        = bus ? bus->leftToNext() : 0;
    result.chainsCut         = bus ? bus->chainsCut() : 0;
    result.chainCuts         = bus ? bus->driverChainCuts() : 0;
    result.stageDrops        = server->eth().health().stageDrops;
    result.segmentsRefused   = server->stats().tcpSegmentsRefused;
    result.sendBackpressure  = server->stats().tcpSendBackpressure;
    result.creditWaits       = bus ? bus->creditWaits() : 0;
    result.creditReads       = bus ? bus->creditReads() : 0;
    result.poolExhausted     = server->stats().packetPoolExhausted;
    result.synAcksDropped    = server->stats().tcpSynAckDropped;
    result.exact             = sink.exact && greeter.exact && clientExact;
    if(auto const& found = client->wireFinding()) { result.finding = "client: " + *found; }
    if(auto const& found = server->wireFinding()) { result.finding += " server: " + *found; }
    return result;
}

template<typename ServerSizing>
[[nodiscard]] Result upload(std::size_t               uploads,
                            std::size_t               idle,
                            std::chrono::milliseconds lasting,
                            std::uint64_t             seed,
                            bool                      readerStops = false) {
    return run<ServerSizing>({.uploads = uploads, .idle = idle}, lasting, seed, readerStops);
}

[[nodiscard]] inline std::string said(Result const& result) {
    char text[360]{};
    std::snprintf(
      text,
      sizeof text,
      " (%.1f/%.1f/%.1f Mbit/s up/echo/down, %u dropped, %u of them late, %u timeouts, %u late, "
      "first octets after %lld ms, pause %lld ms, %lld late, slowest %.2f, %.2f late; "
      "%u lost their first flight, %u its last segment, pause but for these %lld ms)",
      result.megabits,
      result.echoMegabits,
      result.downMegabits,
      result.dropped,
      result.droppedLater,
      result.timeouts,
      result.timeoutsLater,
      static_cast<long long>(result.firstOctet.count()),
      static_cast<long long>(result.pause.count()),
      static_cast<long long>(result.pauseLater.count()),
      result.slowest,
      result.slowestLater,
      result.flightsLost,
      result.flightsCut,
      static_cast<long long>(result.pauseMoving.count()));
    return text;
}

// A row of a table: what the boards' matrix calls the load, and the load.
struct NamedLoad {
    char const* name;
    Load        what;
};

// The loads the wired boards are measured with (the bench's throughput matrix), of the `--device` tables.
inline constexpr std::array<NamedLoad, 19> deviceLoads{
  {{"upload/1", {.uploads = 1}},
   {"upload/2", {.uploads = 2, .together = true}},
   {"upload/4", {.uploads = 4, .together = true}},
   {"upload/8", {.uploads = 8}},
   {"upload/12", {.uploads = 12, .together = true}},
   {"upload/16", {.uploads = 16, .together = true}},
   {"upload/20", {.uploads = 20, .together = true}},
   {"download/1", {.downloads = 1}},
   {"download/8", {.downloads = 8}},
   {"echo/1", {.echoes = 1}},
   {"echo/2", {.echoes = 2}},
   {"echo/4", {.echoes = 4}},
   {"echo/8", {.echoes = 8}},
   {"ask/1", {.answered = 1, .answerEvery = 4 * segmentPayload, .asks = true}},
   {"ask/4", {.answered = 4, .answerEvery = 4 * segmentPayload, .asks = true}},
   {"status/1", {.answered = 1, .statusEvery = 1ms}},
   {"status/4", {.answered = 4, .statusEvery = 1ms}},
   {"status+talk", {.talkers = 1, .answered = 1, .statusEvery = 1ms}},
   {"mixed-up4", {.uploads = 4, .downloads = 4}}}
};

// The head of a `--device` table and, for each load whose name begins with `only`, its rows (`rows`, called with the
// load: deviceRow for each chip and ring).
template<typename Rows>
void deviceTable(std::uint64_t    seeds,
                 std::string_view only,
                 Rows const&      rows) {
    std::printf(
      "chip   ring    load        | Mbit/s up  echo  down  ring drops  timeouts  frames in  out  "
      "pure ACKs  "
      "window updates  tx waits  SEND_OK waits  left to next pass  chains cut  chain_cuts  "
      "echo acks 0/1/2+  client pure ACKs  slowest   (10 s, "
      "mean of %u seeds)\n",
      static_cast<unsigned>(seeds));
    for(auto const& load : deviceLoads) {
        if(std::string_view{load.name}.starts_with(only)) { rows(load); }
    }
}

// One row: a load on a simulated chip, the mean of the seeds - Mbit/s per direction, the ring's drops, the PC's
// timeouts, and what the loop around the chip did (DeviceTime.hpp: frames that waited for room or for the one before
// to be out, frames a pass left to the next, chains the command queue cut, and those as the drivers count them: their
// `chain_cuts`, a board's to compare with). The loads with a download, and the wired chips' one echo, run against a
// client that acknowledges as the bench's does (AckEachPeerSizing).
template<typename Sizing,
         typename Peer = RoomyPeerSizing>
void deviceRow(Chip const&      chip,
               char const*      ring,
               NamedLoad const& load,
               std::uint64_t    seeds) {
    Load what           = load.what;
    what.device         = chip.bus;
    what.segment        = chip.segment;
    bool const acksEach = what.downloads != 0 || (what.echoes == 1 && !chip.segment);
    Result     sum;
    sum.slowest = 1.0;   // of the seeds
    for(std::uint64_t seed = 1; seed <= seeds; ++seed) {
        Result const one  = acksEach ? run<Sizing, AckEachPeerSizing>(what, 10s, seed)
                                     : run<Sizing, Peer>(what, 10s, seed);
        auto const   part = static_cast<double>(seeds);
        sum.megabits += (one.megabits + one.answeredMegabits) / part;
        sum.echoMegabits += one.echoMegabits / part;
        sum.downMegabits += one.downMegabits / part;
        sum.slowest = std::min(sum.slowest, one.slowest);
        sum.dropped += one.dropped;
        sum.timeouts += one.timeouts;
        sum.frames += one.frames;
        sum.framesIn += one.framesIn;
        sum.pureAcks += one.pureAcks;
        sum.windowUpdates += one.windowUpdates;
        sum.txWaits += one.txWaits;
        sum.sendOkWaits += one.sendOkWaits;
        sum.leftToNext += one.leftToNext;
        sum.chainsCut += one.chainsCut;
        sum.chainCuts += one.chainCuts;
        for(std::size_t k = 0; k < sum.echoAckSteps.size(); ++k) {
            sum.echoAckSteps[k] += one.echoAckSteps[k];
        }
        sum.clientPureAcks += one.clientPureAcks;
    }
    auto const n = static_cast<std::uint32_t>(std::max<std::uint64_t>(seeds, 1));
    std::printf(
      "%-6s %-7s %-11s | %9.2f %5.2f %5.2f %11u %9u %10u %5u %10u %15u %9u %14u %18u %11u "
      "%11u %6u %5u %5u %17u %8.2f\n",
      chip.name,
      ring,
      load.name,
      sum.megabits,
      sum.echoMegabits,
      sum.downMegabits,
      sum.dropped / n,
      sum.timeouts / n,
      sum.framesIn / n,
      sum.frames / n,
      sum.pureAcks / n,
      sum.windowUpdates / n,
      sum.txWaits / n,
      sum.sendOkWaits / n,
      sum.leftToNext / n,
      sum.chainsCut / n,
      sum.chainCuts / n,
      sum.echoAckSteps[0] / n,
      sum.echoAckSteps[1] / n,
      sum.echoAckSteps[2] / n,
      sum.clientPureAcks / n,
      sum.slowest);
}

}   // namespace NetSim::SharedRing

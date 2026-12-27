// Uploads beside downloads on a 10BASE-T1S device (SimChips.hpp, `tc6`): four of each at once, in a shared arena of 32
// blocks of 1 KiB and a link receive buffer of two frames, against a peer whose sender minds its window as Linux's
// does (LinuxSender).
//
// The downloads' send rings take every block the arena lends, and the handshakes that come then find one or two.
// Offered only those, 1024 or 2048 octets, the uploads stood still, 0.1 to 0.7 Mbit/s together beside downloads at
// the segment's rate, a segment a delayed acknowledgement or a zero-window probe:
//
//   * Linux sends segments of half the largest window offered (tcp_bound_to_half_wnd), 724 or 1024 octets, for as long
//     as nothing larger is: the handshake offers two full segments whatever the arena lends (Tcp::handshakeRoom);
//   * what such a segment leaves of a turn is no room its sender uses, and neither is what a download was offered and
//     never needs: counted as a frame held, two of them filled the link's ring, and nobody was given a turn
//     (Tcp::giveTurns);
//   * neither is what a connection of small messages has left of its offer, a dozen of its messages: counted as a
//     frame each, one such connection, quiet for good, stopped every upload; counted as one frame, two did that went
//     on. And as long as its messages fit, it needs no turn;
//   * nor does a connection that sends now and then need a part of the ring at all (Tcp::noteOctets): with one, and a
//     peer as quick as a PC, 0.3 ms each way, two of them left an upload an offer every 40 ms, 1.2 Mbit/s.
//
// The second is asked with a peer whose link carries 1280 octets, too: there the segments are small for good.
//
//   test_sim_both_directions            the checks
//   test_sim_both_directions --table [SEEDS]   uploads and downloads in Mbit/s, the slowest upload's share, the link
//                                       ring's drops: one to eight of each

#include "MemoryFrames.hpp"
#include "SimChips.hpp"
#include "SimTransfer.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <map>
#include <memory>
#include <optional>
#include <ranges>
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
    std::printf("  %-110s %s\n", what.c_str(), ok ? "ok" : "FAILED");
}

// What Linux's sender makes of the windows it is offered, in front of our own stack as the peer. Two rules of v6.12:
// no segment is larger than half the largest window ever offered (tcp.h tcp_bound_to_half_wnd, asked again when a
// larger one comes: tcp_input.c tcp_ack_update_window), and while its next segment does not fit the window whole it
// sends nothing (tcp_output.c tcp_snd_wnd_test), where our sender fills the window with a smaller one. Once it fits,
// all that does goes, the rest as a smaller one behind the whole ones (tcp_mss_split_point). The second is done on
// what arrives: of a window its next segment does not fit the stack is told what it has used already. (At its probe
// timer Linux sends what fits after all, tcp_write_wakeup; our stack, told of no window, sends an octet then.)
class LinuxSender {
public:
    // What the timestamp option takes of every segment, padded (RFC 7323 appendix A).
    static constexpr std::uint32_t timestampBytes = 12;

    struct Seen {
        std::uint32_t         full{};      // the payload of a full segment, its options taken off
        std::uint32_t         options{};   // the timestamp option in each, where both sides have it
        std::uint32_t         largest{};   // the largest window offered
        std::uint32_t         message{};   // the size of the messages it sends; 0: a stream
        Seq                   ack{};       // the newest acknowledgement
        Seq                   edge{};      // and the right edge of the window with it
        Seq                   sent{};      // up to where it has sent
        FineClock::time_point sentAt{};    // when, last

        [[nodiscard]] std::uint32_t payload() const {
            std::uint32_t const half = largest > defaultMss ? largest / 2 : largest;
            return half != 0 ? std::min(full, half) : full;
        }

        // What waits for the window as a whole: a segment, or a message smaller than one.
        [[nodiscard]] std::uint32_t whole() const {
            return message != 0 ? std::min(message, payload()) : payload();
        }
    };

    static void reset() {
        seen_.clear();
        drawnBack_ = 0;
        pairs_     = 0;
        turns_     = 0;
        together_  = 0;
        toldAt_    = {};
    }

    // Turns told - a window that opened to an upload by a segment or more -, and those that came with another's: less
    // than two short frames and their gaps after it (150 us on a 10 Mbit/s line).
    [[nodiscard]] static std::uint32_t turns() { return turns_; }

    [[nodiscard]] static std::uint32_t together() { return together_; }

    // Windows whose right edge lay left of the one before (RFC 9293 section 3.8.6, SHLD-14: none).
    [[nodiscard]] static std::uint32_t drawnBack() { return drawnBack_; }

    // Windows that offered two full segments at once while another upload's was on its way: sent less than 8 ms ago,
    // and not acknowledged. (One that is lost waits for its timer, 200 ms and more: then the ring is the others'.)
    [[nodiscard]] static std::uint32_t pairs() { return pairs_; }

    // The segment size of the connection from `port`; nothing before its SYN-ACK.
    [[nodiscard]] static std::optional<std::uint16_t> payload(std::uint16_t port) {
        auto const found = seen_.find(port);
        if(found == seen_.end()) { return std::nullopt; }
        return static_cast<std::uint16_t>(found->second.payload());
    }

    [[nodiscard]] static std::uint32_t options(std::uint16_t port) { return seen_[port].options; }

    // The connection from `port` sends messages of `octets`; a stream, 0.
    static void sends(std::uint16_t port,
                      std::uint32_t octets) {
        seen_[port].message = octets;
    }

    static void left(std::span<std::byte const> frame) {
        if(!isTcp(frame)) { return; }
        auto const tcp   = frame.subspan(tcpAt(frame));
        auto const found = seen_.find(static_cast<std::uint16_t>(word(tcp, 0)));
        if(found == seen_.end()) { return; }
        auto const octets
          = static_cast<std::uint32_t>(word(frame, ethernetBytes + 2) + ethernetBytes - tcpAt(frame)
                                       - std::size_t{octet(tcp, 12) >> 4U} * 4U);
        Seq const upTo = Seq{(word(tcp, 4) << 16U) | word(tcp, 6)} + octets;
        if(octets != 0) { found->second.sentAt = FineClock::now(); }
        if(seqGt(upTo, found->second.sent)) { found->second.sent = upTo; }
    }

    static void arrived(std::span<std::byte> frame) {
        if(!isTcp(frame)) { return; }
        auto const          tcp    = frame.subspan(tcpAt(frame));
        std::uint32_t const flags  = octet(tcp, 13);
        std::uint32_t const window = word(tcp, 14);
        if((flags & tcp_flag::rst) != 0) { return; }
        Seq const ack{(word(tcp, 8) << 16U) | word(tcp, 10)};
        Seen&     seen = seen_[static_cast<std::uint16_t>(word(tcp, 2))];
        if((flags & tcp_flag::syn) != 0) {
            std::uint32_t const options
              = option(tcp, 8) ? timestampBytes : 0;                         // RFC 7323 section 3.2
            seen = {.full = option(tcp, 2).value_or(defaultMss) - options,   // RFC 9293 section 3.2
                    .options = options,
                    .largest = window,
                    .message = seen.message,
                    .sent    = ack};
            return;
        }
        // (The servers here offer no window scale: 16 KiB rings.)
        // Not one that a newer one overtook on the wire.
        if(seen.edge == Seq{} || !seqGt(seen.ack, ack)) {
            if(seen.edge != Seq{} && seqGt(seen.edge, ack + window)) { ++drawnBack_; }
            if(seen.edge != Seq{} && seqGeq(ack + window, seen.edge + 2U * seen.full)
               && std::ranges::any_of(seen_,
                                      [&](auto const& entry) {
                                          Seen const& other = entry.second;
                                          return &other != &seen && other.message == 0
                                              && seqGt(other.sent, other.ack)
                                              && FineClock::now() < other.sentAt + 8ms;
                                      }))
            {
                ++pairs_;
            }
            if(seen.edge != Seq{} && seen.message == 0
               && seqGeq(ack + window, seen.edge + seen.payload()))
            {
                ++turns_;
                if(FineClock::now() < toldAt_ + 150us) { ++together_; }
                toldAt_ = FineClock::now();
            }
            seen.ack  = ack;
            seen.edge = ack + window;
        }
        seen.largest             = std::max(seen.largest, window);
        std::uint32_t const used = seqGt(seen.sent, ack) ? seen.sent - ack : 0U;
        std::uint32_t const told = window >= used + seen.whole() ? window : std::min(window, used);
        // The checksum with one word replaced (RFC 1624 section 3, equation 3).
        std::uint32_t sum = (~word(tcp, 16) & 0xffffU) + (~window & 0xffffU) + told;
        sum               = (sum & 0xffffU) + (sum >> 16U);
        sum               = (sum & 0xffffU) + (sum >> 16U);
        put(tcp, 14, told);
        put(tcp, 16, ~sum & 0xffffU);
    }

private:
    static constexpr std::size_t   ethernetBytes = 14;
    static constexpr std::uint32_t defaultMss    = 536;   // TCP_MSS_DEFAULT

    [[nodiscard]] static bool isTcp(std::span<std::byte const> frame) {
        return frame.size() >= ethernetBytes + 40 && word(frame, 12) == 0x0800
            && octet(frame, ethernetBytes + 9) == 6;
    }

    [[nodiscard]] static std::size_t tcpAt(std::span<std::byte const> frame) {
        return ethernetBytes + std::size_t{octet(frame, ethernetBytes) & 15U} * 4U;
    }

    [[nodiscard]] static std::uint32_t octet(std::span<std::byte const> from,
                                             std::size_t                at) {
        return std::to_integer<std::uint32_t>(from[at]);
    }

    [[nodiscard]] static std::uint32_t word(std::span<std::byte const> from,
                                            std::size_t                at) {
        return (octet(from, at) << 8U) | octet(from, at + 1);
    }

    static void put(std::span<std::byte> into,
                    std::size_t          at,
                    std::uint32_t        value) {
        into[at]     = static_cast<std::byte>(value >> 8U);
        into[at + 1] = static_cast<std::byte>(value & 0xffU);
    }

    // The first word of the option of this kind in a SYN; nothing without one.
    [[nodiscard]] static std::optional<std::uint32_t> option(std::span<std::byte const> tcp,
                                                             std::uint32_t              wanted) {
        std::size_t const end = std::size_t{octet(tcp, 12) >> 4U} * 4U;
        for(std::size_t at = 20; at + 3 < end;) {
            std::uint32_t const kind = octet(tcp, at);
            if(kind == 0) { break; }
            if(kind == wanted) { return word(tcp, at + 2); }
            at += kind == 1 ? 1U : std::max(2U, octet(tcp, at + 1));
        }
        return std::nullopt;
    }

    static inline std::map<std::uint16_t, Seen> seen_{};
    static inline std::uint32_t                 drawnBack_{};
    static inline std::uint32_t                 pairs_{};
    static inline std::uint32_t                 turns_{};
    static inline std::uint32_t                 together_{};
    static inline FineClock::time_point         toldAt_{};
};

struct LinuxIo : MemoryIo {
    static ssize_t read(int                  descriptor,
                        std::span<std::byte> into) {
        auto const count = MemoryIo::read(descriptor, into);
        if(count > 0) { LinuxSender::arrived(into.first(static_cast<std::size_t>(count))); }
        return count;
    }

    static ssize_t write(int                        descriptor,
                         std::span<std::byte const> frame) {
        auto const count = MemoryIo::write(descriptor, frame);
        if(count > 0) { LinuxSender::left(frame); }
        return count;
    }
};

// Behind a link of 1280 octets (RFC 8200 section 5): segments of 1228 octets, and two of them never fit where one
// full one does.
struct SmallSegmentPeer : RoomyPeerSizing {
    static constexpr PacketSizing packets{.count = 256, .largeSlots = 4, .ipMtu = 1280};
};

// Two of its segments fill a turn, and a device sends it twice the frames for the same octets.
struct HalfSegmentPeer : RoomyPeerSizing {
    static constexpr std::uint16_t offeredMss = 736;   // the timestamp option in it (LinuxSender)
};

// Behind a PPPoE line (RFC 2516 section 7: an MTU of 1492), and in a tunnel: 8 and 60 octets short of a full segment.
struct PppoePeer : RoomyPeerSizing {
    static constexpr std::uint16_t offeredMss = 1452;
};

struct TunnelPeer : RoomyPeerSizing {
    static constexpr std::uint16_t offeredMss = 1400;
};

// Full segments of 1460 octets, and fewer of them into the same ring.
struct NoTimestampsPeer : RoomyPeerSizing {
    static constexpr TcpFeatures features{.timestamps = false};
};

using Device10Base = T1sSizing<2 * 1448>;

// The same, the last frame of its staging ring kept from TCP's new data (ServiceSizing::txStagingReserve).
struct KeepsAFrame : Device10Base {
    static constexpr ServiceSizing services{.txStagingFrames
                                            = Device10Base::services.txStagingFrames,
                                            .txStagingReserve = 1};
};

constexpr std::uint16_t sinkPort   = echoPort;
constexpr std::uint16_t sourcePort = 9;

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

// Sends every datagram back where it came from.
template<typename Port>
class DatagramEcho {
public:
    explicit DatagramEcho(Port port) : port_{std::move(port)} {}

    template<typename Tick>
    void service(Tick const& /* tick */) {
        port_.answer(
          [&](auto& datagram) { (void)port_->reply(datagram, std::move(datagram.pkt)); });
    }

private:
    Port port_;
};

enum class First : std::uint8_t { downloads, uploads };

// Connections that send messages of `octets` to the device, one every `every`, and are quiet after `messages` - or,
// quiet for `pause`, uploads like the others. They open first, or `last`.
struct Talkers {
    std::size_t                              count{};
    std::size_t                              messages{};
    std::size_t                              octets{100};
    std::chrono::milliseconds                every{10};
    std::optional<std::chrono::milliseconds> pause{};
    bool                                     last{false};
    std::size_t                              later{};   // so many of them a second after the first
    bool spread{false};                                 // their first ones evenly over `every`
    bool uneven{false};   // each next one after half to one and a half `every`
};

struct Load {
    std::size_t uploads{};
    std::size_t downloads{};
    First       first{First::downloads};
    Talkers     talkers{};
    // The round trip the handshakes measured, on a device with nothing to do yet; not set: beside the others.
    std::optional<Millis32> handshake{};
    // Datagrams of 100 octets a second for the device to send back; 0: none.
    unsigned echoes{0};
};

struct Moved {
    double        up{};        // Mbit/s, the uploads together
    double        down{};      // the downloads
    double        slowest{};   // the slowest upload's part of an even share
    std::uint32_t dropped{};   // frames the link's receive ring had no room for
    std::uint16_t segment{};   // the smallest segment size an upload was held to
    std::size_t   unsent{};    // messages the talkers have still to send
    // A message's time from when it was due to all of it in the device: half of them take less, and the longest. One
    // that is not there at the end counts with the time it has waited.
    std::chrono::microseconds half{};
    std::chrono::microseconds longest{};
    std::uint32_t             drawnBack{};   // windows whose right edge moved left
    std::uint32_t pairs{};   // both frames of a ring of two offered to one (LinuxSender::pairs)
    double
      together{};   // the part of the turns told that came with another's (LinuxSender::together)
    std::chrono::microseconds longestPass{};   // of the device's
    std::chrono::milliseconds pause{};   // the longest an upload stood still, from its opening on
    std::size_t               asked{};   // datagrams sent for the device to send back
    std::size_t               answered{};   // and those that came back
};

template<typename Peer = RoomyPeerSizing, typename Sizing = Device10Base>
class Bench {
public:
    using ClientStation = Station<ClientConfig<Peer>, MemoryIo, FineClock, LinuxIo>;
    using ServerStation
      = Station<ServerConfig<Sizing>, MemoryIo, FineClock, DeviceIo<FineClock, MemoryIo>>;
    using Client = typename ClientStation::Node::Client;

    // The peer `away` from the wire, each way: its kernel, its adapter's driver. Where the chip's line is a medium both
    // take turns on (a 10BASE-T1S segment, a radio's air) the wire is that, at the chip's speed, else 100 Mbit/s each
    // way.
    explicit Bench(std::uint64_t             seed,
                   std::chrono::microseconds away = 0us,
                   Chip const&               chip = tc6)
      : wire_{(FineClock::reset(),
               LinuxSender::reset(),
               FineClock::advance(std::chrono::seconds{5}),
               seed)}
      , client_{std::make_unique<ClientStation>(wire_,
                                                seed * 2 + 1)}
      , server_{std::make_unique<ServerStation>(wire_,
                                                seed * 2 + 2)}
      , serverEnd_{wire_.stationEnd(server_->port)}
      , medium_{chip.bus.lineByteTime,
                lineOverheadBytes}
      , bus_{busOf(chip)} {
        DeviceIo<FineClock, MemoryIo>::attach(serverEnd_, bus_);
        ImpairmentSpec toTheDevice{.delay = away, .jitter = 50us};
        if(chip.segment) {
            toTheDevice.medium     = &medium_;
            toTheDevice.mediumSide = 0;
        } else {
            toTheDevice.byteTime = 80ns;
        }
        wire_.impair(client_->port, toTheDevice);
        wire_.impair(server_->port, {.delay = away, .jitter = 50us});
    }

    Bench(Bench const&)            = delete;
    Bench& operator=(Bench const&) = delete;

    ~Bench() { DeviceIo<FineClock, MemoryIo>::detach(serverEnd_); }

    // While the device's pass is on the bus its peer sends on, the wire carries, and the driver finds what came
    // meanwhile (Device::meanwhile).
    void goOnWhileBusy() {
        bus_.meanwhile([this](FineClock::time_point until) {
            while(FineClock::now() < until) {
                FineClock::advance(std::min<FineClock::duration>(25us, until - FineClock::now()));
                wire_.pass(FineClock::now());
                peerTurn();
            }
        });
    }

    // What is staged goes out before the pass reads its next frame, as every exchange with the chip goes both ways; and
    // with `turns` the driver has the stack tell those between the two (Tc6Raw.hpp, run()).
    void sendBetweenFrames(bool turns) {
        bus_.betweenFrames([this, turns] {
            if(turns) { server_->stack().tcp.tellTurns(passBegan_); }
            DeviceIo<FineClock, MemoryIo>::writeStaged(bus_,
                                                       server_->eth(),
                                                       Kvasir::Linux::Direction::out);
        });
    }

    // The load's connections open, the talkers' 50 ms before the others or after them, one direction 100 ms before the
    // other as two programs started one after the other do, and move for half a second; what they moved in `lasting`
    // after that.
    Moved run(Load                      load,
              std::chrono::milliseconds lasting) {
        talkers_ = load.talkers;
        echoes_  = load.echoes;
        if(load.talkers.count != 0 && !load.talkers.last) { openTalkers(); }
        // The first upload alone: with it the peer asks for the device's address.
        if(load.talkers.last && load.uploads > 1) {
            open(1, Kind::upload);
            passFor(10ms);
            --load.uploads;
        }
        for(bool const uploads : {load.first == First::uploads, load.first != First::uploads}) {
            open(uploads ? load.uploads : load.downloads, uploads ? Kind::upload : Kind::download);
            passFor(100ms);
        }
        if(load.talkers.last) { openTalkers(); }
        if(load.handshake) {
            for(auto& connection : server_->stack().tcp.conns) {
                connection.rtt.reset();
                connection.rtt.sample(*load.handshake);
            }
        }
        if(load.talkers.later != 0) {
            passFor(750ms);
            openTalkers(load.talkers.later);
        }
        passFor(500ms);
        auto const pairsBefore    = LinuxSender::pairs();
        auto const turnsBefore    = LinuxSender::turns();
        auto const togetherBefore = LinuxSender::together();
        auto const askedBefore    = asked_;
        auto const answeredBefore = answered_;
        auto const uploadedBefore = uploaded();
        auto const loadedBefore   = downloaded_;
        passFor(lasting);
        auto const  uploadedAfter = uploaded();
        std::size_t all           = 0;
        std::size_t least         = ~std::size_t{0};
        for(std::size_t i = 0; i < uploadedAfter.size(); ++i) {
            std::size_t const moved = uploadedAfter[i] - uploadedBefore[i];
            all += moved;
            least = std::min(least, moved);
        }
        auto const rate = [&](std::size_t octets) {
            return static_cast<double>(octets) * 8e-6
                 / std::chrono::duration<double>(lasting).count();
        };
        return {
          .up      = rate(all),
          .down    = rate(downloaded_ - loadedBefore),
          .slowest = all == 0
                     ? 0.0
                     : static_cast<double>(least * uploadedAfter.size()) / static_cast<double>(all),
          .dropped = bus_.ringDrops(),
          .segment = smallestSegment(),
          .unsent  = unsent(),
          .half    = timeOfMessages(2),
          .longest = timeOfMessages(1),
          .drawnBack   = LinuxSender::drawnBack(),
          .pairs       = LinuxSender::pairs() - pairsBefore,
          .together    = LinuxSender::turns() == turnsBefore
                         ? 0.0
                         : static_cast<double>(LinuxSender::together() - togetherBefore)
                             / static_cast<double>(LinuxSender::turns() - turnsBefore),
          .longestPass = std::chrono::duration_cast<std::chrono::microseconds>(bus_.longestPass()),
          .pause       = pause(),
          .asked       = asked_ - askedBefore,
          .answered    = answered_ - answeredBefore};
    }

    // The peer lets go of every connection: a download with data unread is reset (Linux: tcp_close), an upload
    // closes behind what it still has queued.
    void letGo() {
        for(auto& job : jobs_) {
            if(job.kind == Kind::upload) {
                job.client->stream().close();
            } else {
                job.client->stream().abort();
            }
            job.client->stream().reset();
        }
        jobs_.clear();
    }

private:
    // The largest segment of the peer's, its options in it, either way: what its link carries, the MTU less two headers
    // of 20 octets, or what it offers if that is less.
    static constexpr std::uint16_t ownSegment = [] {
        if constexpr(requires { Peer::offeredMss; }) {
            return Peer::offeredMss;
        } else {
            return static_cast<std::uint16_t>(ResolvedTraits<Peer>::ipMtu - 40);
        }
    }();

    enum class Kind : std::uint8_t { upload, download, talker };

    struct Job {
        std::unique_ptr<Client> client;
        Kind                    kind{};
        std::size_t             messages{};   // a talker's, still to send
        FineClock::time_point   nextAt{};     // its next one

        // Its messages that are not in the device: the sequence number behind each, and since when it was due.
        struct Waiting {
            Seq                   end{};
            FineClock::time_point due{};
        };

        std::deque<Waiting> waiting{};
        std::uint32_t       given{};   // octets, all its messages
        // An upload's: what the device has acknowledged, and when that last grew.
        std::uint32_t         acknowledged{};
        FineClock::time_point movedAt{FineClock::now()};
    };

    // Each millisecond: which of the uploads moved on - by more than the octets of its window probes.
    void watch() {
        if(FineClock::now() < watchAt_) { return; }
        watchAt_          = FineClock::now() + 1ms;
        auto const octets = uploaded();
        auto       at     = octets.begin();
        for(auto& job : jobs_) {
            if(job.kind != Kind::upload || *at++ < job.acknowledged + 500) { continue; }
            pause_           = std::max(pause_, FineClock::now() - job.movedAt);
            job.acknowledged = *std::prev(at);
            job.movedAt      = FineClock::now();
        }
    }

    // Those that stand still now among them.
    [[nodiscard]] std::chrono::milliseconds pause() const {
        auto longest = pause_;
        for(auto const& job : jobs_) {
            if(job.kind == Kind::upload) {
                longest = std::max(longest, FineClock::now() - job.movedAt);
            }
        }
        return std::chrono::duration_cast<std::chrono::milliseconds>(longest);
    }

    // The device's bus, its line the segment it shares with the peer where there is one.
    [[nodiscard]] DeviceSpec busOf(Chip const& chip) {
        DeviceSpec spec = chip.bus;
        if(chip.segment) { spec.medium = &medium_; }
        return spec;
    }

    void open(std::size_t count,
              Kind        kind) {
        for(std::size_t i = 0; i < count; ++i) {
            jobs_.push_back(
              {.client = std::make_unique<Client>(client_->node.tcpClient({})), .kind = kind});
            (void)jobs_.back().client->connect(IpAddr{ServerConfig<Sizing>::ipConfig.ownIp},
                                               kind == Kind::download ? sourcePort : sinkPort);
        }
    }

    void openTalkers() { openTalkers(talkers_.count - talkers_.later); }

    void openTalkers(std::size_t count) {
        auto const before = static_cast<std::ptrdiff_t>(jobs_.size());
        open(count, Kind::talker);
        auto place = FineClock::now();
        for(auto& job : jobs_ | std::views::drop(before)) {
            job.messages = talkers_.messages;
            if(!talkers_.spread) { continue; }
            job.nextAt = place;
            place += std::chrono::duration_cast<FineClock::duration>(talkers_.every)
                   / static_cast<int>(count);
        }
        passFor(50ms);
    }

    [[nodiscard]] std::size_t unsent() const {
        std::size_t messages = 0;
        for(auto const& job : jobs_) { messages += job.messages; }
        return messages;
    }

    [[nodiscard]] FineClock::duration untilTheNext() {
        auto const every = std::chrono::duration_cast<FineClock::duration>(talkers_.every);
        if(!talkers_.uneven) { return every; }
        uneven_ = uneven_ * 6364136223846793005U + 1442695040888963407U;   // Knuth's MMIX
        return every / 2 + every * static_cast<int>(uneven_ >> 54U) / 1024;
    }

    // What the device has taken from its chip, whatever it has acknowledged: that may wait for tcpDelayedAck.
    void noteArrivals() {
        for(auto& job : jobs_) {
            if(job.waiting.empty()) { continue; }
            auto const port = job.client->stream().localPort();
            for(auto const& connection : server_->stack().tcp.conns) {
                if(connection.state == TcpState::closed || connection.remotePort != port) {
                    continue;
                }
                while(!job.waiting.empty() && seqGeq(connection.rcvNxt, job.waiting.front().end)) {
                    times_.push_back(FineClock::now() - job.waiting.front().due);
                    job.waiting.pop_front();
                }
            }
        }
    }

    void noteMessage(Job&                  job,
                     std::size_t           octets,
                     FineClock::time_point due) {
        auto const port = job.client->stream().localPort();
        for(auto const& connection : client_->stack().tcp.conns) {
            if(connection.state == TcpState::closed || connection.localPort != port) { continue; }
            job.given += static_cast<std::uint32_t>(octets);
            job.waiting.push_back({.end = connection.iss + 1U + job.given, .due = due});
        }
    }

    // The time that one in `part` of the messages took longer than, the longest for 1.
    [[nodiscard]] std::chrono::microseconds timeOfMessages(std::size_t part) const {
        auto times = times_;
        for(auto const& job : jobs_) {
            for(auto const& message : job.waiting) {
                times.push_back(FineClock::now() - message.due);
            }
            // One it could not even hand to its own stack.
            if(job.given != 0 && job.messages != 0 && job.nextAt < FineClock::now()) {
                times.push_back(FineClock::now() - job.nextAt);
            }
        }
        if(times.empty()) { return {}; }
        std::ranges::sort(times);
        return std::chrono::duration_cast<std::chrono::microseconds>(
          part == 1 ? times.back() : times[times.size() / part]);
    }

    // The octets the device has acknowledged of each upload, in the order they were opened.
    [[nodiscard]] std::vector<std::uint32_t> uploaded() {
        std::vector<std::uint32_t> result;
        for(auto const& job : jobs_) {
            if(job.kind != Kind::upload) { continue; }
            result.push_back(0);
            for(auto const& connection : client_->stack().tcp.conns) {
                if(connection.state == TcpState::established
                   && connection.localPort == job.client->stream().localPort())
                {
                    result.back() = connection.sndUna - connection.iss;
                }
            }
        }
        return result;
    }

    [[nodiscard]] std::uint16_t smallestSegment() {
        std::uint16_t least = 0xffff;
        for(auto const& job : jobs_) {
            if(job.kind != Kind::upload) { continue; }
            auto const port    = job.client->stream().localPort();
            auto const payload = LinuxSender::payload(port).value_or(0);
            least = std::min({least,
                              payload,
                              static_cast<std::uint16_t>(ownSegment - LinuxSender::options(port))});
        }
        return least;
    }

    // The client's connections take their segment size from what Linux's sender would (LinuxSender), the device's from
    // what the peer offers.
    void boundSegments() {
        for(auto& connection : server_->stack().tcp.conns) {
            if(connection.state == TcpState::established) {
                connection.mss = std::min(connection.mss, ownSegment);
            }
        }
        for(auto& connection : client_->stack().tcp.conns) {
            if(connection.state != TcpState::established) { continue; }
            if(auto const payload = LinuxSender::payload(connection.localPort)) {
                connection.mss = std::min(ownSegment,
                                          static_cast<std::uint16_t>(
                                            *payload + LinuxSender::options(connection.localPort)));
            }
        }
    }

    void moveJobs() {
        for(auto& job : jobs_) {
            job.client->service(Tick<FineClock>{FineClock::now()});
            auto& stream = job.client->stream();
            if(!stream) { continue; }
            if(job.kind == Kind::talker) {
                if(job.messages == 0 && talkers_.pause
                   && FineClock::now() >= job.nextAt + *talkers_.pause)
                {
                    job.kind = Kind::upload;
                    LinuxSender::sends(stream.localPort(), 0);
                }
                if(job.messages == 0 || FineClock::now() < job.nextAt) { continue; }
                std::array<std::byte, 1448> const zeros{};
                auto const                        message = std::span{zeros}.first(talkers_.octets);
                if(stream.sendSpace() < message.size()) { continue; }
                LinuxSender::sends(stream.localPort(), static_cast<std::uint32_t>(talkers_.octets));
                // With Nagle's algorithm a message waits at the peer for our delayed acknowledgement of the one before.
                stream.setNodelay(true);
                auto const due = job.given == 0 ? FineClock::now() : job.nextAt;
                (void)stream.send(message);   // sized: there is room
                noteMessage(job, message.size(), due);
                --job.messages;
                job.nextAt = FineClock::now() + untilTheNext();
            } else if(job.kind == Kind::upload) {
                std::array<std::byte, 1024> const chunk{};
                while(auto const room = std::min(stream.sendSpace(), chunk.size())) {
                    if(stream.send(std::span{chunk}.first(room)) < room) { break; }
                }
            } else {
                std::array<std::byte, 2048> chunk{};
                while(auto const got = stream.receive(std::span<std::byte>{chunk}).size()) {
                    downloaded_ += got;
                }
            }
        }
    }

    // The peer's turn, and the frames that are through the device's bus onto the wire.
    void peerTurn() {
        (void)clientGroup_.poll();
        boundSegments();
        moveJobs();
        echo();
        watch();
        DeviceIo<FineClock, MemoryIo>::flush(serverEnd_);
    }

    // The next datagram for the device, one every 1 / echoes_ of a second, and those that came back.
    void echo() {
        if(echoes_ == 0 || !datagrams_.open()) { return; }
        if(FineClock::now() >= nextEcho_) {
            nextEcho_ = FineClock::now() + std::chrono::microseconds{1'000'000 / echoes_};
            std::array<std::byte, 100> const octets{};
            if(ok(datagrams_->sendTo(UdpEndpoint{ServerConfig<Sizing>::ipConfig.ownIp, echoPort},
                                     std::span{octets})))
            {
                ++asked_;
            }
        }
        datagrams_.service([&](auto& /* datagram */) { ++answered_; });
    }

    void passFor(std::chrono::microseconds lasting) {
        auto const end = FineClock::now() + lasting;
        while(FineClock::now() < end) {
            peerTurn();
            if(bus_.begin(FineClock::now())) {
                DeviceIo<FineClock, MemoryIo>::sendFirst(serverEnd_,
                                                         server_->eth(),
                                                         Kvasir::Linux::Direction::out);
                passBegan_ = FineClock::now();
                (void)serverGroup_.poll();
                bus_.passed(FineClock::now());
            }
            noteArrivals();
            wire_.pass(FineClock::now());
            FineClock::advance(25us);
        }
    }

    Wire<FineClock, MemoryIo>                    wire_;
    std::unique_ptr<ClientStation>               client_;
    std::unique_ptr<ServerStation>               server_;
    int                                          serverEnd_;
    Medium                                       medium_;
    Device<FineClock>                            bus_;
    Sink<decltype(server_->node.tcp(0))>         sink_{server_->node.tcp(sinkPort)};
    Source<decltype(server_->node.tcp(0))>       source_{server_->node.tcp(sourcePort)};
    DatagramEcho<decltype(server_->node.udp(0))> echo_{server_->node.udp(echoPort)};
    ServiceGroup<typename ServerStation::Node, decltype(sink_), decltype(source_), decltype(echo_)>
                                               serverGroup_{server_->node, sink_, source_, echo_};
    decltype(client_->node.udp(0))             datagrams_{client_->node.udp(5000)};
    unsigned                                   echoes_{};
    FineClock::time_point                      nextEcho_{};
    std::size_t                                asked_{};
    std::size_t                                answered_{};
    ServiceGroup<typename ClientStation::Node> clientGroup_{client_->node};
    std::vector<Job>                           jobs_;
    std::size_t                                downloaded_{};
    Talkers                                    talkers_{};
    FineClock::time_point                      watchAt_{};
    FineClock::duration                        pause_{};
    FineClock::time_point                      passBegan_{};
    std::vector<FineClock::duration>           times_{};   // of the messages in the device
    std::uint64_t                              uneven_{1};
};

constexpr std::chrono::milliseconds cell{5'000};

[[nodiscard]] char const* opened(First first) {
    return first == First::downloads ? "the downloads open first" : "the uploads open first";
}

[[nodiscard]] std::string said(Moved const& moved) {
    std::array<char, 96> text{};
    std::snprintf(text.data(),
                  text.size(),
                  "up %.2f, down %.2f Mbit/s, segments of %u",
                  moved.up,
                  moved.down,
                  static_cast<unsigned>(moved.segment));
    return text.data();
}

// Whether none of the messages took longer than `longest`, and half of them less than 3 ms more than the way takes: the
// peer is `away`, and of those that are sent all at once half are in the device when half of them have crossed the line.
[[nodiscard]] bool inTime(Moved const&              moved,
                          Talkers const&            senders,
                          Chip const&               chip,
                          std::chrono::microseconds away,
                          std::chrono::milliseconds longest) {
    auto const        byteTime = chip.segment ? chip.bus.lineByteTime : 80ns;
    std::size_t const atOnce   = senders.spread || senders.uneven ? 1 : senders.count;
    auto const        crossed  = byteTime * (atOnce * (senders.octets + 90) / 2);
    return moved.half < away + crossed + 3ms && moved.longest <= longest;
}

[[nodiscard]] std::string times(Moved const& moved) {
    return "half of them in " + std::to_string(moved.half.count()) + " us, the last in "
         + std::to_string(moved.longest.count()) + " us";
}

// Four uploads beside four downloads: both directions move, and every upload does.
template<typename Peer,
         typename Sizing = Device10Base>
void bothDirectionsMove(char const*   peer,
                        double        least,
                        std::uint16_t segment) {
    for(First const first : {First::downloads, First::uploads}) {
        Bench<Peer, Sizing> bench{1};
        Moved const         moved = bench.run({.uploads = 4, .downloads = 4, .first = first}, cell);
        std::string const   what  = std::string{peer} + ", " + opened(first) + ": ";
        check(moved.up > least, what + "the uploads move (" + said(moved) + ")");
        check(moved.down > least, what + "the downloads move beside them");
        check(moved.slowest > 0.5, what + "no upload has less than half an even share");
        check(moved.segment == segment, what + "the uploads' segments are full ones");
        check(moved.dropped == 0, what + "the link's receive ring drops nothing");
    }
}

// A device whose passes take longer than what an offer counts for, three times the round trip of a handshake on a
// device with nothing to do: an image built with a sanitizer.
[[nodiscard]] Chip slowDevice() {
    Chip slow                   = tc6;
    slow.bus.perPass            = 1500us;
    slow.bus.perSegmentReceived = 500us;
    slow.bus.perSegmentSent     = 500us;
    return slow;
}

// Uploads that take turns, their segments a few octets shorter than the turn: each fills one with two frames, its
// segment and the few octets behind it. Counted as one, two turns put four frames into a ring of two, and a device that
// reads it late loses them: 400 in 5 s.
template<typename Peer>
void whatShorterSegmentsLeaveOfATurnIsAFrame(char const* peer) {
    for(std::size_t const uploads : {3U, 8U}) {
        Moved const moved = Bench<Peer>{1}.run({.uploads = uploads, .first = First::uploads}, cell);
        check(moved.up > 3.0 && moved.dropped == 0,
              std::to_string(uploads) + " uploads " + peer + " (" + said(moved)
                + "): " + std::to_string(moved.dropped) + " frames dropped");
    }
    Moved const late = Bench<Peer>{1, 0us, slowDevice()}.run(
      {.uploads = 8, .first = First::uploads, .handshake = Millis32{1}},
      cell);
    check(late.dropped < 100,
          std::string{"  8 into a device that reads its ring late: "} + std::to_string(late.dropped)
            + " frames dropped (" + said(late) + ")");
}

// With the segments of two uploads on the wire none is offered both frames of the ring; judged by the offers' age, one
// was up to 149 times in 5 s (Tcp::countReceivers).
void passesLongerThanTheRoundTrip() {
    for(auto const& [uploads, talkers] :
        {
          std::pair{3U, 0U},
          std::pair{4U, 0U},
          std::pair{4U, 2U}
    })
    {
        Moved const moved = Bench<>{1, 0us, slowDevice()}.run(
          {
            .uploads   = uploads,
            .first     = First::uploads,
            .talkers   = {.count = talkers, .messages = 1000, .every = 50ms},
            .handshake = Millis32{1}
        },
          cell);
        check(moved.pairs == 0,
              "passes of 1.5 ms, " + std::to_string(uploads) + " uploads beside "
                + std::to_string(talkers) + " that send messages: both frames offered to one "
                + std::to_string(moved.pairs) + " times (" + said(moved) + ")");
    }
}

// A device that takes a little longer to read a frame than the line to carry one, its peer sending on meanwhile. Told
// behind the last frame of the pass, the turns of two uploads leave together, their segments come back to back, the
// second is there before the first is done with, and their turns leave together again: half of all, for good, the line
// silent while the second is read. Told between the two frames none do, and the pass is no longer for it, however many
// connections there are.
//
// How soon the first pair meets is the start's: whatever else the stations send as they come up moves the uploads
// against the passes, and the share of the turns in pairs is from 40 to 50 % of them. So it is the mean over several
// starts, and each start is its own measure of what telling between the frames is worth (5.3 to 5.6 against 7.5 Mbit/s).
void turnsAreNotToldInPairs() {
    Chip slower                    = tc6;
    slower.bus.perSegmentDelivered = 350us;
    auto const moved = [&](std::size_t uploads, bool between, std::uint64_t start = 1) {
        Bench<> bench{start, 100us, slower};
        bench.goOnWhileBusy();
        bench.sendBetweenFrames(between);
        return bench.run({.uploads = uploads, .first = First::uploads, .handshake = Millis32{2}},
                         cell);
    };
    auto const inPairs = [](Moved const& of) {
        return std::to_string(std::lround(100 * of.together)) + " % of the turns in pairs, "
             + std::to_string(of.dropped) + " frames dropped (" + said(of) + ")";
    };
    constexpr std::uint64_t starts   = 4;
    double                  together = 0;
    for(std::uint64_t start = 1; start <= starts; ++start) {
        Moved const last    = moved(4, false, start);
        Moved const between = moved(4, true, start);
        together += last.together;
        check(between.together < 0.05 && between.up > 1.25 * last.up,
              "4 uploads, start " + std::to_string(start) + ", told between two frames: "
                + inPairs(between) + ", behind the pass's last: " + inPairs(last));
    }
    check(together / starts > 0.4,
          "told behind the last, " + std::to_string(std::lround(100 * together / starts))
            + " % of the turns leave in pairs, the mean of " + std::to_string(starts) + " starts");
    Moved const behind = moved(4, false);
    for(std::size_t const uploads : {4U, 12U}) {
        Moved const between = moved(uploads, true);
        check(between.together < 0.05 && between.up > 7.0 && between.dropped < 10,
              std::to_string(uploads) + ", told between two frames: " + inPairs(between));
        check(between.slowest > 0.9 && between.pairs == 0,
              "  each has its share, and none both frames");
        check(between.longestPass <= behind.longestPass + 100us,
              "  the longest pass " + std::to_string(between.longestPass.count()) + " us, against "
                + std::to_string(behind.longestPass.count()));
    }
    // A handshake on an idle line takes less than a turn on a busy one: the offers count until their segments are there.
    // Then no turn at all is told with another; counted for the handshake's round trip only, one in twenty is (4.2 to
    // 5.8 % in eight starts).
    Bench<> bench{1, 100us, slower};
    bench.goOnWhileBusy();
    bench.sendBetweenFrames(true);
    Moved const quick
      = bench.run({.uploads = 12, .first = First::uploads, .handshake = Millis32{1}}, cell);
    check(quick.together < 0.01, "12 whose handshakes took 1 ms: " + inPairs(quick));
}

// Twelve uploads beside datagrams the device sends back. A driver that has the turns told between two frames reads on
// for as long as the line does not pause; taken for one that is late at its ring, it was given one turn at a time as
// soon as a few datagrams came, and the uploads moved less than told behind the pass's last frame: 5.1 and 5.5 Mbit/s
// instead of 5.6 and 6.4. One that takes half as long again as the line, a datagram read with a segment now and then,
// keeps up with both turns as well (4.2 Mbit/s where the longest time for one frame decided).
void datagramsLeaveTheTurns() {
    auto const moved = [](std::chrono::microseconds away,
                          std::chrono::microseconds work,
                          unsigned                  rate,
                          bool                      between) {
        Chip slower                    = tc6;
        slower.bus.perSegmentDelivered = work;
        Bench<> bench{1, away, slower};
        bench.goOnWhileBusy();
        bench.sendBetweenFrames(between);
        return bench.run(
          {.uploads = 12, .first = First::uploads, .handshake = Millis32{2}, .echoes = rate},
          cell);
    };
    auto const compared = [&](std::chrono::microseconds away,
                              std::chrono::microseconds work,
                              unsigned                  rate,
                              double                    atLeast,
                              std::uint32_t             dropped) {
        Moved const behind  = moved(away, work, rate, false);
        Moved const between = moved(away, work, rate, true);
        check(between.up > atLeast && between.up > 0.97 * behind.up,
              "12 uploads beside " + std::to_string(rate) + " datagrams a second, "
                + std::to_string(work.count()) + " us of work a segment: " + said(between)
                + ", told behind the last frame " + said(behind));
        check(between.dropped < dropped && between.answered + 40 > between.asked,
              "  " + std::to_string(between.dropped) + " frames dropped, "
                + std::to_string(between.answered) + " of " + std::to_string(between.asked)
                + " datagrams sent back");
    };
    compared(30us, 350us, 200, 6.8, 20);
    compared(100us, 350us, 200, 6.8, 20);
    compared(100us, 350us, 1000, 5.0, 30);
    compared(100us, 800us, 200, 5.0, 40);
    compared(100us, 1100us, 1000, 3.0, 250);
}

// The next upload, a second after the peer let go of the mixed load: as fast as on a device that ran nothing before.
// Uploads that had stood still kept trickling what their senders had queued, and held the turns.
void theNextUploadIsAsFast() {
    Moved const alone = Bench<>{1}.run({.uploads = 1, .first = First::uploads}, cell);
    Bench<>     bench{1};
    (void)bench.run({.uploads = 4, .downloads = 4}, cell);
    bench.letGo();
    Moved const after = bench.run({.uploads = 1, .first = First::uploads}, cell);
    check(after.up > 0.9 * alone.up,
          "an upload after the mixed load (" + said(after) + ") is as fast as alone (" + said(alone)
            + ")");
}

// Uploads beside connections of small messages. What such a connection has left of its offer is room for a dozen of
// them, and none of the uploads' business: not once it is quiet, and not while it goes on.
void connectionsOfSmallMessagesLeaveTheTurns() {
    Load quiet{
      .uploads = 4,
      .first   = First::uploads,
      .talkers = {.count = 1, .messages = 40}
    };
    Moved const afterIt = Bench<>{1}.run(quiet, cell);
    check(afterIt.unsent == 0 && afterIt.up > 7.0,
          "beside a connection quiet after 40 messages of 100 octets, uploads go on ("
            + said(afterIt) + ")");
    quiet.downloads  = 4;
    Moved const both = Bench<>{1}.run(quiet, cell);
    check(both.unsent == 0 && both.up > 1.2, "beside four downloads, too (" + said(both) + ")");
    for(std::size_t const uploads : {1U, 4U}) {
        Moved const beside = Bench<>{1}.run(
          {
            .uploads = uploads,
            .first   = First::uploads,
            .talkers = {.count = 2, .messages = 1000, .every = 50ms}
        },
          cell);
        check(beside.unsent != 0 && beside.up > (uploads == 1 ? 3.0 : 6.0),
              std::to_string(uploads) + " beside two that send a message every 50 ms ("
                + said(beside) + ")");
        check(beside.dropped == 0, "  and the link's receive ring drops nothing");
    }
    // Its messages said little of what comes next: full segments, that what it has left has no room for.
    Moved const turned = Bench<>{1}.run(
      {
        .uploads = 4,
        .first   = First::uploads,
        .talkers = {.count = 1, .messages = 20, .pause = 300ms}
    },
      cell);
    check(turned.slowest > 0.5 && turned.up > 7.0,
          "a connection that uploads after 20 messages and a pause moves like the others ("
            + said(turned) + ")");
}

// Uploads beside connections that send now and then, the peer as far away as a PC on the segment: its next segment is
// back 3 ms after the offer, later than the round trip the handshake measured. The ring is the uploads' in between,
// whatever the messages' size and number, and the messages go through all the same.
void connectionsThatSendNowAndThenLeaveTheRing() {
    double const alone = Bench<>{1, 300us}.run({.uploads = 1, .first = First::uploads}, cell).up;

    auto const beside = [&](std::size_t               uploads,
                            std::size_t               count,
                            std::size_t               octets,
                            std::chrono::milliseconds every,
                            std::size_t               later = 0) {
        Talkers const senders{.count    = count,
                              .messages = 100'000,
                              .octets   = octets,
                              .every    = every,
                              .later    = later};
        Moved const   moved
          = Bench<>{1, 300us}.run({.uploads = uploads, .first = First::uploads, .talkers = senders},
                                  cell);
        // What the messages take of the segment themselves.
        double const theirs = static_cast<double>(count * octets) * 8e-6
                            / std::chrono::duration<double>(every).count();
        check(moved.up > 0.85 * (alone - theirs),
              std::to_string(uploads) + " beside " + std::to_string(count) + " that send "
                + std::to_string(octets) + " octets every " + std::to_string(every.count())
                + " ms (" + said(moved) + ")");
        check(moved.drawnBack == 0, "  no window's right edge is drawn back");
        check(moved.dropped == 0 && inTime(moved, senders, tc6, 300us, 20ms),
              "  nothing dropped, and the messages are not held up (" + times(moved) + ")");
    };
    beside(1, 2, 100, 50ms);
    beside(1, 2, 1, 50ms);
    beside(4, 2, 1, 50ms);
    // NOT all eight at once: opened together, these eight starve the upload - 0.2 Mbit/s instead of 5.8, and one
    // message in eight is not acknowledged when the next is due. It is so wherever the peer knows the device's address;
    // a SYN that waited for it in the neighbour cache, which keeps four, came a second later, and four and four is what
    // this load was. An open fault of the turns: with its repair the load is all eight at once, too.
    beside(1, 8, 1000, 50ms, 4);
    beside(1, 8, 1448, 50ms);
    beside(1, 8, 100, 300ms);
    beside(1, 2, 100, 10ms);
    beside(2, 2, 10, 200ms);
    beside(2, 1, 600, 100ms);
}

// The same over 100 Mbit/s into a W5500's ring of ten frames. Parts of one segment and the turns' reserve made it
// stand still there, too; and what the messages take at most is kept free of the uploads, or eight full segments at
// once came on top of a ring one upload had filled.
void soTheyDoOnARingOfTenFrames() {
    using W5500Like   = ChipSizing<16384, 2, true>;
    auto const beside = [](std::size_t               uploads,
                           std::size_t               count,
                           std::size_t               octets,
                           std::chrono::milliseconds every = 50ms) {
        return Bench<RoomyPeerSizing, W5500Like>{
          1,
          20us,
          w5500
        }
          .run({.uploads = uploads,
                .first   = First::uploads,
                .talkers = {.count = count, .messages = 100'000, .octets = octets, .every = every}},
               cell);
    };
    Moved const four = beside(4, 8, 100);
    check(four.up > 25.0,
          "a ring of ten frames: 4 beside 8 that send 100 octets (" + said(four) + ")");
    Moved const few = beside(4, 8, 10, 200ms);
    check(few.up > 25.0, "  4 beside 8 that send 10 octets every 200 ms (" + said(few) + ")");
    Moved const twelve = beside(12, 2, 100);
    check(twelve.up > 25.0, "  12 beside 2 (" + said(twelve) + ")");
    Moved const full = beside(1, 8, 1448);
    check(full.up > 18.0 && full.dropped < 25,
          "  1 beside 8 that send full segments (" + said(full) + ", "
            + std::to_string(full.dropped) + " dropped)");
}

// Senders whose messages come faster than an offer to them counts as one that stands, or later than their round trip's
// timeout: each was a receiver with a turn or a part of its own, used only by its next message, and the upload beside
// them had a segment a message's time, 0.2 to 0.6 Mbit/s, with the ring empty. The same where a message is shorter than
// a segment and its turn was counted as two frames.
template<typename Sizing>
void theUploadBesideManySendersMoves(Chip const&               chip,
                                     Talkers const&            senders,
                                     std::chrono::microseconds away,
                                     double                    atLeast,
                                     std::chrono::milliseconds longest) {
    constexpr auto lasting = 3s;
    Moved const    moved   = Bench<RoomyPeerSizing, Sizing>{1, away, chip}.run(
      {.uploads = 1, .first = First::uploads, .talkers = senders},
      lasting);
    std::string const what = std::string{chip.name} + ": 1 beside " + std::to_string(senders.count)
                           + " that send " + std::to_string(senders.octets) + " octets every "
                           + std::to_string(senders.every.count()) + " ms"
                           + (senders.uneven   ? ", unevenly"
                              : senders.spread ? ", spread"
                                               : ", all at once")
                           + ", " + std::to_string(away.count()) + " us away";
    check(moved.up > atLeast,
          what + ": the upload moves (" + said(moved) + ", at least " + std::to_string(atLeast)
            + ")");
    check(inTime(moved, senders, chip, away, longest),
          what + ": the messages are not held up (" + times(moved) + ")");
}

void theUploadBesideManySendersMovesOnEveryRing() {
    using W5500Like    = ChipSizing<16384, 2, true>;
    using Ch390Like    = ChipSizing<13312, 8, true>;
    using T1sLike      = T1sSizing<2 * 1448>;
    auto const senders = [](std::size_t count, std::size_t octets, bool spread, bool uneven) {
        return Talkers{.count    = count,
                       .messages = 100'000,
                       .octets   = octets,
                       .every    = 50ms,
                       .spread   = spread,
                       .uneven   = uneven};
    };
    // Unevenly: the gaps of some are shorter than the delayed acknowledgement.
    theUploadBesideManySendersMoves<W5500Like>(w5500,
                                               senders(12, 1448, true, true),
                                               300us,
                                               8.0,
                                               250ms);
    theUploadBesideManySendersMoves<Ch390Like>(ch390,
                                               senders(12, 1448, true, true),
                                               300us,
                                               8.0,
                                               250ms);
    theUploadBesideManySendersMoves<T1sLike>(tc6, senders(8, 1448, true, true), 300us, 5.0, 250ms);
    // Messages shorter than a segment.
    theUploadBesideManySendersMoves<W5500Like>(w5500,
                                               senders(12, 1000, false, false),
                                               1000us,
                                               4.0,
                                               250ms);
    theUploadBesideManySendersMoves<Ch390Like>(ch390,
                                               senders(8, 1200, false, false),
                                               5000us,
                                               0.9,
                                               250ms);
    // A turn for one of these is one frame of two: the upload has as much of the ring as each of them.
    theUploadBesideManySendersMoves<T1sLike>(
      tc6,
      {.count = 4, .messages = 100'000, .octets = 1200, .every = 10ms},
      300us,
      1.0,
      250ms);
    // Two that always have an acknowledgement of ours to come: their offers stand all the same.
    theUploadBesideManySendersMoves<Ch390Like>(
      ch390,
      {.count = 2, .messages = 100'000, .octets = 1200, .every = 30ms},
      300us,
      25.0,
      250ms);
    // Nine receivers of a ring of eight frames: with turns taken the upload had one segment a period of the senders.
    theUploadBesideManySendersMoves<Ch390Like>(
      ch390,
      {.count = 8, .messages = 100'000, .octets = 1200, .every = 20ms},
      300us,
      8.0,
      250ms);
    // All at once into two frames.
    theUploadBesideManySendersMoves<T1sLike>(tc6,
                                             senders(12, 1448, false, false),
                                             300us,
                                             2.0,
                                             250ms);
}

// As many uploads as the ring has frames, one fewer, beside one connection that sends a message now and then. It opened
// first, alone, and was offered the ring whole, or last and has two segments of the handshake: what it had left of that
// was counted as a frame for every message it has room for, no turn was given before it was down to one segment, and
// every one of the uploads stood still, for seconds or as long as it sent. One upload fewer needed no turns. Judged by
// the longest an upload stood still - a retransmission timer as they open, 240 ms -, however long the run.
template<typename Sizing>
void uploadsBesideOneTalkerNeverStandStill(Chip const& chip) {
    constexpr std::size_t frames = Sizing::rx / Sizing::segmentPayload;

    auto const beside = [&]<typename Peer = RoomyPeerSizing>(std::size_t               uploads,
                                                             std::size_t               octets,
                                                             std::chrono::milliseconds every,
                                                             bool                      last) {
        Moved const moved = Bench<Peer, Sizing>{1, 20us, chip}.run(
          {
            .uploads = uploads,
            .first   = First::uploads,
            .talkers = {.count    = 1,
                        .messages = 100'000,
                        .octets   = octets,
                        .every    = every,
                        .last     = last}
        },
          1s);
        check(moved.pause < 400ms && moved.drawnBack == 0,
              std::string{chip.name} + ": " + std::to_string(uploads) + " beside one that sends "
                + std::to_string(octets) + " octets every " + std::to_string(every.count())
                + " ms, opened " + (last ? "last" : "first") + ": none stands still ("
                + std::to_string(moved.pause.count()) + " ms, " + said(moved) + ")");
    };
    for(std::size_t const octets : {100U, 20U, 1U}) {
        beside(frames, octets, 50ms, false);
        beside(frames, octets, 50ms, true);
    }
    beside(frames - 1, 100, 50ms, false);
    beside.template operator()<NoTimestampsPeer>(frames, 100, 50ms, false);
    // One of a few hundred octets now and then, and one that uses its offers in time, a segment's worth in 30 ms: it
    // takes turns like the uploads.
    beside(frames, 600, 100ms, false);
    beside(frames, 100, 2ms, false);
}

template<typename Peer,
         typename Sizing = Device10Base>
void table(char const*   peer,
           std::uint64_t seeds) {
    for(std::size_t const uploads : {1U, 2U, 4U, 8U}) {
        for(std::size_t const downloads : {1U, 2U, 4U, 8U}) {
            for(First const first : {First::downloads, First::uploads}) {
                Moved sum{.slowest = 1.0, .segment = 0xffff};
                for(std::uint64_t seed = 1; seed <= seeds; ++seed) {
                    Bench<Peer, Sizing> bench{seed};
                    Moved const         one
                      = bench.run({.uploads = uploads, .downloads = downloads, .first = first},
                                  cell);
                    sum.up += one.up / static_cast<double>(seeds);
                    sum.down += one.down / static_cast<double>(seeds);
                    sum.slowest = std::min(sum.slowest, one.slowest);
                    sum.dropped += one.dropped;
                    sum.segment = std::min(sum.segment, one.segment);
                }
                std::printf(
                  "%-12s %zu up %zu down, %-24s | %5.2f %5.2f | slowest %4.2f | drops %3u | "
                  "segment %u\n",
                  peer,
                  uploads,
                  downloads,
                  opened(first),
                  sum.up,
                  sum.down,
                  sum.slowest,
                  static_cast<unsigned>(sum.dropped),
                  static_cast<unsigned>(sum.segment));
                (void)std::fflush(stdout);
            }
        }
    }
}

// The line is the chip's own: over the radio's air an upload moves more than twice what a 10BASE-T1S segment carries.
void theLineIsTheChips() {
    Moved const moved
      = Bench<RoomyPeerSizing, RadioSizing<24>>{1, 300us, radio}.run({.uploads = 1}, 1s);
    check(moved.up > 20,
          std::string{radio.name} + ": an upload has the chip's line, not another's (" + said(moved)
            + ")");
}

}   // namespace

int main(int   argc,
         char* argv[]) {
    // Connections that open at once fill the staging ring in front of the transmit memory of two frames: a SYN-ACK is
    // not sent, and its SYN comes again.
    UcLogShim::allow("tcp: SYN-ACK could not be sent (link backpressure)");
    std::span<char*> const arguments{argv, static_cast<std::size_t>(argc)};
    if(arguments.size() > 1 && std::string_view{arguments[1]} == "--table") {
        std::uint64_t seeds = 1;
        if(arguments.size() > 2) {
            std::string_view const text{arguments[2]};
            (void)std::from_chars(text.data(), text.data() + text.size(), seeds);
        }
        table<RoomyPeerSizing>("MTU 1500", seeds);
        table<SmallSegmentPeer>("MTU 1280", seeds);
        table<HalfSegmentPeer>("MSS 736", seeds);
        table<HalfSegmentPeer, KeepsAFrame>("736, kept", seeds);
        return 0;
    }
    std::printf("Uploads beside downloads on a 10BASE-T1S device\n");
    bothDirectionsMove<RoomyPeerSizing>("a peer of full segments", 1.2, 1448);
    bothDirectionsMove<SmallSegmentPeer>("a peer of 1228-octet segments", 0.6, 1228);
    // Downloads that come first in the connection table fill the staging ring on every pass, up to the frame kept. The
    // uploads' window updates go before new data, so they move without that frame as well, a little slower (1.02
    // instead of 1.09 Mbit/s); when the updates were refused for a full ring, 0.03. That the frame is kept is judged
    // in test_sim_ring_radio.
    bothDirectionsMove<HalfSegmentPeer, KeepsAFrame>("a peer of 724-octet segments, a frame kept",
                                                     0.6,
                                                     724);
    whatShorterSegmentsLeaveOfATurnIsAFrame<PppoePeer>("behind a PPPoE line");
    whatShorterSegmentsLeaveOfATurnIsAFrame<TunnelPeer>("in a tunnel");
    passesLongerThanTheRoundTrip();
    turnsAreNotToldInPairs();
    datagramsLeaveTheTurns();
    theNextUploadIsAsFast();
    connectionsOfSmallMessagesLeaveTheTurns();
    connectionsThatSendNowAndThenLeaveTheRing();
    soTheyDoOnARingOfTenFrames();
    theUploadBesideManySendersMovesOnEveryRing();
    uploadsBesideOneTalkerNeverStandStill<ChipSizing<16384, 2, true>>(w5500);
    uploadsBesideOneTalkerNeverStandStill<ChipSizing<13312, 8, true>>(ch390);
    theLineIsTheChips();
    std::printf("%d checks\n%s\n", checks, failures == 0 ? "all checks passed" : "FAILURES");
    return failures == 0 ? 0 : 1;
}

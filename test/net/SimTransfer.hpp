#pragma once
// The simulation's transfer: two stations on a Wire (SimNet.hpp), an echo service on one, clients on the other
// that send a stream in which every position has its own value, read it back and compare each byte. One function
// runs it and says how it ended (Outcome); the table of test_sim_tcp and the fuzz target fuzz_sim both call it.

#include "RtoAudit.hpp"
#include "SimNet.hpp"
#include "kvasir/Net/Handles.hpp"
#include "kvasir/Net/ServiceGroup.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace NetSim {

using namespace Kvasir::Net;
using namespace std::chrono_literals;
using NetFuzz::FuzzClock;

// The size of a small board's stack: a window of 4 KiB, eight segments that may wait out of order.
struct BoardSizing : BaseNetTraits {
    static constexpr TcpSizing     tcp{.connections = 4,
                                       .listeners   = 2,
                                       .rxBytes     = 4096,
                                       .txBytes     = 4096,
                                       .oooBlocks   = 8};
    static constexpr PacketSizing  packets{.count = 32, .largeSlots = 2};
    static constexpr UdpSizing     udp{.sockets = 4, .rxDatagrams = 4};
    static constexpr ServiceSizing services{.txStagingFrames = 16};
};

// Scarce: the size of a stack that shares one arena among its connections, at its scarcest - twenty connections,
// windows of 16 KiB, and for all their rings 32 blocks of 1 KiB, one of them kept for each of the first eight
// connections and four that a ring holding nothing can always have. A few connections at full speed want several
// times the arena: what one ring was promised another takes, and the receiver drops what it cannot store. (The same
// with blocks of 2 KiB and a window of ten segments is milder: what is held up waits shorter.)
struct ScarceSizing : BaseNetTraits {
    static constexpr TcpSizing     tcp{.connections                = 20,
                                       .listeners                  = 5,
                                       .rxBytes                    = 16384,
                                       .txBytes                    = 16384,
                                       .rxKeepPacketBytes          = 512,
                                       .rxChunks                   = 5,
                                       .oooBlocks                  = 8,
                                       .arenaBlocks                = 32,
                                       .arenaBlockBytes            = 1024,
                                       .arenaReservedBlocksPerConn = 1,
                                       .arenaReservingConnections  = 8,
                                       .arenaFloorBlocks           = 4};
    static constexpr PacketSizing  packets{.count = 32, .largeSlots = 2};
    static constexpr UdpSizing     udp{.sockets = 4, .rxDatagrams = 4};
    static constexpr ServiceSizing services{.txStagingFrames = 12};
    static constexpr TcpFeatures   features{.lossProbe = true};
};

// Room: a window of 64 KiB, so that forty segments are under way and a loss is followed by duplicate
// acknowledgements.
struct RoomySizing : BaseNetTraits {
    static constexpr TcpSizing     tcp{.connections = 4,
                                       .listeners   = 2,
                                       .rxBytes     = 65536,
                                       .txBytes     = 65536,
                                       .oooBlocks   = 64};
    static constexpr PacketSizing  packets{.count = 256, .largeSlots = 4};
    static constexpr UdpSizing     udp{.sockets = 4, .rxDatagrams = 4};
    static constexpr ServiceSizing services{.txStagingFrames = 64};
};

// A peer with room, as a Linux host is one: twenty connections, rings of 64 KiB each and no arena, sixty-four
// segments that may wait out of order, and the tail loss probe. Against it a scarce node holds its acknowledgement
// back as it would against the kernel (Size::scarceClient, Size::scarceServer); the peer here is our own stack,
// which takes such a hold's end for no reneging, where Linux counts TCPSACKReneging and sends everything in flight
// again: what these runs show of a hold's end is how often it comes, not what it costs.
struct RoomyPeerSizing : BaseNetTraits {
    static constexpr TcpSizing     tcp{.connections = 20,
                                       .listeners   = 5,
                                       .rxBytes     = 65536,
                                       .txBytes     = 65536,
                                       .oooBlocks   = 64};
    static constexpr PacketSizing  packets{.count = 256, .largeSlots = 4};
    static constexpr UdpSizing     udp{.sockets = 4, .rxDatagrams = 4};
    static constexpr ServiceSizing services{.txStagingFrames = 64};
    static constexpr TcpFeatures   features{.lossProbe = true};
};

template<typename Sizing>
struct ClientConfig {
    using Traits = ResolvedTraits<Sizing>;

    static constexpr MacAddress       mac      = "02:00:00:00:00:0a"_mac;
    static constexpr std::string_view hostname = "sim-client";
    static constexpr StaticIpConfig   ipConfig{"192.0.2.10"_ip,
                                               "192.0.2.1"_gateway,
                                               "255.255.255.0"_subnet_mask};
};

template<typename Sizing>
struct ServerConfig {
    using Traits = ResolvedTraits<Sizing>;

    static constexpr MacAddress       mac      = "02:00:00:00:00:0b"_mac;
    static constexpr std::string_view hostname = "sim-server";
    static constexpr StaticIpConfig   ipConfig{"192.0.2.20"_ip,
                                               "192.0.2.1"_gateway,
                                               "255.255.255.0"_subnet_mask};
};

constexpr std::uint16_t echoPort = 7;

// The server: everything it receives goes back.
template<typename Port>
class Echo {
public:
    explicit Echo(Port port) : port_{port} {}

    template<typename Tick>
    void service(Tick const& /* tick */) {
        port_.service([&](auto& connection) { (void)pipe(connection, connection); });
    }

private:
    Port port_;
};

template<typename Port>
Echo(Port) -> Echo<Port>;

// Byte `offset` of the stream of `seed`: every position its own value, so a byte lost, doubled or out of place
// shows at the first position it touches.
[[nodiscard]] constexpr std::byte streamByte(std::uint64_t seed,
                                             std::size_t   offset) {
    std::uint64_t z = seed + 0x9e3779b97f4a7c15ULL * (offset + 1);
    z               = (z ^ (z >> 29)) * 0xbf58476d1ce4e5b9ULL;
    return static_cast<std::byte>((z >> 32) & 0xff);
}

[[nodiscard]] constexpr std::string_view closeReasonName(TcpCloseReason reason) {
    switch(reason) {
    case TcpCloseReason::none:            return "none";
    case TcpCloseReason::peerFin:         return "peerFin";
    case TcpCloseReason::peerRst:         return "peerRst";
    case TcpCloseReason::refused:         return "refused";
    case TcpCloseReason::connectTimeout:  return "connectTimeout";
    case TcpCloseReason::retransmitLimit: return "retransmitLimit";
    case TcpCloseReason::keepalive:       return "keepalive";
    case TcpCloseReason::userTimeout:     return "userTimeout";
    case TcpCloseReason::finWait2:        return "finWait2";
    case TcpCloseReason::linkLost:        return "linkLost";
    case TcpCloseReason::addressLost:     return "addressLost";
    case TcpCloseReason::userAbort:       return "userAbort";
    }
    return "?";
}

// The client: connects, sends `total` bytes of the stream, reads them back and compares each, closes. It reads
// at most `readAPass` bytes a millisecond (zero: all there is) - a reader slower than the wire shuts its own
// window. `connectTimeout` bounds each handshake (TcpClient::Config; zero: the stack's own SYN budget). With
// `smallWrites` it writes once a millisecond, 64 to 300 octets (writeSize), with Nagle off (TCP_NODELAY, as a
// host's request/response client): each write leaves as a segment of its own, far under the MSS.
inline constexpr std::size_t smallWriteLeast = 64;
inline constexpr std::size_t smallWriteMost  = 300;

template<typename Node>
class Transfer {
public:
    using Client = typename Node::Client;
    using State  = typename Client::State;

    Transfer(Node&                     node,
             IpAddr                    server,
             std::size_t               total,
             std::size_t               readAPass,
             std::size_t               rounds,
             std::uint64_t             seed,
             std::chrono::milliseconds connectTimeout,
             bool                      smallWrites = false)
      : client_{node.tcpClient({.connectTimeout = connectTimeout})}
      , server_{server}
      , total_{total}
      , readAPass_{readAPass}
      , rounds_{rounds}
      , seed_{seed}
      , smallWrites_{smallWrites}
      , startedAt_{FuzzClock::now()}
      , started_{client_.connect(server_,
                                 echoPort)} {}

    // `reading`: whether the client takes what came back now (a late reader does not, for a while).
    template<typename Tick>
    void service(Tick const& tick,
                 bool        reading = true) {
        // No connection to be had for this round yet - every one of the stack's is in use or still closing:
        // ask again. (The first connect of a run has to succeed; started() says whether it did.)
        if(round_ != 0 && !started_) {
            ++askedAgain_;
            started_ = client_.connect(server_, echoPort);
            return;
        }
        // A round's bytes are back and its close is asked for: let go of the connection - the stack finishes
        // the close by itself, lingering included - and open the next at once.
        if(closing_ && round_ + 1 < rounds_) {
            ++round_;
            sent_     = 0;
            received_ = 0;
            closing_  = false;
            allBackAt_.reset();
            client_.reset();
            started_ = client_.connect(server_, echoPort);
            return;
        }
        auto& stream = client_.stream();
        if(stream && smallWrites_) {
            stream.setNodelay(true);
            // One write a millisecond, however often asked; one that does not fit waits whole for room.
            std::size_t const size = std::min(writeSize(seed_, writes_), total_ - sent_);
            if(sent_ < total_ && (!wroteOnce_ || tick.now != lastWrite_)
               && stream.sendSpace() >= size)
            {
                std::array<std::byte, smallWriteMost> chunk{};
                for(std::size_t i = 0; i < size; ++i) { chunk[i] = streamByte(seed_, sent_ + i); }
                sent_ += stream.send(std::span<std::byte const>{chunk}.first(size));
                ++writes_;
                wroteOnce_ = true;
                lastWrite_ = tick.now;
            }
        }
        if(stream) {
            while(!smallWrites_ && sent_ < total_) {
                std::array<std::byte, 1024> chunk{};
                std::size_t const           room
                  = std::min({stream.sendSpace(), chunk.size(), total_ - sent_});
                if(room == 0) { break; }
                for(std::size_t i = 0; i < room; ++i) { chunk[i] = streamByte(seed_, sent_ + i); }
                auto const taken = stream.send(std::span<std::byte const>{chunk}.first(room));
                sent_ += taken;
                if(taken < room) { break; }
            }
            // A slow reader takes its portion once a millisecond, however often it is asked.
            if(readAPass_ != 0 && (!readOnce_ || tick.now != lastRead_)) {
                readOnce_ = true;
                lastRead_ = tick.now;
                budget_   = readAPass_;
            }
            while(reading) {
                std::array<std::byte, 1024> chunk{};
                std::size_t const           want
                  = readAPass_ == 0 ? chunk.size() : std::min(chunk.size(), budget_);
                if(want == 0) { break; }
                auto const got = stream.receive(std::span<std::byte>{chunk}.first(want));
                if(got.empty()) { break; }
                if(readAPass_ != 0) { budget_ -= got.size(); }
                for(auto const value : got) {
                    if(received_ >= total_ || value != streamByte(seed_, received_)) {
                        if(!wrongAt_) { wrongAt_ = received_; }
                    }
                    ++received_;
                }
            }
            if(received_ >= total_ && !allBackAt_ && round_ + 1 == rounds_) {
                allBackAt_ = tick.now;
            }
            if(sent_ == total_ && received_ >= total_ && !closing_) {
                closing_ = true;
                client_.close();
            }
        }
        // The client looks at its connection only when nothing received is left unread: it gives an ended
        // connection back at once, with whatever was still queued in it.
        if(!stream || stream.available() == 0) { client_.service(tick); }
        if(client_.state() == State::failed && !failedAt_) { failedAt_ = tick.now; }
        if(!handshakeAt_
           && (client_.state() == State::established || client_.state() == State::closing
               || client_.state() == State::closed))
        {
            handshakeAt_ = tick.now;
        }
    }

    [[nodiscard]] bool started() const { return started_ || round_ != 0; }

    // Over, one way or the other.
    [[nodiscard]] bool ended() const {
        // Waiting for a connection to be had is not an end: the stack said "none free", and the client asks again.
        if(round_ != 0 && !started_) { return false; }
        return client_.state() == State::closed || client_.state() == State::failed;
    }

    // Every byte came back, in order, once, and the connection ended in order.
    [[nodiscard]] bool exact() const {
        return client_.state() == State::closed && round_ + 1 == rounds_ && received_ == total_
            && !wrongAt_;
    }

    // The connection said that it failed. Whatever came back before that was right as far as it went.
    [[nodiscard]] bool failedHonestly() const {
        return client_.state() == State::failed && !wrongAt_ && received_ <= total_;
    }

    // When the last byte was back, if it came.
    [[nodiscard]] std::optional<FuzzClock::time_point> allBackAt() const { return allBackAt_; }

    [[nodiscard]] std::string describe() const {
        std::string text = "sent " + std::to_string(sent_) + ", received "
                         + std::to_string(received_) + " of " + std::to_string(total_);
        if(rounds_ != 1) {
            text
              += " in connection " + std::to_string(round_ + 1) + " of " + std::to_string(rounds_);
        }
        if(wrongAt_) { text += ", FIRST WRONG BYTE at " + std::to_string(*wrongAt_); }
        if(client_.state() == State::failed) {
            text += ", failed: ";
            text += Kvasir::Net::describe(client_.failure());
            text += " (";
            text += closeReasonName(client_.reason());
            text += ')';
        }
        return text;
    }

    // When the connection said that it failed, if it did.
    [[nodiscard]] std::optional<FuzzClock::time_point> failedAt() const { return failedAt_; }

    // How long the first connection's handshake took, from the transfer's start, once it has completed.
    [[nodiscard]] std::optional<std::chrono::milliseconds> handshakeTook() const {
        if(!handshakeAt_) { return std::nullopt; }
        return std::chrono::duration_cast<std::chrono::milliseconds>(*handshakeAt_ - startedAt_);
    }

    // How the connection ended, as far as the client has looked (none while it has not).
    [[nodiscard]] TcpCloseReason reason() const { return client_.reason(); }

    // The bytes read back so far.
    [[nodiscard]] std::size_t received() const { return received_; }

    void letGo() { client_.reset(); }

    // The size of write `index` of the stream of `seed`, with smallWrites: 64 to 300 octets.
    [[nodiscard]] static constexpr std::size_t writeSize(std::uint64_t seed,
                                                         std::size_t   index) {
        auto const draw = std::to_integer<std::size_t>(streamByte(~seed, index));
        return smallWriteLeast + draw * (smallWriteMost - smallWriteLeast + 1) / 256;
    }

private:
    Client                               client_;
    IpAddr                               server_;
    std::size_t                          total_;
    std::size_t                          readAPass_;
    std::size_t                          rounds_;
    std::uint64_t                        seed_;
    bool                                 smallWrites_;
    std::size_t                          writes_{0};
    bool                                 wroteOnce_{false};
    FuzzClock::time_point                lastWrite_{};
    std::size_t                          round_{0};
    std::uint32_t                        askedAgain_{0};
    std::size_t                          sent_{0};
    std::size_t                          received_{0};
    std::size_t                          budget_{0};
    FuzzClock::time_point                lastRead_{};
    std::optional<std::size_t>           wrongAt_{};
    std::optional<FuzzClock::time_point> allBackAt_{};
    FuzzClock::time_point                startedAt_;
    std::optional<FuzzClock::time_point> handshakeAt_{};
    bool                                 readOnce_{false};
    bool                                 started_;
    bool                                 closing_{false};
    std::optional<FuzzClock::time_point> failedAt_{};
};

// Several clients at once, as one service: each its own connection, its own stream. With `lateReader` the last of
// them reads nothing until every other client is done - has all its bytes back, or has ended without them: what it
// is sent piles up in both nodes' rings - its window shut, the server's echo stalled - while the others need the
// same arenas.
template<typename Node>
class Crowd {
public:
    // A minute bounds a connect here, not the client's own ten seconds nor the stack's budget (243 s). With every
    // frame lost on its own at 20 %, ten seconds run out for one handshake in 270, a minute for one in 7 800 - and
    // the 20 % cells have no limit: a connect given up there is an honest failure.
    static constexpr std::chrono::seconds connectTimeout{60};

    Crowd(Node&         node,
          IpAddr        server,
          std::size_t   clients,
          std::size_t   total,
          std::size_t   readAPass,
          std::size_t   rounds,
          std::uint64_t seed,
          bool          lateReader  = false,
          bool          smallWrites = false)
      : lateReader_{lateReader && clients > 1} {
        for(std::size_t i = 0; i < clients; ++i) {
            jobs_.push_back(std::make_unique<Transfer<Node>>(node,
                                                             server,
                                                             total,
                                                             readAPass,
                                                             rounds,
                                                             seed + 1000 * i,
                                                             connectTimeout,
                                                             smallWrites));
        }
    }

    template<typename Tick>
    void service(Tick const& tick) {
        // Done, not back: a client whose connection failed never has its bytes back. A late reader that waited for
        // them read nothing for ever, and never saw its own connection end either - a client looks at its connection
        // only when nothing received is left unread (Transfer::service): the run neither finished nor failed.
        bool const othersDone
          = !lateReader_ || std::all_of(jobs_.begin(), jobs_.end() - 1, [](auto const& job) {
                return job->allBackAt().has_value() || job->ended();
            });
        for(auto& job : jobs_) { job->service(tick, job != jobs_.back() || othersDone); }
    }

    [[nodiscard]] bool started() const {
        return all([](auto const& job) { return job.started(); });
    }

    // Client `index`, in the order they were made: the late reader is the last.
    [[nodiscard]] Transfer<Node> const& client(std::size_t index) const { return *jobs_[index]; }

    [[nodiscard]] bool ended() const {
        return all([](auto const& job) { return job.ended(); });
    }

    [[nodiscard]] bool exact() const {
        return all([](auto const& job) { return job.exact(); });
    }

    // Every client ended exact or said that it failed, and at least one failed.
    [[nodiscard]] bool failedHonestly() const {
        return !exact() && all([](auto const& job) { return job.exact() || job.failedHonestly(); });
    }

    // When the last byte of the last client was back, if they all came.
    [[nodiscard]] std::optional<FuzzClock::time_point> allBackAt() const {
        std::optional<FuzzClock::time_point> last;
        for(auto const& job : jobs_) {
            auto const at = job->allBackAt();
            if(!at) { return std::nullopt; }
            if(!last || *at > *last) { last = at; }
        }
        return last;
    }

    // The first client that is not exact, or the first.
    [[nodiscard]] std::string describe() const {
        for(auto const& job : jobs_) {
            if(!job->exact()) { return job->describe(); }
        }
        return jobs_.front()->describe();
    }

    // When the last of the clients that failed said so, if any did.
    [[nodiscard]] std::optional<FuzzClock::time_point> lastFailureAt() const {
        std::optional<FuzzClock::time_point> last;
        for(auto const& job : jobs_) {
            auto const at = job->failedAt();
            if(at && (!last || *at > *last)) { last = at; }
        }
        return last;
    }

    void letGo() {
        for(auto& job : jobs_) { job->letGo(); }
    }

private:
    template<typename Predicate>
    [[nodiscard]] bool all(Predicate&& holds) const {
        return std::ranges::all_of(jobs_, [&](auto const& job) { return holds(*job); });
    }

    bool                                         lateReader_;
    std::vector<std::unique_ptr<Transfer<Node>>> jobs_{};
};

template<typename Node>
Crowd(Node&,
      IpAddr,
      std::size_t,
      std::size_t,
      std::size_t,
      std::size_t,
      std::uint64_t,
      bool,
      bool) -> Crowd<Node>;

// Two ends of one size, or a scarce one against a peer with room: the scarce end the client, or the server.
enum class Size : std::uint8_t { board, roomy, scarce, scarceClient, scarceServer };

// One run: the nodes, the transfer, the wire, and what is asked of it.
struct Setup {
    Size        size{Size::board};
    std::size_t bytes{0};
    std::size_t readAPass{0};   // the clients' reader: bytes a millisecond, zero for all there is
    std::size_t clients{1};     // at once, each with a connection of its own
    std::size_t rounds{1};      // connections one after the other, for each client
    bool lateReader{false};   // the last client reads only once every other client is done (Crowd)
    // The clients write 64 to 300 octets a millisecond, Nagle off (Transfer).
    bool smallWrites{false};
    // RtoAudit asked of every timeout even where an end is scarce: where what the scarce end drops shows in the
    // counters of its stalls (RtoAudit::stallsOf) - a window too small to be overrun, a backlog overflowed.
    bool audit{false};
    // The SYNs a clean wire's run has the server drop for a full listen backlog (tcp_syns_backlog_full): more of
    // them arrive in one pass than it holds. Measured per cell; only a burst of clients past the backlog has any.
    std::uint32_t  synsPastBacklog{0};
    ImpairmentSpec spec{};   // both directions
    // How long the bytes may take. None: the stack may give up on this wire - a quarter of an hour is waited, by
    // which a connection has finished or given up.
    std::optional<std::chrono::seconds> limit{};
    // Four seconds for the nodes to say what a host says on a new link, and for their link-local addresses to pass
    // their probes. Without it only IPv4 can be asked for.
    bool settle{true};
    // Wait for both ends to reach CLOSED by themselves (the linger of the side that closed first is ten seconds).
    bool closeOut{true};
    // The clock's longest step while nothing happens (run(), SimNet.hpp). A millisecond: every one is simulated.
    std::chrono::milliseconds idleStride{1};
};

// The counters that move only when something went wrong on the way or had to be repaired. On a quiet wire all of
// them stay at zero - in both stacks.
constexpr std::array<std::string_view, 62> signsOfRepair{
  // A neighbour that is there is never given up (neighbour unreachability detection, where a station has it).
  "neighbor_unreachable",
  "tcp_retransmit_timeouts",
  "tcp_fast_retransmits",
  "tcp_sack_retransmits",
  "tcp_dup_acks",
  "tcp_out_of_order_parked",
  "tcp_out_of_order_dropped",
  "tcp_paws_dropped",
  "tcp_rx_short_accept",
  "tcp_rx_no_chunk",
  "tcp_syn_ack_dropped",
  "tcp_zero_window_probes",
  "tcp_path_mtu_reductions",
  "tcp_mss_trials",
  "tcp_duplicate_syns",
  "tcp_syn_acks_repeated",
  "tcp_connections_refused",
  "tcp_half_open_recycled",
  "tcp_syns_backlog_full",
  "tcp_user_timeouts",
  "tcp_challenge_acks",
  "tcp_resets_sent",
  "tcp_keepalive_giveups",
  "tcp_fin_wait2_timeouts",
  "tcp_fin_wait2_recycled",
  "tcp_silent_recycled",
  "frames_dropped_malformed",
  "frames_dropped_checksum",
  "frames_dropped_martian",
  "fragments_dropped",
  "neighbor_resolution_failed",
  "neighbor_parked_dropped",
  "ip_no_route",
  "tcp_rx_duplicate_segments",
  "tcp_rx_out_of_window",
  // A segment without data outside the window, and its answer held back by the rate limit: on a quiet wire only a
  // sender past the edge the peer offered sends one, or one that numbers its acknowledgements behind what the peer
  // last acknowledged (its RCV.WUP; Tcp::sendAck), or a keepalive - and the transfer has none. Not excused for a
  // scarce node either: a drop for want of room is repaired with data, not with such a segment. Except the peer's
  // acknowledgements that crossed its own zero-window probe octet that the station read behind its RCV.WUP
  // (ProbeCrossings::refusable, RtoAudit.hpp): a window shut for want of room is probed, and the acknowledgement
  // BSD's persist rule numbers at the probe octet ends before RCV.WUP once the station has taken the octet.
  "tcp_rx_empty_out_of_window",
  // The answer to such a segment held back by the rate limit (Tcp::answerUnacceptable, Linux v6.12
  // tcp_validate_incoming: tcp_oow_rate_limited). Excused as often as a crossing is refusable, and no more often
  // than the station refused a segment without data: a sender persisting goes on numbering its acknowledgements at
  // the probe octet until an acknowledgement of the octet reaches it - while that acknowledgement is on its way, or
  // when it rode on a segment the sender refused (a duplicate of octets it held back, RFC 9293 section 3.10.7.4:
  // dropped, its acknowledgement with it), two or three cross in a few milliseconds - the first answered, the next
  // held back.
  "tcp_out_of_window_limited",
  "tcp_rx_overlap_trimmed",
  "tcp_rx_fin_out_of_order",
  "tcp_rx_after_fin",
  "tcp_bad_ack_dropped",
  "tcp_bad_flags_dropped",
  "tcp_rst_ignored",
  "tcp_dropped_no_connection",
  "tcp_resets_rate_limited",
  "tcp_challenge_acks_skipped",
  "tcp_half_open_timeouts",
  "tcp_path_mtu_ignored",
  "tcp_out_of_order_evicted",
  "neighbor_flush_dropped",
  "udp_rx_truncated",
  // A probe for a loss on a wire that loses nothing was sent too early: the acknowledgement was merely late.
  "tcp_loss_probes",
  "tcp_loss_probe_repairs",
  "tcp_loss_probe_recoveries",
  "tcp_rack_recoveries",
  "tcp_rack_retransmits_lost",
  "tcp_timeout_repairs",
  "tcp_retransmits_still_parked",
  "tcp_spurious_timeouts",
  "tcp_spurious_recoveries",
  "tcp_duplicates_reported",
  "tcp_duplicates_heard_of",
};

// Of those, what a node short of memory moves on a quiet wire as well (Size::scarce, and a scarce node against a peer
// with room): it drops what it has no room for - a window promised while the arena had blocks, the blocks taken by
// other rings since - and the peer repairs that like a loss, with every repair the loss probe has: the probe, and the
// recovery its answer starts (tcp_loss_probe_recoveries: a roomy client of ten against a scarce server moves it on the
// clean wire over IPv6, once a run); and six connections opened at once to a neighbour not yet resolved overflow the
// four frames parked for it (NeighborSizing). The same segment timed out again and again looks like a black hole to
// the sender: it puts its segment size on trial (tcp_mss_trials), and where the full-size tries time out too, halves
// it (tcp_path_mtu_reductions) and probes the full size again later. What stays: everything about frames, addresses,
// resets, handshakes and the end.
constexpr std::array<std::string_view, 22> signsOfScarcity{
  "tcp_retransmit_timeouts",   "tcp_fast_retransmits",
  "tcp_sack_retransmits",      "tcp_dup_acks",
  "tcp_out_of_order_parked",   "tcp_out_of_order_dropped",
  "tcp_out_of_order_evicted",  "tcp_rx_short_accept",
  "tcp_rx_no_chunk",           "tcp_zero_window_probes",
  "tcp_rx_duplicate_segments", "tcp_rx_out_of_window",
  "tcp_rx_overlap_trimmed",    "neighbor_parked_dropped",
  "tcp_loss_probes",           "tcp_loss_probe_repairs",
  "tcp_loss_probe_recoveries", "tcp_rack_recoveries",
  "tcp_rack_retransmits_lost", "tcp_timeout_repairs",
  "tcp_path_mtu_reductions",   "tcp_mss_trials",
};

// While little is on the wire - before the transfer, and after its last byte - a station is polled once a pass:
// most of a run's simulated time is waiting (the linger alone is ten seconds), and that is what a run costs.
constexpr unsigned idleTurns = 1;
// And while bytes move: the link driver's batch must not be what limits the wire.
constexpr unsigned busyTurns = 4;

struct Outcome {
    bool        exact{false};
    bool        failedHonestly{false};
    bool        ended{false};
    bool        inTime{false};
    bool        closed{false};
    bool        accounted{false};
    std::string held{};
    std::string wireFinding{};
    // A retransmission timeout nothing on the wire explains (RtoAudit.hpp); asked where neither end is scarce.
    std::string               unexplainedTimeout{};
    std::string               transfer{};
    std::chrono::milliseconds took{0};
    std::uint32_t             timeouts{0};
    std::uint32_t             fastRetransmits{0};
    std::uint32_t             probes{0};
    // Segment sizes halved (tcp_path_mtu_reductions: a black hole found, the sim sends no Packet Too Big) and put on
    // trial (tcp_mss_trials), both ends.
    std::uint32_t halvings{0};
    std::uint32_t trials{0};
    // Held-back acknowledgements given up (tcp_rx_hold_abandoned, both ends): each one reneging the peer sees.
    std::uint32_t holdsEnded{0};
    std::uint32_t refusedByPorts{0};
    // When the last client that failed said so; and, on a scripted wire, when its script ran out.
    std::optional<FuzzClock::time_point> lastFailureAt{};
    std::optional<FuzzClock::time_point> scriptEndedAt{};
    // On a quiet wire - nothing lost, damaged, doubled or held back, no queue to overflow - nothing has to be
    // repaired: the counters that say something was, and their values. Empty: none moved.
    std::string needless{};
    // Segments without data both ends refused as not acceptable (tcp_rx_empty_out_of_window), and of the
    // acknowledgements alone each was given, the ones numbered at the zero-window probe octet before them
    // (ProbeCrossings) and, of those, the ones it read behind its RCV.WUP, having acknowledged the octet: on a quiet
    // wire the first is the third, end by end.
    std::uint32_t emptyRefused{0};
    std::uint32_t crossedAProbe{0};
    std::uint32_t crossedRefusable{0};
    // The answers to segments not acceptable held back by the rate limit (tcp_out_of_window_limited), both ends.
    std::uint32_t answersHeldBack{0};
    // The client node's segments sent, and the ones it held back for Nagle (tcp_nagle_held): small writes
    // (Setup::smallWrites) leave as segments of their own.
    std::uint32_t clientSegments{0};
    std::uint32_t clientNagleHeld{0};

    // Everything that has to hold whatever the wire did.
    [[nodiscard]] bool safe() const {
        return ended && (exact || failedHonestly) && closed && accounted && held.empty()
            && wireFinding.empty() && unexplainedTimeout.empty() && refusedByPorts == 0;
    }

    // And on a wire the stack is expected to cope with (`mustFinish`): the bytes, in time.
    [[nodiscard]] bool good(bool mustFinish) const {
        return safe() && needless.empty() && (!mustFinish || (exact && inTime));
    }
};

template<typename Stack>
[[nodiscard]] bool allClosed(Stack const& stack) {
    return std::ranges::all_of(stack.tcp.conns, [](auto const& connection) {
        return connection.state == TcpState::closed;
    });
}

[[nodiscard]] inline std::string seconds(std::chrono::milliseconds time) {
    std::array<char, 32> text{};
    (void)
      std::snprintf(text.data(), text.size(), "%.1f", static_cast<double>(time.count()) / 1000.0);
    return text.data();
}

// What went wrong with a run, in words; the transfer's own account first.
[[nodiscard]] inline std::string explain(Outcome const& outcome) {
    std::string text = outcome.transfer;
    if(!outcome.ended) { text += "; NEITHER FINISHED NOR FAILED"; }
    if(outcome.exact && !outcome.inTime) { text += "; TOO SLOW: " + seconds(outcome.took) + " s"; }
    if(!outcome.closed) { text += "; NOT CLOSED"; }
    if(!outcome.accounted) { text += "; A FRAME WITHOUT AN OUTCOME"; }
    if(!outcome.held.empty()) { text += "; HELD: " + outcome.held; }
    if(!outcome.wireFinding.empty()) { text += "; WIRECHECK: " + outcome.wireFinding; }
    if(!outcome.unexplainedTimeout.empty()) {
        text += "; UNEXPLAINED: " + outcome.unexplainedTimeout;
    }
    if(!outcome.needless.empty()) { text += "; ON A WIRE THAT LOST NOTHING:" + outcome.needless; }
    if(outcome.refusedByPorts != 0) {
        // The wire is to be the bottleneck, by its settings; a station that does not take what the wire hands it
        // is a second one nobody asked for.
        text += "; " + std::to_string(outcome.refusedByPorts)
              + " FRAMES A STATION'S PORT DID NOT TAKE";
    }
    return text;
}

// The longest the client's stack takes to end a connection by itself once the bytes are back: its FIN is sent again
// until the user timeout ends the connection, then FIN-WAIT-2 waits for the server's, then TIME-WAIT.
template<typename Sizing>
constexpr std::chrono::milliseconds closeTakes
  = ResolvedTraits<Sizing>::tcpUserTimeout + ResolvedTraits<Sizing>::tcpFinWait2
  + ResolvedTraits<Sizing>::tcpTimeWait;

// The run, on a wire the caller made (from a seed, or from a script; with a capture or without). `seed` chooses
// the stream and the nodes' keys.
//
// The two ends need not be the same: `ClientSizing` and `ServerSizing` are two sets of traits - two sizes, or one
// size with and without an option (Offering, below).
template<typename ClientSizing,
         typename ServerSizing,
         typename Io>
[[nodiscard]] Outcome runTransferBetween(Setup const&  setup,
                                         Wire<FuzzClock,
                                              Io>&     wire,
                                         bool          family6,
                                         std::uint64_t seed) {
    // Not from the clock's epoch: a device's clock has run for a moment before its first frame, too. (The
    // stack's timers no longer need it - "not set" is an Instant's, not the epoch.)
    FuzzClock::reset();
    FuzzClock::advance(5s);

    auto client = std::make_unique<Station<ClientConfig<ClientSizing>, Io>>(wire, seed * 2 + 1);
    auto server = std::make_unique<Station<ServerConfig<ServerSizing>, Io>>(wire, seed * 2 + 2);
    wire.impair(client->port, setup.spec);
    wire.impair(server->port, setup.spec);

    Echo         echo{server->node.tcp(echoPort)};
    ServiceGroup serverGroup{server->node, echo};

    // Both nodes say what a host says on a new link, and their link-local addresses pass their probes - on the
    // bad wire, as everything else.
    if(setup.settle) {
        ServiceGroup alone{client->node};
        auto const   settle = [&] {
            (void)alone.poll();
            (void)serverGroup.poll();
        };
        (void)run(wire, 4s, settle, [] { return false; }, idleTurns, setup.idleStride);
    }

    IpAddr const target = family6 ? IpAddr{server->eth().host.v6LinkLocal}
                                  : IpAddr{ServerConfig<ServerSizing>::ipConfig.ownIp};
    Crowd        job{client->node,
                     target,
                     setup.clients,
                     setup.bytes,
                     setup.readAPass,
                     setup.rounds,
                     seed,
                     setup.lateReader,
                     setup.smallWrites};
    ServiceGroup clientGroup{client->node, job};
    // Every timeout explained by the ledger - where a receiver drops nothing the wire delivered.
    bool const     scarce  = setup.size == Size::scarce || setup.size == Size::scarceClient
                          || setup.size == Size::scarceServer;
    bool const     audited = !scarce || setup.audit;
    RtoAudit       clientTimeouts{client->port};
    RtoAudit       serverTimeouts{server->port};
    ProbeCrossings clientCrossings;
    ProbeCrossings serverCrossings;
    client->onReceived(
      [&](std::span<std::byte const> frame) { clientCrossings.received(frame, client->stack()); });
    server->onReceived(
      [&](std::span<std::byte const> frame) { serverCrossings.received(frame, server->stack()); });
    wire.onOffered(
      [&](std::size_t port, std::span<std::byte const> frame, FuzzClock::time_point at) {
          if(audited) {
              clientTimeouts.offered(port, frame, at);
              serverTimeouts.offered(port, frame, at);
          }
      });
    wire.onDelivered(
      [&](std::size_t port, std::span<std::byte const> frame, FuzzClock::time_point at) {
          if(audited) {
              clientTimeouts.delivered(port, frame, at);
              serverTimeouts.delivered(port, frame, at);
          }
      });
    auto const pass = [&] {
        (void)clientGroup.poll();
        (void)serverGroup.poll();
        client->checkReported();
        server->checkReported();
        client->checkFlows();
        server->checkFlows();
        if(audited) {
            clientTimeouts.pass(client->stack(), server->stack(), wire, FuzzClock::now());
            serverTimeouts.pass(server->stack(), client->stack(), wire, FuzzClock::now());
        }
    };

    // The bytes have the limit (a wire without one: a quarter of an hour, by which a connection has finished or
    // given up). The end of the connection - the close, and the linger of the side that closed first - has a minute
    // more, and on a wire without a limit what the stack may take for it: with the timeout grown to 17 s by the
    // losses before, a FIN lost twice was answered 50 s after the first.
    Outcome    outcome;
    auto const began    = FuzzClock::now();
    auto const limit    = setup.limit.value_or(900s);
    auto const bytesIn  = [&] { return job.ended() || job.allBackAt().has_value(); };
    auto const jobEnded = [&] { return job.ended(); };
    outcome.ended = job.started() && run(wire, limit, pass, bytesIn, busyTurns, setup.idleStride);
    outcome.ended = outcome.ended
                 && run(wire,
                        setup.limit ? 60s : closeTakes<ClientSizing>,
                        pass,
                        jobEnded,
                        idleTurns,
                        setup.idleStride);
    // The time the bytes took: to the last one back, or - when they did not all come - to the end.
    outcome.took           = job.allBackAt().value_or(FuzzClock::now()) - began;
    outcome.inTime         = job.allBackAt().has_value() && outcome.took <= limit;
    outcome.exact          = job.exact();
    outcome.failedHonestly = job.failedHonestly();
    outcome.transfer       = job.describe();
    outcome.lastFailureAt  = job.lastFailureAt();
    outcome.scriptEndedAt  = wire.scriptEndedAt();
    job.letGo();

    // Both ends reach CLOSED by themselves: the linger of the side that closed first, a retransmitted FIN, a
    // connection the server gives up on after its peer went away.
    auto const bothClosed
      = [&] { return allClosed(client->stack()) && allClosed(server->stack()); };
    outcome.closed
      = !setup.closeOut || run(wire, 300s, pass, bothClosed, idleTurns, setup.idleStride);

    auto const& ours   = client->stats();
    auto const& theirs = server->stats();
    outcome.timeouts   = ours.tcpRetransmitTimeouts + theirs.tcpRetransmitTimeouts;
    // Nothing lost, damaged, doubled or held back, no queue to overflow, no frame too long: then nothing had to be
    // repaired, and every counter that says something was is a finding. (A window offered beyond the buffer showed
    // this way: the peer used it, its tail was dropped, and a retransmission timeout fired on a clean wire.)
    auto const& spec = setup.spec;
    if(spec.loss == Chance::never() && spec.corrupt == Chance::never()
       && spec.duplicate == Chance::never() && spec.reorder == Chance::never()
       && spec.jitter.count() == 0 && spec.queueFrames == 0 && spec.largestFrame == 0)
    {
        auto const moved = [&](std::string_view who, auto const& stats, std::uint32_t crossed) {
            stats.forEach([&](std::string_view name, std::uint32_t value) {
                // The refusals of acknowledgements numbered at a probe octet the station had taken, and the answers
                // to them held back: each such acknowledgement is a segment without data refused once, and answered
                // or held back once.
                if(name == "tcp_rx_empty_out_of_window") { value -= std::min(value, crossed); }
                if(name == "tcp_out_of_window_limited") {
                    value -= std::min({value, crossed, std::uint32_t{stats.tcpRxEmptyOutOfWindow}});
                }
                // More SYNs in one pass than the listen backlog holds (Crowd opens every connection at once): the
                // ones over it are dropped unanswered and sent again - as Linux drops them where it sends no SYN
                // cookies (v6.12 tcp_conn_request, inet_csk_reqsk_queue_is_full; TCPREQQFULLDROP). As many as the
                // cell measured (Setup::synsPastBacklog), not a bound from its clients: one more is a finding.
                if(name == "tcp_syns_backlog_full" && who == "server ") {
                    value -= std::min(value, setup.synsPastBacklog);
                }
                if(value != 0 && std::ranges::find(signsOfRepair, name) != signsOfRepair.end()
                   && !(scarce
                        && std::ranges::find(signsOfScarcity, name) != signsOfScarcity.end()))
                {
                    outcome.needless += ' ';
                    outcome.needless += who;
                    outcome.needless += name;
                    outcome.needless += "=" + std::to_string(value);
                }
            });
        };
        // Dropped at the listen backlog and nowhere else: every client's SYN arrived, and once more each one dropped.
        if(auto const syns = setup.clients * setup.rounds + setup.synsPastBacklog;
           setup.synsPastBacklog != 0 && theirs.tcpSynsReceived != syns)
        {
            outcome.needless += " server took " + std::to_string(theirs.tcpSynsReceived)
                              + " SYNs, not " + std::to_string(syns);
        }
        moved("client ", ours, clientCrossings.refusable());
        moved("server ", theirs, serverCrossings.refusable());
    }
    outcome.emptyRefused     = ours.tcpRxEmptyOutOfWindow + theirs.tcpRxEmptyOutOfWindow;
    outcome.crossedAProbe    = clientCrossings.count() + serverCrossings.count();
    outcome.crossedRefusable = clientCrossings.refusable() + serverCrossings.refusable();
    outcome.answersHeldBack  = ours.tcpOutOfWindowLimited + theirs.tcpOutOfWindowLimited;
    outcome.clientSegments   = ours.tcpSegmentsSent;
    outcome.clientNagleHeld  = ours.tcpNagleHeld;
    outcome.fastRetransmits  = ours.tcpFastRetransmits + theirs.tcpFastRetransmits;
    outcome.probes           = ours.tcpZeroWindowProbes + theirs.tcpZeroWindowProbes;
    outcome.halvings         = ours.tcpPathMtuReductions + theirs.tcpPathMtuReductions;
    outcome.trials           = ours.tcpMssTrials + theirs.tcpMssTrials;
    outcome.holdsEnded       = ours.tcpRxHoldAbandoned + theirs.tcpRxHoldAbandoned;
    outcome.refusedByPorts   = wire.tally(client->port).refused + wire.tally(server->port).refused;
    outcome.accounted        = client->accounted() && server->accounted();
    if(auto const& finding = clientTimeouts.finding()) {
        outcome.unexplainedTimeout = "client: " + *finding;
    }
    if(auto const& finding = serverTimeouts.finding()) {
        outcome.unexplainedTimeout += " server: " + *finding;
    }
    if(auto const& finding = client->wireFinding()) { outcome.wireFinding = "client: " + *finding; }
    if(auto const& finding = server->wireFinding()) {
        outcome.wireFinding += " server: " + *finding;
    }
    if(outcome.exact && (!client->flowsJudged() || !server->flowsJudged())) {
        outcome.wireFinding += " FlowCheck was shown no connection, and the bytes arrived";
    }
    auto const clientHeld = client->held();
    auto const serverHeld = server->held();
    if(!clientHeld.empty()) { outcome.held = "client: " + clientHeld; }
    if(!serverHeld.empty()) { outcome.held += " server: " + serverHeld; }
    wire.onOffered({});   // the audits end here; the wire may be used again
    wire.onDelivered({});
    client->onReceived({});
    server->onReceived({});
    wire.flush();
    return outcome;
}

template<typename Io>
[[nodiscard]] Outcome runTransfer(Setup const&  setup,
                                  Wire<FuzzClock,
                                       Io>&     wire,
                                  bool          family6,
                                  std::uint64_t seed) {
    switch(setup.size) {
    case Size::board:
        return runTransferBetween<BoardSizing, BoardSizing>(setup, wire, family6, seed);
    case Size::roomy:
        return runTransferBetween<RoomySizing, RoomySizing>(setup, wire, family6, seed);
    case Size::scarce:
        return runTransferBetween<ScarceSizing, ScarceSizing>(setup, wire, family6, seed);
    case Size::scarceClient:
        return runTransferBetween<ScarceSizing, RoomyPeerSizing>(setup, wire, family6, seed);
    case Size::scarceServer:
        return runTransferBetween<RoomyPeerSizing, ScarceSizing>(setup, wire, family6, seed);
    }
    return {};
}

// A size with a choice of the options an end offers in its SYN: timestamps (RFC 7323 section 3) and selective
// acknowledgement (RFC 2018). An option is used on a connection only when both ends offer it, so two ends that
// differ run the code of the richer one with the option negotiated off - which is another path than the same
// option compiled out.
template<typename Base, bool Timestamps, bool Sack>
struct Offering : Base {
    static constexpr Kvasir::Net::TcpFeatures features{.timestamps = Timestamps, .sack = Sack};
};

}   // namespace NetSim

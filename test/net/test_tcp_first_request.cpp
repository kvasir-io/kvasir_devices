// The first request of a connection that opened with others, on an arena with no block left for it.
//
// A SYN is answered while the arena has a pair of blocks for one connection more (Tcp::arenaTakesOneMore). Several that
// come at once are answered over the same pair, and by the time their third steps and first requests arrive others may
// have taken it. Dropped, each peer sent its request again after its retransmission timeout, 200 ms and more. So the
// third step asks for no block, and the first segment of an empty queue the ring has no room for stays in the frame it
// came in until the application has read it (HybridRxQueue::canKeepFirst).
//
// What this file asks of that: one frame a connection and none of those the pool keeps for the rest of the stack;
// everything back however the connection ends; the peer's stream to the octet, whatever comes behind the held segment;
// and no octet offered beyond what the SYN-ACK said while there is no room.
//
// The peers are the test, their segments handed in as a driver does: in a packet of the pool the stack may keep.

#include "TcpTestHelpers.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <map>
#include <optional>
#include <span>
#include <string>
#include <vector>

using namespace Kvasir::Net;
using namespace KvasirTcpTest;
using namespace std::chrono_literals;
using NetFuzz::FuzzClock;

namespace {

int failures = 0;

void check(bool               ok,
           std::string const& what) {
    std::printf("  %-100s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

constexpr std::uint16_t serverPort   = 8080;
constexpr std::uint16_t servicePort  = 8083;
constexpr std::uint16_t firstVisitor = 41000;
constexpr std::uint16_t firstHolder  = 42000;
constexpr std::uint32_t iss          = 1000;
constexpr std::size_t   visitors     = 8;
constexpr std::size_t   request      = 64;
// The eight with blocks of their own, and one that takes the pair the rings of those leave a newcomer.
constexpr std::size_t others = 9;

// Twenty connections, eight of them with a block a ring of their own, over 32 blocks; `Frames` whole frames.
template<std::size_t Frames>
struct Device : BaseNetTraits {
    static constexpr TcpSizing     tcp{.connections                = 20,
                                       .listeners                  = 2,
                                       .backlog                    = 16,
                                       .rxBytes                    = 14480,
                                       .txBytes                    = 14480,
                                       .rxKeepPacketBytes          = 512,
                                       .rxChunks                   = 5,
                                       .oooBlocks                  = 8,
                                       .arenaBlocks                = 32,
                                       .arenaBlockBytes            = 2048,
                                       .arenaReservedBlocksPerConn = 1,
                                       .arenaReservingConnections  = 8,
                                       .arenaFloorBlocks           = 4};
    static constexpr PacketSizing  packets{.count = Frames, .largeSlots = 2};
    static constexpr ServiceSizing services{.txStagingFrames = 4};
};

template<typename Sizing>
struct Config {
    using Traits = ResolvedTraits<Sizing>;

    static constexpr MacAddress       mac      = "02:00:00:00:00:01"_mac;
    static constexpr std::string_view hostname = "first";
    static constexpr StaticIpConfig   ipConfig{"192.0.2.50"_ip,
                                               "192.0.2.1"_gateway,
                                               "255.255.255.0"_subnet_mask};
};

// The octet `at` of a peer's stream.
[[nodiscard]] std::byte octet(std::uint16_t port,
                              std::uint32_t at) {
    return static_cast<std::byte>((at * 7U + at / 251U + port) & 0xffU);
}

template<std::size_t Frames = 32>
struct Board {
    using Stack  = NetStack<FuzzClock, Config<Device<Frames>>>;
    using Traits = typename Stack::Traits;
    using Conn   = std::remove_reference_t<decltype(std::declval<Stack&>().tcp.conns[0])>;

    // What was last said to a peer: up to which octet of its stream taken, and to which octet there is room.
    struct Told {
        std::uint32_t ack{};
        std::uint32_t edge{};
        std::uint8_t  flags{};
    };

    Stack                                  stack{NetFuzz::testKey(0x51 + keySalt)};
    NetFuzz::NeighborResponder             neighbors{};
    std::map<std::uint16_t, Told>          told{};
    std::map<std::uint16_t, std::size_t>   sentTo{};    // octets of payload
    std::map<std::uint16_t, std::uint32_t> offered{};   // the edge of the SYN-ACK
    std::map<std::uint16_t, std::uint32_t> ours{};      // what the peer acknowledges
    std::vector<Conn*>                     holders{};
    std::size_t                            idlePackets{stack.pool.available()};
    std::size_t                            droppedBefore{};

    Board() {
        FuzzClock::reset();
        stack.host.packetSink    = PacketSink<Traits>::template bind<&Board::sink>(*this);
        stack.host.ip            = "192.0.2.50"_ip;
        stack.host.gateway       = Config<Device<Frames>>::ipConfig.gateway;
        stack.host.subnet        = Config<Device<Frames>>::ipConfig.subnetMask;
        stack.host.mac           = "02:00:00:00:00:01"_mac;
        stack.host.v6LinkLocal   = linkLocalFromMac(stack.host.mac);
        stack.dhcpClient.enabled = false;
        stack.dhcpv6.enabled     = false;
        meetAnswering(*this);
        (void)stack.tcpListen(serverPort);
        (void)stack.tcpListen(servicePort, PortClass::service);
    }

    Board(Board const&)            = delete;
    Board& operator=(Board const&) = delete;

    bool sink(Packet<Traits>&& frame) {
        auto const             data = frame.data();
        std::vector<std::byte> copy(data.begin(), data.end());
        NetFuzz::requireWellFormed(std::span<std::byte const>{copy}, stack.host.mac);
        neighbors.look(std::span<std::byte const>{copy});
        if(auto const wire = lastTcpSegment(copy)) {
            std::uint32_t const ack = wire->ack - iss - 1U;
            told[wire->dport]       = Told{ack, ack + wire->window, wire->flags};
            sentTo[wire->dport] += wire->payloadSize;
        }
        return true;
    }

    // `size` octets of the stream of the peer at `port` from `at` on.
    void arrives(std::uint16_t port,
                 std::uint32_t at,
                 std::size_t   size,
                 std::uint8_t  flags = tcp_flag::ack) {
        std::vector<std::byte> payload(size);
        for(std::size_t i = 0; i < size; ++i) {
            payload[i] = octet(port, at + static_cast<std::uint32_t>(i));
        }
        auto octets = segment(port, serverPort, iss + 1 + at, ours[port], flags, 65535, payload);
        IpAddr const src = inFamily(peerIp);
        IpAddr const dst = inFamily(ourIp);
        storeBigEndian<std::uint16_t>(octets,
                                      16,
                                      l4ChecksumIp(src,
                                                   dst,
                                                   std::to_underlying(IpProto::tcp),
                                                   std::span<std::byte const>{octets}));
        // A driver reads into a whole frame, whatever its length.
        auto packet = stack.pool.allocate(Traits::ethMtu);
        if(packet) {
            packet.shrink(octets.size());
            std::ranges::copy(octets, packet.data().begin());
            stack.tcp.onSegment(L4In{src, dst, std::to_underlying(IpProto::tcp), packet.data()},
                                FuzzClock::now(),
                                &packet);
        } else {
            stack.tcp.onSegment(
              L4In{src, dst, std::to_underlying(IpProto::tcp), std::span<std::byte>{octets}},
              FuzzClock::now());
        }
    }

    // The SYN of a visitor; true when it is answered.
    bool knocks(std::uint16_t port) {
        // SACK permitted (RFC 2018 section 2).
        std::array<std::byte, 2> const sack{std::byte{4}, std::byte{2}};
        auto syn = segmentWithOptions(port, serverPort, iss, 0, tcp_flag::syn, 65535, sack);
        deliver(stack, syn);
        auto const next = NetFuzz::halfOpenAck(stack, port);
        if(!next) { return false; }
        ours[port]    = *next;
        offered[port] = told[port].edge;
        return true;
    }

    [[nodiscard]] Conn* at(std::uint16_t port) { return findConn(stack, port, serverPort); }

    // Others with nothing to say yet, the visitors' SYNs answered, and then every block in the hands of the others:
    // what they were sent and nobody reads, and what they send and nobody acknowledges. `count` visitors.
    [[nodiscard]] bool crowded(std::size_t count = visitors) {
        for(std::uint16_t i = 0; i < others; ++i) {
            auto const port = static_cast<std::uint16_t>(firstHolder + i);
            if(!knocks(port)) { return false; }
            arrives(port, 0, 0);
            holders.push_back(at(port));
            if(holders.back() == nullptr) { return false; }
        }
        for(std::size_t i = 0; i < count; ++i) {
            if(!knocks(static_cast<std::uint16_t>(firstVisitor + i))) { return false; }
        }
        for(auto* const holder : holders) {
            // Copied, not kept: the frames are to be the visitors'. As far as there is room, and none out of order.
            for(std::size_t had = 0, now = 1; had < now;) {
                had = holder->available();
                arrives(holder->remotePort, static_cast<std::uint32_t>(had), 400);
                now = holder->available();
            }
        }
        // And what they are sent back, which their peers do not acknowledge.
        std::array<std::byte, 1000> const back{};
        for(auto* const holder : holders) {
            while(holder->send(std::span{back}) != 0) {}
        }
        droppedBefore = stack.host.stats.tcpRxNoChunk;
        return stack.tcp.arenaUsage().free <= 2 && stack.pool.available() == idlePackets;
    }

    // One of the others goes, its blocks with it.
    void makesRoom() {
        auto* const holder = holders.front();
        holders.erase(holders.begin());
        holder->abort();
        stack.tcp.release(holder);
        passes(10ms);
    }

    void passes(std::chrono::milliseconds time,
                std::chrono::milliseconds step = 1ms) {
        for(auto left = time; left.count() > 0; left -= step) {
            neighbors.answer(stack);
            FuzzClock::advance(step);
            stack.serviceFast(FuzzClock::now());
            stack.serviceSlow(FuzzClock::now());
        }
    }

    // What waits is read, `most` octets of it: each as the peer sent it, from `at` of its stream on.
    [[nodiscard]] std::optional<std::size_t> read(std::uint16_t port,
                                                  std::uint32_t from,
                                                  std::size_t   most = 100000) {
        auto* const connection = at(port);
        std::size_t taken      = 0;
        while(connection != nullptr && taken < most) {
            std::array<std::byte, 700> into{};
            auto const                 got
              = connection->receive(std::span{into}.first(std::min(into.size(), most - taken)));
            if(got.empty()) { break; }
            for(auto const value : got) {
                if(value != octet(port, from + static_cast<std::uint32_t>(taken))) {
                    return std::nullopt;
                }
                ++taken;
            }
        }
        return taken;
    }

    [[nodiscard]] std::size_t framesHeld() const { return idlePackets - stack.pool.available(); }

    // Segments dropped for want of room since the others hold the blocks.
    [[nodiscard]] std::size_t dropped() const {
        return stack.host.stats.tcpRxNoChunk - droppedBefore;
    }
};

[[nodiscard]] std::uint16_t visitor(std::size_t i) {
    return static_cast<std::uint16_t>(firstVisitor + i);
}

// Eight at once: nobody's request is dropped, nobody is told of room there is not, and each is answered once there are
// blocks to answer with.
void testEightAtOnce() {
    std::printf(
      "eight visitors at once, every block taken between their SYNs and their requests\n");
    Board<> board;
    check(board.crowded(), "precondition: eight are answered, and then others hold the blocks");
    for(std::size_t i = 0; i < visitors; ++i) {
        board.arrives(visitor(i), 0, 0);
        board.arrives(visitor(i), 0, request);
    }
    bool open = true;
    bool none = true;
    for(std::size_t i = 0; i < visitors; ++i) {
        auto* const connection = board.at(visitor(i));
        open = open && connection != nullptr && connection->state == TcpState::established
            && connection->available() == request;
        none = none && connection != nullptr && connection->rx.freeSpace() == 0
            && connection->rx.blocksHeld() == 0;
    }
    check(open, "all eight are connected, their requests there to be read");
    check(none, "without a block or room for more");
    check(board.framesHeld() == visitors && board.dropped() == 0,
          "one frame each, nothing dropped");
    board.passes(200ms);
    bool honest = true;
    for(std::size_t i = 0; i < visitors; ++i) {
        auto const& said = board.told[visitor(i)];
        honest           = honest && said.ack == request && said.edge == board.offered[visitor(i)];
    }
    check(honest, "acknowledged, and not an octet offered beyond what the SYN-ACK said");

    bool exact = true;
    for(std::size_t i = 0; i < visitors; ++i) {
        exact = exact && board.read(visitor(i), 0) == request;
    }
    check(exact && board.framesHeld() == 0, "read to the octet, and every frame back at once");

    std::array<std::byte, request> const answer{};
    auto* const                          first = board.at(visitor(0));
    check(first->send(std::span{answer}) == 0,
          "no block to answer with yet: the application waits");
    board.makesRoom();
    std::size_t answered = 0;
    for(std::size_t i = 0; i < visitors; ++i) {
        if(board.at(visitor(i))->send(std::span{answer}) == request) { ++answered; }
    }
    board.passes(10ms);
    check(answered == visitors && board.sentTo[visitor(0)] == request
            && board.sentTo[visitor(visitors - 1)] == request,
          "with one of the others gone each is answered");
}

// What comes behind the held segment, to the octet.
void testWhatComesBehindIt() {
    std::printf("what comes behind the held request\n");
    auto const port = visitor(0);
    {
        Board<>    board;
        bool const ready = board.crowded(1);
        board.arrives(port, 0, 0);
        board.arrives(port, 0, request);
        check(ready && board.framesHeld() == 1, "precondition: a request held in its frame");
        board.arrives(port, request, 100);
        check(board.framesHeld() == 1 && board.at(port)->available() == request
                && board.dropped() == 1,
              "a second part finds no room: one frame a connection, dropped and counted");
        board.arrives(port, 0, request);
        board.arrives(port, 0, request + 100);
        check(board.framesHeld() == 1 && board.at(port)->available() == request,
              "the first again, alone or with the second: still the one frame");
        board.passes(200ms);
        check(board.told[port].ack == request, "acknowledged as far as it is there");
        check(board.read(port, 0, 10) == 10 && board.framesHeld() == 1
                && board.at(port)->available() == request - 10,
              "ten octets read: the frame stays for the rest");
        board.arrives(port, request, 100);
        check(board.at(port)->available() == request - 10, "still no room behind it");
        check(board.read(port, 10) == request - 10 && board.framesHeld() == 0,
              "the rest read, the frame back");
        board.arrives(port, request, 100);
        check(board.framesHeld() == 1 && board.read(port, request) == 100,
              "the second part, sent again, is held and read as the first was");
        board.arrives(port, request + 100, 1400);
        board.passes(200ms);
        check(board.told[port].ack == request + 1500 && board.read(port, request + 100) == 1400
                && board.framesHeld() == 0,
              "and so is a full segment");
    }
    {
        Board<>    board;
        bool const ready = board.crowded(1);
        board.arrives(port, 0, 0);
        board.arrives(port, 0, request);
        board.makesRoom();
        check(ready && board.framesHeld() == 1 && board.at(port)->rx.freeSpace() != 0,
              "precondition: a request held, and blocks for more since");
        board.arrives(port, request, 100);
        board.arrives(port, request + 100, 1400);
        board.arrives(port, request + 1500, 100);
        check(board.at(port)->available() == request + 1600 && board.dropped() == 0,
              "what follows goes behind it");
        check(board.framesHeld() == 2, "the short ones copied, the full one in its frame");
        board.passes(200ms);
        check(board.told[port].ack == request + 1600
                && board.told[port].edge >= board.offered[port],
              "acknowledged, the window's edge never drawn back");
        check(board.read(port, 0) == request + 1600 && board.framesHeld() == 0,
              "read in order, to the octet");
        board.arrives(port, request + 1600, 100);
        check(board.framesHeld() == 0 && board.at(port)->available() == 100,
              "a first segment there is room for is copied, as before");
    }
}

// The first part comes behind the second, which a SACK block has reported: held in its frame, it would move the
// acknowledgement up to the reported octets and no further, as if they had been given up (RFC 2018 section 8).
void testItFillsAHole() {
    std::printf("the first request comes behind its second part\n");
    auto const port = visitor(0);
    Board<>    board;
    bool const ready = board.crowded(1);
    board.arrives(port, 0, 0);
    board.arrives(port, request, 100);
    board.passes(200ms);
    check(ready && board.told[port].ack == 0
            && board.stack.tcp.outOfOrder().rightmostSackEdge(*board.at(port))
                 == board.at(port)->rcvNxt + (request + 100),
          "precondition: the second part is parked and reported");
    std::size_t const parked = board.framesHeld();
    board.arrives(port, 0, request);
    board.passes(200ms);
    check(board.told[port].ack == 0 && board.at(port)->available() == 0
            && board.framesHeld() == parked && board.dropped() == 1,
          "no room for either: the first is dropped, the acknowledgement stays in front of it");
    board.makesRoom();
    board.arrives(port, 0, request);
    board.passes(200ms);
    check(board.told[port].ack == request + 100 && board.read(port, 0) == request + 100,
          "sent again once there are blocks: both are acknowledged, and read in order");
}

// The peer's FIN with the held segment, behind it, or behind one that was dropped.
void testAFinWithIt() {
    std::printf("a FIN with the held request, or behind it\n");
    auto const port = visitor(0);
    for(bool const within : {true, false}) {
        Board<>    board;
        bool const ready = board.crowded(1);
        board.arrives(port, 0, 0);
        board.arrives(port, 0, request, within ? tcp_flag::ack | tcp_flag::fin : tcp_flag::ack);
        if(!within) { board.arrives(port, request, 0, tcp_flag::ack | tcp_flag::fin); }
        auto* const connection = board.at(port);
        check(ready && connection != nullptr && connection->state == TcpState::closeWait
                && connection->available() == request && board.framesHeld() == 1,
              within ? "in one segment: taken with the octets" : "in the next: taken too");
        board.passes(200ms);
        check(board.told[port].ack == request + 1 && board.read(port, 0) == request
                && board.framesHeld() == 0,
              "both acknowledged, the octets read");
    }
    Board<>    board;
    bool const ready = board.crowded(1);
    board.arrives(port, 0, 0);
    board.arrives(port, 0, request);
    board.arrives(port, request, 100, tcp_flag::ack | tcp_flag::fin);
    check(ready && board.at(port)->state == TcpState::established,
          "on a second part there is no room for: not before that part is taken");
    check(board.read(port, 0) == request, "the request read");
    board.arrives(port, request, 100, tcp_flag::ack | tcp_flag::fin);
    check(board.at(port)->state == TcpState::closeWait && board.read(port, request) == 100,
          "sent again: the part and the FIN");
}

// However it ends, the frame comes back.
void testItComesBack() {
    std::printf("the frame of an unread request comes back\n");
    auto const port = visitor(0);
    auto const ends = [&](char const* how, auto&& does, bool byItself = false) {
        Board<>    board;
        bool const ready = board.crowded(1);
        board.arrives(port, 0, 0);
        board.arrives(port, 0, request);
        auto* const connection = board.at(port);
        if(!byItself) { (void)board.stack.tcp.accept(serverPort); }
        while(!byItself && !connection->accepted) { (void)board.stack.tcp.accept(serverPort); }
        bool const held = board.framesHeld() == 1;
        does(board, *connection);
        check(ready && held && board.framesHeld() == 0, how);
        check(!connection->used && connection->rx.empty(), "  and its slot is free");
    };
    ends("the application lets go", [](auto& board, auto& connection) {
        board.stack.tcp.release(&connection);
        board.passes(10ms);
    });
    ends("it aborts and lets go", [](auto& board, auto& connection) {
        connection.abort();
        board.stack.tcp.release(&connection);
        board.passes(10ms);
    });
    ends("the peer resets, the application lets go", [&](auto& board, auto& connection) {
        board.arrives(port, request, 0, tcp_flag::rst | tcp_flag::ack);
        board.stack.tcp.release(&connection);
        board.passes(10ms);
    });
    ends("the link is lost, the application lets go", [](auto& board, auto& connection) {
        board.stack.tcp.abortAll(FuzzClock::now());
        board.stack.tcp.release(&connection);
        board.passes(10ms);
    });
    ends(
      "the link is lost before the application took the connection",
      [](auto& board, auto&) {
          board.stack.tcp.abortAll(FuzzClock::now());
          board.passes(10ms);
      },
      true);
    ends(
      "the peer is gone and the application never took it: within the keepalive's time",
      [](auto& board, auto&) {
          using T = typename std::remove_reference_t<decltype(board)>::Traits;
          board.passes(T::tcpKeepaliveIdle + (T::tcpKeepaliveProbes + 1) * T::tcpKeepaliveInterval,
                       100ms);
      },
      true);
}

// Visitors that open over the one pair and say nothing, one for each slot that is left: the last is the service class's.
void testTheServicePortStaysOpen() {
    std::printf("eleven visitors that open and say nothing, for eleven slots\n");
    Board<>               board;
    constexpr std::size_t many  = 11;
    bool const            ready = board.crowded(many);
    for(std::size_t i = 0; i < many; ++i) { board.arrives(visitor(i), 0, 0); }
    std::size_t const open
      = static_cast<std::size_t>(std::ranges::count_if(board.stack.tcp.conns, [](auto const& each) {
            return each.state == TcpState::established;
        }));
    check(ready && open == 19 && board.at(visitor(many - 1)) == nullptr,
          "ten of them are connected, and the last slot is kept");
    auto* const service = establish(board.stack, servicePort, 43000);
    check(service != nullptr && service->state == TcpState::established
            && service->rx.freeSpace() != 0 && service->sendSpace() != 0,
          "the service port's client is let in, with room to ask and to be answered");
}

// More visitors than frames to spare, none of them ever read or heard of again.
void testTheFramesOfTheOthers() {
    std::printf("ten visitors that send a request and nothing more, fourteen frames\n");
    // What TCP leaves free (PacketPool::tcpParkReserve). The requirement, not read from the stack.
    constexpr std::size_t kept = 6;
    constexpr std::size_t many = 10;
    Board<12>             board;
    bool const            ready = board.crowded(many);
    std::size_t           least = board.stack.pool.availableFor(Board<12>::Traits::ethMtu);
    std::size_t const     slots = least;
    for(int again = 0; again < 3; ++again) {
        for(std::size_t i = 0; i < many; ++i) {
            if(again == 0) { board.arrives(visitor(i), 0, 0); }
            board.arrives(visitor(i), 0, request);
            least = std::min(least, board.stack.pool.availableFor(Board<12>::Traits::ethMtu));
        }
    }
    check(
      ready && slots == 14 && least == kept && board.framesHeld() == slots - kept,
      "eight requests held, six frames left to everybody else, however often the rest come again");
    check(board.dropped() == 3 * (many - (slots - kept)), "the other two are dropped, and counted");
    // Answered and read, they make place for the two.
    bool exact = true;
    for(std::size_t i = 0; i < slots - kept; ++i) {
        exact = exact && board.read(visitor(i), 0) == request;
    }
    for(std::size_t i = slots - kept; i < many; ++i) {
        board.arrives(visitor(i), 0, request);
        exact = exact && board.read(visitor(i), 0) == request;
    }
    check(exact && board.framesHeld() == 0, "the eight read, the two come again and are taken");
}

}   // namespace

int main() {
    // The holders' windows shut and their peers silent for the keepalive's time.
    UcLogShim::allow("net: frames out and nothing in");
    // More clients than slots.
    UcLogShim::allow("tcp: connection pool full");
    testEightAtOnce();
    testWhatComesBehindIt();
    testItFillsAHole();
    testAFinWithIt();
    testItComesBack();
    testTheFramesOfTheOthers();
    testTheServicePortStaysOpen();
    std::printf(failures ? "\nFAILED: %d check(s)\n" : "\nall checks passed\n", failures);
    return failures == 0 ? 0 : 1;
}

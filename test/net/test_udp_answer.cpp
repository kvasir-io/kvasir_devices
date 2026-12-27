// UdpPort::answer - a service that answers each datagram takes one out of its queue only while the driver's staging
// ring has room for the answer.
//
// 25 datagrams at once came to a board whose ring holds 16, 4 of them kept for what cannot wait
// (Traits::txStagingReserve). The echo took all of them out of its socket and the ring refused what found no room:
// 21 came back. Nothing was short but time - the next pass had room again.
//
// What waits must not wait for ever, though, nor hold up what could go: a ring that never empties, a link that goes
// away, a neighbour whose hardware address is not known, another service before this one that fills the ring in every
// pass.

#include "HostEnvironment.hpp"
#include "kvasir/Net/TxStagingRing.hpp"
#include "kvasir/Net/UdpPort.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <numeric>
#include <optional>
#include <random>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

using namespace Kvasir::Net;
using NetFuzz::FuzzClock;
using namespace std::chrono_literals;

namespace {

int failures = 0;
int checks   = 0;

void check(bool               ok,
           std::string const& what) {
    ++checks;
    if(!ok) { ++failures; }
    std::printf("  %-118s %s\n", what.c_str(), ok ? "ok" : "FAILED");
}

// A radio's ring and receive queues; service ports have sockets of their own.
template<std::size_t Reserve>
struct Sizing : BaseNetTraits {
    static constexpr PacketSizing  packets{.count = 64, .largeSlots = 2};
    static constexpr UdpSizing     udp{.sockets          = 4,
                                       .rxDatagrams      = 16,
                                       .serviceSockets   = 2,
                                       .serviceDatagrams = 2};
    static constexpr ServiceSizing services{.txStagingFrames = 16, .txStagingReserve = Reserve};
};

template<std::size_t Reserve>
struct Config {
    using Traits = ResolvedTraits<Sizing<Reserve>>;

    static constexpr MacAddress mac{"02:00:00:00:00:01"};

    static constexpr std::string_view hostname = "answer";

    static constexpr StaticIpConfig ipConfig{"192.0.2.50"_ip,
                                             "192.0.2.1"_gateway,
                                             "255.255.255.0"_subnet_mask};
};

constexpr Ipv4Address ours{"192.0.2.50"};
constexpr Ipv4Address known{"192.0.2.60"};
constexpr Ipv4Address stranger{"192.0.2.61"};
constexpr MacAddress  peerMac{"02:00:00:00:00:02"};

// Datagram `number` from `from`, port 40000, to our `port`: RFC 791 section 3.1, RFC 768 (no checksum).
std::vector<std::byte> datagram(Ipv4Address   from,
                                std::uint16_t port,
                                std::uint8_t  number) {
    std::vector<std::byte> frame(14 + 20 + 8 + 9);
    auto const             out = std::span<std::byte>{frame};
    std::ranges::copy(MacAddress{"02:00:00:00:00:01"}.octets, out.begin());
    std::ranges::copy(peerMac.octets, out.begin() + 6);
    storeBigEndian<std::uint16_t>(out, 12, 0x0800);
    auto const ip = out.subspan(14);
    ip[0]         = std::byte{0x45};
    storeBigEndian<std::uint16_t>(ip, 2, 20 + 8 + 9);
    ip[8] = std::byte{64};
    ip[9] = std::byte{17};
    std::ranges::copy(from.octets, ip.begin() + 12);
    std::ranges::copy(ours.octets, ip.begin() + 16);
    storeBigEndian<std::uint16_t>(ip, 10, ipChecksum(std::span<std::byte const>{ip.first(20)}));
    auto const udp = ip.subspan(20);
    storeBigEndian<std::uint16_t>(udp, 0, 40000);
    storeBigEndian<std::uint16_t>(udp, 2, port);
    storeBigEndian<std::uint16_t>(udp, 4, 8 + 9);
    udp[8] = std::byte{number};
    return frame;
}

struct Sent {
    std::uint16_t port{};
    std::uint8_t  number{};

    friend bool operator==(Sent const&,
                           Sent const&) = default;
};

template<std::size_t Reserve>
struct Board {
    using Traits    = typename Config<Reserve>::Traits;
    using Stack     = NetStack<FuzzClock, Config<Reserve>>;
    using Clock     = FuzzClock;
    using UdpSocket = Kvasir::Net::UdpSocket<Stack>;

    Stack                 stack{NetFuzz::testKey(0xa25)};
    TxStagingRing<Traits> ring{};
    std::vector<Sent>     wire{};

    Board() {
        FuzzClock::reset();
        FuzzClock::advance(1s);
        stack.host.packetSink    = PacketSink<Traits>::template bind<&Board::stage>(*this);
        stack.host.ip            = ours;
        stack.host.gateway       = Config<Reserve>::ipConfig.gateway;
        stack.host.subnet        = Config<Reserve>::ipConfig.subnetMask;
        stack.host.mac           = Config<Reserve>::mac;
        stack.dhcpClient.enabled = false;
        stack.dhcpv6.enabled     = false;
        stack.host.stagesInto(ring);
        stack.arp.insert(known, peerMac, FuzzClock::now());
    }

    Board(Board const&)            = delete;
    Board& operator=(Board const&) = delete;

    bool stage(Packet<Traits>&& frame) { return ring.push(std::move(frame)); }

    // What UdpPort asks a driver for.
    UdpSocket openUdp(std::uint16_t port,
                      PortClass     which) {
        return stack.openUdp(port, which);
    }

    void arrive(std::uint16_t port,
                std::uint8_t  first,
                std::uint8_t  count,
                Ipv4Address   from = known) {
        for(std::uint8_t i = 0; i < count; ++i) {
            auto frame = datagram(from, port, static_cast<std::uint8_t>(first + i));
            stack.onFrame(std::span<std::byte>{frame}, FuzzClock::now());
        }
    }

    // The driver sends `most` frames; the datagrams among them are kept.
    void drain(std::size_t most) {
        for(; most != 0 && !ring.empty(); --most) {
            auto const frame = std::span<std::byte const>{ring.front()->data()};
            NetFuzz::requireWellFormed(frame, stack.host.mac);
            if(loadBigEndian<std::uint16_t>(frame, 12) == 0x0800 && frame[14 + 9] == std::byte{17})
            {
                wire.push_back({loadBigEndian<std::uint16_t>(frame, 14 + 20),
                                std::to_integer<std::uint8_t>(frame[14 + 20 + 8])});
            }
            ring.pop();
        }
    }

    [[nodiscard]] std::vector<Sent> sent() { return std::exchange(wire, {}); }

    [[nodiscard]] auto const& stats() const { return stack.host.stats; }
};

std::vector<Sent> numbered(std::uint16_t port,
                           std::uint8_t  first,
                           std::uint8_t  count) {
    std::vector<Sent> all(count);
    for(std::uint8_t i = 0; i < count; ++i) {
        all[i] = {port, static_cast<std::uint8_t>(first + i)};
    }
    return all;
}

constexpr std::uint16_t echoPort  = 9000;
constexpr std::uint16_t otherPort = 9001;

// An echo: the datagram goes back in the packet it came in, or copied out of the service's buffer.
template<typename Port>
void echo(Port& port) {
    port.answer([&](auto& d) { (void)port->reply(d, std::move(d.pkt)); });
}

template<typename Port>
void echoCopied(Port& port) {
    port.template answer<64>(
      [&](auto& d) { (void)port->reply(d, std::span<std::byte const>{d.data}); });
}

template<std::size_t Reserve>
void testABurstComesBackWhole(bool copied) {
    std::string const name
      = std::to_string(Reserve) + " kept, " + (copied ? "copied" : "in place") + ": ";
    Board<Reserve>          board;
    UdpPort<Board<Reserve>> port{board, echoPort};
    (void)port.open();
    auto const answer = [&] {
        if(copied) {
            echoCopied(port);
        } else {
            echo(port);
        }
    };
    std::size_t const free = board.stack.pool.available();
    // 25 at once, of which a pass reads 16; four frames leave in a pass.
    board.arrive(echoPort, 0, 16);
    answer();
    check(board.ring.size() == 16 - Reserve,
          name + "as many answers as there is room for (" + std::to_string(board.ring.size())
            + ")");
    board.drain(4);
    board.arrive(echoPort, 16, 9);
    for(int pass = 0; pass < 10; ++pass) {
        answer();
        board.drain(4);
        FuzzClock::advance(1ms);
    }
    auto const came = board.sent();
    check(came == numbered(echoPort, 0, 25),
          name + "25 at once, " + std::to_string(came.size()) + " back, in their order");
    check(board.stats().udpSendRefused == 0 && board.stats().udpDroppedNoRoom == 0,
          name + "  none refused, none dropped");
    check(board.stack.pool.available() == free, name + "  every packet back in the pool");
}

// The queue is the limit: what comes to a full one is dropped, the newest, and counted there.
void testWhatTheQueueDoesNotHoldIsDropped() {
    Board<4>          board;
    UdpPort<Board<4>> port{board, echoPort};
    (void)port.open();
    board.arrive(echoPort, 0, 16);
    echo(port);   // 12 staged, 4 wait
    board.arrive(echoPort, 16, 14);
    for(int pass = 0; pass < 10; ++pass) {
        board.drain(4);
        echo(port);
    }
    check(board.sent() == numbered(echoPort, 0, 28) && board.stats().udpDroppedNoRoom == 2
            && board.stats().udpSendRefused == 0,
          "30 at once and a queue of 16: the last two find no place and are counted, 28 come back");
}

// A ring nothing leaves any more: the datagrams wait a second, then their packets go back to the pool.
void testTheWaitHasAnEnd() {
    Board<4>          board;
    UdpPort<Board<4>> port{board, echoPort};
    (void)port.open();
    board.arrive(echoPort, 0, 16);
    echo(port);
    std::size_t const staged = board.stack.pool.available();
    for(int ms = 0; ms < 999; ++ms) {
        FuzzClock::advance(1ms);
        echo(port);
    }
    check(port->pending() && board.stack.pool.available() == staged
            && board.stats().udpSendRefused == 0,
          "a ring nothing leaves: what found no room waits");
    FuzzClock::advance(1ms);
    echo(port);
    check(!port->pending() && board.stack.pool.available() == staged + 4
            && board.stats().udpSendRefused == 4,
          "  for a second, then it is given up: four packets free again, four answers counted as "
          "refused");
    board.arrive(echoPort, 16, 3);
    FuzzClock::advance(10s);
    echo(port);
    check(port->pending(), "  what comes later has a second of its own");
    board.drain(4);
    echo(port);
    board.drain(16);
    auto expected = numbered(echoPort, 0, 12);
    expected.append_range(numbered(echoPort, 16, 3));
    check(board.sent() == expected, "  and is answered when the ring empties");
}

// The end is for a port that finds no room, not for one that is slow: each answer that leaves starts it again.
void testASlowRingIsNotAStuckOne() {
    Board<4>          board;
    UdpPort<Board<4>> port{board, echoPort};
    (void)port.open();
    board.arrive(echoPort, 0, 16);
    for(int pass = 0; pass < 16; ++pass) {
        echo(port);
        FuzzClock::advance(900ms);
        board.drain(1);
    }
    check(board.sent() == numbered(echoPort, 0, 16) && board.stats().udpSendRefused == 0,
          "a frame every 0.9 s: slow, and every one is answered");
}

// The main loop stood still for longer than the wait: the datagrams are read late, not given up.
void testALateReaderAnswers() {
    Board<4>          board;
    UdpPort<Board<4>> port{board, echoPort};
    (void)port.open();
    board.arrive(echoPort, 0, 16);
    echo(port);
    board.drain(16);
    FuzzClock::advance(5s);
    echo(port);
    board.drain(16);
    check(board.sent() == numbered(echoPort, 0, 16) && board.stats().udpSendRefused == 0,
          "five seconds between two passes, and room: answered, not given up");
}

// A link that goes takes the waiting datagrams with it. Services are pumped only while it is ready: they stayed, a
// packet each, and were answered on the next link.
void testTheLinkTakesThemWithIt() {
    Board<4>          board;
    UdpPort<Board<4>> port{board, echoPort};
    UdpPort<Board<4>> requests{board, otherPort, PortClass::service};
    (void)port.open();
    (void)requests.open();
    std::size_t const free = board.stack.pool.available();
    board.arrive(echoPort, 0, 16);
    echo(port);
    board.arrive(otherPort, 0, 1);
    (void)board.ring.clear();   // as every driver does
    board.stack.onLinkLost(FuzzClock::now());
    check(board.stack.pool.available() == free && board.stats().udpEvicted == 5,
          "the link goes: the four that waited and a request nobody had read yet go too, counted");
    FuzzClock::advance(60s);
    board.stack.host.ip = ours;
    board.stack.arp.insert(known, peerMac, FuzzClock::now());
    echo(port);
    board.drain(16);
    check(board.sent().empty() && port.open(),
          "  a minute later nothing old is sent, the port is still open");
    board.arrive(echoPort, 40, 2);
    echo(port);
    board.drain(16);
    check(board.sent() == numbered(echoPort, 40, 2), "  and answers what comes now");
}

// How long a queue waited says nothing about the next one: whoever emptied it, what comes afterwards and finds the
// ring still full has a second of its own.
enum class EmptiedBy : std::uint8_t { reset, link, linkUnseen, service, receive };

void testANewQueueHasItsOwnSecond(EmptiedBy who,
                                  bool      copied) {
    constexpr std::array names{"reset()",
                               "a link that went",
                               "a link that went, no pass meanwhile",
                               "service()",
                               "receive()"};
    std::string const    name = copied ? "copied: " : "in place: ";
    Board<4>             board;
    UdpPort<Board<4>>    port{board, echoPort};
    auto const           answer = [&] {
        if(copied) {
            echoCopied(port);
        } else {
            echo(port);
        }
    };
    (void)port.open();
    board.arrive(echoPort, 0, 16);
    answer();
    int read = 0;
    switch(who) {
    case EmptiedBy::reset:
        port.reset();
        (void)port.open();
        break;
    case EmptiedBy::link:
    case EmptiedBy::linkUnseen:
        board.stack.onLinkLost(FuzzClock::now());
        board.stack.host.ip = ours;
        if(who == EmptiedBy::link) { answer(); }
        break;
    case EmptiedBy::service: port.service([&](auto&) { ++read; }); break;
    case EmptiedBy::receive:
        while(auto const datagram = port->receive()) { ++read; }
        break;
    }
    bool const byHand = who == EmptiedBy::service || who == EmptiedBy::receive;
    FuzzClock::advance(5s);
    board.arrive(echoPort, 16, 1);
    answer();
    check(port->pending() && board.stats().udpSendRefused == 0 && read == (byHand ? 4 : 0),
          name + "the queue emptied by " + names[std::to_underlying(who)]
            + ", the ring still full: what comes next waits its own second");
    FuzzClock::advance(999ms);
    answer();
    check(port->pending() && board.stats().udpSendRefused == 0, name + "  the whole of it");
    FuzzClock::advance(1ms);
    answer();
    check(!port->pending() && board.stats().udpSendRefused == 1, name + "  and no more");
}

// The link goes, or the port is given back, while the handler still reads its datagram.
void testGoneUnderTheHandler(bool copied,
                             bool byReset) {
    Board<4>          board;
    UdpPort<Board<4>> port{board, echoPort};
    (void)port.open();
    std::size_t const free = board.stack.pool.available();
    board.arrive(echoPort, 7, 3);
    int        handed  = 0;
    unsigned   sum     = 0;
    auto const handler = [&](auto& d) {
        ++handed;
        if(byReset) {
            port.reset();
        } else {
            board.stack.onLinkLost(FuzzClock::now());
        }
        for(std::byte const octet : d.data) { sum += std::to_integer<unsigned>(octet); }
    };
    if(copied) {
        port.template answer<64>(handler);
    } else {
        port.answer(handler);
    }
    check(
      handed == 1 && sum == 7 && board.stack.pool.available() == free,
      std::string{copied ? "copied" : "in place"} + ", " + (byReset ? "reset()" : "the link goes")
        + " under the handler: its octets stay, the others are not handed over, no packet is lost");
}

// An answer whose neighbour is not known waits in the neighbour cache: those behind it leave.
void testAStrangerHoldsUpNobody() {
    Board<4>          board;
    UdpPort<Board<4>> port{board, echoPort};
    (void)port.open();
    board.arrive(echoPort, 100, 1, stranger);
    board.arrive(echoPort, 0, 8);
    echo(port);
    board.drain(16);
    check(board.sent() == numbered(echoPort, 0, 8) && !port->pending(),
          "an answer to a neighbour not known yet: the eight behind it leave in the same pass");
    board.stack.arp.learn(stranger, peerMac, FuzzClock::now());
    board.drain(16);
    check(board.sent() == numbered(echoPort, 100, 1), "  and it leaves when that one answers");
}

// Services have their turn in the order of their group, as with service(): the first takes the room there is.
void testTheTurnsStayAsTheyAre() {
    Board<4>          board;
    UdpPort<Board<4>> first{board, echoPort};
    UdpPort<Board<4>> second{board, otherPort};
    (void)first.open();
    (void)second.open();
    board.arrive(otherPort, 0, 6);
    board.arrive(echoPort, 0, 10);
    for(int pass = 0; pass < 6; ++pass) {
        echo(first);
        echo(second);
        board.drain(4);
    }
    auto expected = numbered(echoPort, 0, 10);
    expected.append_range(numbered(otherPort, 0, 6));
    check(board.sent() == expected && board.stats().udpSendRefused == 0,
          "two services, sixteen answers for twelve places: the first one's, then the second's, "
          "none lost");

    // The first one is asked more than the ring takes, in every pass.
    board.arrive(otherPort, 50, 6);
    std::uint32_t const refused = board.stats().udpSendRefused;
    int                 waited  = 0;
    echo(first);
    board.arrive(echoPort, 0, 16);
    echo(first);
    for(; second->pending() && waited < 5000; ++waited) {
        echo(second);
        FuzzClock::advance(1ms);
        board.drain(4);
        board.arrive(echoPort, 0, 8);
        echo(first);
    }
    check(waited >= 1000 && waited <= 1002 && board.stats().udpSendRefused == refused + 6,
          "a flood of the first one's leaves the second no room: given up after a second ("
            + std::to_string(waited) + " ms), and counted");
}

// While a question of the stack's own waits for a place a bulk port leaves one free, without a reserve as well; a
// service port takes the last ones.
void testWhoMayTakeTheLastPlaces() {
    Board<0>          board;
    UdpPort<Board<0>> bulk{board, echoPort};
    UdpPort<Board<0>> service{board, otherPort, PortClass::service};
    (void)bulk.open();
    (void)service.open();
    board.arrive(echoPort, 0, 16);
    board.stack.host.questionWaits = true;
    echo(bulk);
    check(board.ring.size() == 15 && bulk->pending() && board.stats().udpSendRefused == 0,
          "no reserve, a question waits: one place is left for it");
    board.arrive(otherPort, 0, 1);
    echo(service);
    check(board.ring.full() && !service->pending(), "  a service port may take it");
    board.stack.host.questionWaits = false;
    board.drain(1);
    echo(bulk);
    check(board.ring.full() && !bulk->pending(), "  no question: a bulk one too");
}

void testAPortWithoutASocketIsHarmless() {
    Board<4>                                  board;
    std::vector<typename Board<4>::UdpSocket> held;
    for(std::uint16_t i = 0; i < 16; ++i) {
        auto socket = board.stack.openUdp(static_cast<std::uint16_t>(9100 + i));
        if(!socket) { break; }
        held.push_back(std::move(socket));
    }
    UdpPort<Board<4>> port{board, echoPort};
    echo(port);
    echoCopied(port);
    check(!static_cast<bool>(port) && !port->roomToSend(),
          "no socket to be had: nothing to answer");
    held.clear();
    echo(port);
    check(static_cast<bool>(port) && port->roomToSend(),
          "  and answer() opens the port once there is one");
}

// What a walk met: without these it would say nothing about a full ring.
struct Met {
    std::uint32_t answered{};
    std::uint32_t waits{};
    std::uint32_t givenUp{};
    std::uint32_t goneWithTheLink{};
};

// Datagrams come, passes are made, frames leave, time goes by, the application reads one or all by hand, the link goes,
// a port is given back - in any order, a bulk and a service port in front of one ring. Beside it the plainest model of
// what UdpPort.hpp promises; after each step both hold the same.
template<std::size_t Reserve>
class Walk {
public:
    Walk(std::uint32_t seed,
         Met&          met)
      : random_{seed}
      , met_{met} {
        for(auto& side : sides_) { (void)side.port.open(); }
    }

    // Whether board and model still agree.
    [[nodiscard]] bool step() {
        Side& side = sides_[below(4) == 0 ? 1 : 0];
        same_      = true;
        if(auto const what = below(64); what < 14) {
            arrive(side, 1 + below(side.bulk ? 12 : 3));
        } else if(what < 58) {
            answer(side);
        } else if(what < 60) {
            readByHand(side, what == 58);
        } else if(what == 60) {
            side.port.reset();
            (void)side.port.open();
            (void)side.emptied();
        } else if(what == 61) {
            loseTheLink();
        } else {
            board_.stack.host.questionWaits = !board_.stack.host.questionWaits;
        }
        if(below(3) == 0) { leave(1 + below(4)); }
        FuzzClock::advance(std::chrono::milliseconds{below(8) == 0 ? below(1500) : below(60)});
        board_.stack.arp.insert(known, peerMac, FuzzClock::now());
        return same_ && agree();
    }

private:
    struct Side {
        UdpPort<Board<Reserve>>              port;
        std::uint16_t                        number;
        bool                                 bulk;
        std::size_t                          places;
        std::deque<std::uint8_t>             waiting{};
        std::optional<FuzzClock::time_point> since{};

        void taken() {
            waiting.pop_front();
            since.reset();
        }

        std::uint32_t emptied() {
            auto const held = static_cast<std::uint32_t>(waiting.size());
            waiting.clear();
            since.reset();
            return held;
        }
    };

    std::uint32_t below(std::uint32_t end) { return static_cast<std::uint32_t>(random_() % end); }

    void arrive(Side&         side,
                std::uint32_t count) {
        for(; count != 0; --count, ++next_) {
            board_.arrive(side.number, next_, 1);
            if(side.waiting.size() == side.places) {
                ++noRoom_;
            } else {
                side.waiting.push_back(next_);
            }
        }
    }

    void answer(Side& side) {
        if(below(2) == 0) {
            echo(side.port);
        } else {
            echoCopied(side.port);
        }
        std::size_t kept = 0;   // a service port may take the last places as well
        if(side.bulk) { kept = Reserve != 0 || !board_.stack.host.questionWaits ? Reserve : 1; }
        for(; !side.waiting.empty() && staged_.size() + kept < 16; ++met_.answered) {
            staged_.push_back({side.number, side.waiting.front()});
            side.taken();
        }
        if(side.waiting.empty()) { return; }
        if(!side.since) {
            side.since = FuzzClock::now();
            ++met_.waits;
        } else if(FuzzClock::now() - *side.since >= 1s) {
            refused_ += side.emptied();
            ++met_.givenUp;
        }
    }

    void readByHand(Side& side,
                    bool  all) {
        auto const read = [&](auto& d) {
            same_ = same_ && !side.waiting.empty() && d.data[0] == std::byte{side.waiting.front()};
            if(!side.waiting.empty()) { side.taken(); }
        };
        if(all) {
            side.port.service(read);
            same_ = same_ && side.waiting.empty();
        } else if(auto d = side.port->receive()) {
            read(*d);
        }
    }

    void loseTheLink() {
        (void)board_.ring.clear();
        staged_.clear();
        board_.stack.onLinkLost(FuzzClock::now());
        board_.stack.host.ip = ours;
        for(auto& side : sides_) {
            std::uint32_t const held = side.emptied();
            evicted_ += held;
            met_.goneWithTheLink += held;
        }
    }

    void leave(std::size_t frames) {
        board_.drain(frames);
        for(Sent const& frame : board_.sent()) {
            same_ = same_ && !staged_.empty() && staged_.front() == frame;
            if(!staged_.empty()) { staged_.pop_front(); }
        }
    }

    [[nodiscard]] bool agree() const {
        std::size_t held = staged_.size();
        for(auto const& side : sides_) {
            if(side.port->pending() == side.waiting.empty()) { return false; }
            held += side.waiting.size();
        }
        auto const& stats = board_.stats();
        return board_.ring.size() == staged_.size() && board_.stack.pool.available() == free_ - held
            && stats.udpSendRefused == refused_ && stats.udpDroppedNoRoom == noRoom_
            && stats.udpEvicted == evicted_;
    }

    std::mt19937        random_;
    Met&                met_;
    Board<Reserve>      board_{};
    std::array<Side, 2> sides_{
      Side{    {board_, echoPort, PortClass::bulk},  echoPort,  true, 16},
      Side{{board_, otherPort, PortClass::service}, otherPort, false,  2}
    };
    std::deque<Sent> staged_{};
    std::size_t   free_{board_.stack.pool.available()};   // no port takes a packet until one comes
    std::uint32_t refused_{};
    std::uint32_t noRoom_{};
    std::uint32_t evicted_{};
    std::uint8_t  next_{};
    bool          same_{true};
};

template<std::size_t Reserve>
void testAWalkGoesAsTheModelSays() {
    Met         met;
    std::string where;
    for(std::uint32_t seed = 1; seed <= 200 && where.empty(); ++seed) {
        Walk<Reserve> walk{seed, met};
        for(int step = 0; step < 400 && where.empty(); ++step) {
            if(!walk.step()) {
                where
                  = "; differs at seed " + std::to_string(seed) + ", step " + std::to_string(step);
            }
        }
    }
    check(where.empty() && met.answered > 10000 && met.waits > 1000 && met.givenUp > 100
            && met.goneWithTheLink > 100,
          std::to_string(Reserve) + " kept, any order: " + std::to_string(met.answered)
            + " answered, the ring was full " + std::to_string(met.waits) + " times, given up "
            + std::to_string(met.givenUp) + ", gone with the link "
            + std::to_string(met.goneWithTheLink) + where);
}

}   // namespace

int main() {
    std::printf("a service that answers waits for room\n");
    for(bool const copied : {false, true}) {
        testABurstComesBackWhole<4>(copied);
        testABurstComesBackWhole<0>(copied);
    }
    testWhatTheQueueDoesNotHoldIsDropped();
    testTheWaitHasAnEnd();
    testASlowRingIsNotAStuckOne();
    testALateReaderAnswers();
    testTheLinkTakesThemWithIt();
    for(bool const copied : {false, true}) {
        for(auto const who : {EmptiedBy::reset,
                              EmptiedBy::link,
                              EmptiedBy::linkUnseen,
                              EmptiedBy::service,
                              EmptiedBy::receive})
        {
            testANewQueueHasItsOwnSecond(who, copied);
        }
        testGoneUnderTheHandler(copied, false);
        testGoneUnderTheHandler(copied, true);
    }
    testAStrangerHoldsUpNobody();
    testTheTurnsStayAsTheyAre();
    testWhoMayTakeTheLastPlaces();
    testAPortWithoutASocketIsHarmless();
    testAWalkGoesAsTheModelSays<4>();
    testAWalkGoesAsTheModelSays<0>();

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

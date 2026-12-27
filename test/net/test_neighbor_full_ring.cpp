// Neighbour discovery in front of a full staging ring, for both families.
//
// A driver whose ring is full takes no frame. A question of the cache's that it refused was sent to nobody: RFC 4861
// section 7.3.3 deletes a neighbour when "no response is received after ... sending the MAX_UNICAST_SOLICIT
// solicitations", and one it was never sent cannot answer. So a refused probe, or a refused question to everybody, is
// neither counted nor waited for - it goes on a later pass, not built anew by every frame meanwhile - and an answer of
// ours that is refused is counted. And a flood of datagrams leaves the ring's reserve (Traits::txStagingReserve) free,
// as TCP's new data does, so that all of these find room.
//
// The driver is the test: a ring of six frames that empties once a millisecond, unless told not to; what it refuses is
// counted by kind. serviceSlow() runs every four milliseconds, as the drivers run it.

#include "HostEnvironment.hpp"
#include "kvasir/Net/Checksum.hpp"
#include "kvasir/Net/Mdns.hpp"
#include "kvasir/Net/NetStack.hpp"
#include "kvasir/Net/TxStagingRing.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

using namespace Kvasir::Net;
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

template<std::size_t Reserve>
struct Sizing : NetFuzz::FuzzSizing {
    // Packets enough that a source may fill the ring (PacketPool::sourceFrames).
    static constexpr PacketSizing  packets{.count = 24, .largeSlots = 1};
    static constexpr ServiceSizing services{.txStagingFrames = 6, .txStagingReserve = Reserve};
};

template<std::size_t Reserve>
struct Config {
    using Traits = ResolvedTraits<Sizing<Reserve>>;

    static constexpr MacAddress       mac      = "02:00:00:00:00:01"_mac;
    static constexpr std::string_view hostname = "full-ring";
    static constexpr StaticIpConfig   ipConfig{"192.0.2.50"_ip,
                                               "192.0.2.1"_gateway,
                                               "255.255.255.0"_subnet_mask};
};

MacAddress const ourMac{"02:00:00:00:00:01"};
MacAddress const neighbourMac{"02:00:00:00:00:02"};
MacAddress const everybody{"ff:ff:ff:ff:ff:ff"};

// The two families' addresses of one role.
struct Family {
    char const* name;
    IpAddr      ours;
    IpAddr      neighbour;
    IpAddr      stranger;   // on the link, its hardware address not known
};

Family const v4{"IPv4: ",
                IpAddr{Ipv4Address{"192.0.2.50"}},
                IpAddr{Ipv4Address{"192.0.2.60"}},
                IpAddr{Ipv4Address{"192.0.2.70"}}};
Family const v6{"IPv6: ",
                IpAddr{linkLocalFromMac(ourMac)},
                IpAddr{Ipv6Address{"fe80::2"}},
                IpAddr{Ipv6Address{"fe80::7"}}};

enum class Kind : std::uint8_t { question, answer, other };

struct Seen {
    Kind                  kind{Kind::other};
    IpAddr                target{};   // whom a question is about
    MacAddress            to{};
    FuzzClock::time_point at{};
};

// RFC 826: the operation at octet 6 (1 request, 2 reply), the target protocol address at 24. RFC 4861 sections 4.3 and
// 4.4: ICMPv6 type 135 (solicitation) or 136 (advertisement), the target at octet 8 of the message.
[[nodiscard]] Seen read(std::span<std::byte const> frame) {
    Seen seen{.at = FuzzClock::now()};
    std::ranges::copy(frame.first(6), seen.to.octets.begin());
    auto const type = loadBigEndian<std::uint16_t>(frame, 12);
    auto const body = frame.subspan(14);
    if(type == 0x0806) {
        bool const request = loadBigEndian<std::uint16_t>(body, 6) == 1;
        seen.kind          = request ? Kind::question : Kind::answer;
        seen.target        = IpAddr{Ipv4Address{body.subspan(24).first<4>()}};
    } else if(type == 0x86dd && body.size() >= 40 + 24 && body[6] == std::byte{58}
              && (body[40] == std::byte{135} || body[40] == std::byte{136}))
    {
        // From the unspecified address: duplicate address detection's, not the cache's (RFC 4862 section 5.4.2).
        bool const ofTheCache = !Ipv6Address{body.subspan(8).first<16>()}.isUnspecified();
        if(body[40] == std::byte{136}) {
            seen.kind = Kind::answer;
        } else if(ofTheCache) {
            seen.kind = Kind::question;
        }
        seen.target = IpAddr{Ipv6Address{body.subspan(48).first<16>()}};
    }
    return seen;
}

template<std::size_t Reserve = 0>
struct Board {
    using Traits = typename Config<Reserve>::Traits;
    using Stack  = NetStack<FuzzClock, Config<Reserve>>;

    Stack                      stack{NetFuzz::testKey(0x4eb)};
    TxStagingRing<Traits>      ring{};
    bool                       stuck{false};      // nothing leaves the ring
    bool                       refusing{false};   // and it takes nothing
    std::size_t                refusals{0};       // so many frames more, whatever the ring
    std::vector<Seen>          wire{};
    std::size_t                questionsRefused{0};
    std::size_t                answersRefused{0};
    NetFuzz::NeighborResponder peers{};
    unsigned                   milliseconds{0};

    Board() {
        FuzzClock::reset();
        FuzzClock::advance(1s);
        stack.host.packetSink    = PacketSink<Traits>::template bind<&Board::stage>(*this);
        stack.host.ip            = Config<Reserve>::ipConfig.ownIp;
        stack.host.gateway       = Config<Reserve>::ipConfig.gateway;
        stack.host.subnet        = Config<Reserve>::ipConfig.subnetMask;
        stack.host.mac           = Config<Reserve>::mac;
        stack.host.v6LinkLocal   = linkLocalFromMac(stack.host.mac);
        stack.dhcpClient.enabled = false;
        stack.dhcpv6.enabled     = false;
        stack.host.stagesInto(ring);
        // Known, and confirmed by nothing: as a neighbour is whose hardware address came with its own question.
        stack.arp.insert(v4.neighbour.v4(), neighbourMac, FuzzClock::now());
        stack.ndp.insert(v6.neighbour.v6(), neighbourMac, FuzzClock::now());
    }

    Board(Board const&)            = delete;
    Board& operator=(Board const&) = delete;

    bool stage(Packet<Traits>&& frame) {
        Seen const offered = read(frame.data());
        if(refusals != 0) {
            --refusals;
        } else if(!refusing && ring.push(std::move(frame))) {
            return true;
        }
        questionsRefused += offered.kind == Kind::question ? 1U : 0U;
        answersRefused += offered.kind == Kind::answer ? 1U : 0U;
        return false;
    }

    void run(std::chrono::milliseconds time) {
        for(; time.count() > 0; time -= 1ms) {
            FuzzClock::advance(1ms);
            peers.answer(stack);
            drain(ring.size());
            service();
        }
    }

    // A pass of a driver that sends one frame a millisecond, after the stack's timers: what `source` puts back
    // whenever it may, the timers find in their way.
    void pass(auto&         source,
              IpAddr const& to) {
        fill(source, to);
        FuzzClock::advance(1ms);
        peers.answer(stack);
        service();
        drain(1);
    }

    void fill(auto&         source,
              IpAddr const& to) {
        std::array<std::byte, 8> const datagram{};
        for(int i = 0;
            i < 12 && ok(source.sendTo(UdpEndpoint{to, 9}, std::span<std::byte const>{datagram}));
            ++i)
        {}
    }

    void drain(std::size_t most) {
        for(; !stuck && most != 0 && !ring.empty(); --most) {
            auto const frame = ring.front()->data();
            NetFuzz::requireWellFormed(frame, stack.host.mac);
            wire.push_back(read(frame));
            peers.look(frame);
            ring.pop();
        }
    }

    void service() {
        stack.serviceFast(FuzzClock::now());
        if(++milliseconds % 4 == 0) { stack.serviceSlow(FuzzClock::now()); }
    }

    // The questions about `target` that left, since the last time this was asked.
    [[nodiscard]] std::vector<Seen> questions(IpAddr const& target) {
        auto found = std::exchange(wire, {});
        std::erase_if(found, [&](Seen const& seen) {
            return seen.kind != Kind::question || !(seen.target == target);
        });
        return found;
    }

    template<typename Visitor>
    auto cacheOf(IpAddr const& address,
                 Visitor&&     visit) {
        return address.isV4() ? visit(stack.arp, address.v4()) : visit(stack.ndp, address.v6());
    }

    [[nodiscard]] bool known(IpAddr const& address) {
        return cacheOf(address,
                       [](auto& cache, auto const& in) { return cache.lookup(in).has_value(); });
    }

    [[nodiscard]] bool reachable(IpAddr const& address) {
        return cacheOf(address, [](auto& cache, auto const& in) {
            return cache.isReachable(in, FuzzClock::now());
        });
    }

    [[nodiscard]] auto const& stats() const { return stack.host.stats; }
};

constexpr std::array<std::byte, 8> datagram{};

template<typename Socket>
SendResult sendTo(Socket&       socket,
                  IpAddr const& to) {
    return socket.sendTo(UdpEndpoint{to, 9}, std::span<std::byte const>{datagram});
}

template<std::size_t Reserve>
void receive(Board<Reserve>&        board,
             std::vector<std::byte> frame) {
    NetFuzz::receiveAccounted(board.stack, std::span<std::byte>{frame}, FuzzClock::now());
}

// The neighbour's question for our address: an ARP request to everybody (RFC 826), or a Neighbor Solicitation to the
// solicited-node group (RFC 4861 section 4.3) - with its Source Link-Layer Address option or, to our unicast address,
// without (section 7.2.2 allows that).
[[nodiscard]] std::vector<std::byte> asked(Family const& family,
                                           bool          withOption = true) {
    if(family.ours.isV4()) {
        std::vector<std::byte> frame(14 + 28);
        auto const             out = std::span<std::byte>{frame};
        std::ranges::copy(everybody.octets, out.begin());
        std::ranges::copy(neighbourMac.octets, out.begin() + 6);
        storeBigEndian<std::uint16_t>(out, 12, 0x0806);
        auto const arp = out.subspan(14);
        storeBigEndian<std::uint16_t>(arp, 0, 1);
        storeBigEndian<std::uint16_t>(arp, 2, 0x0800);
        arp[4] = std::byte{6};
        arp[5] = std::byte{4};
        storeBigEndian<std::uint16_t>(arp, 6, 1);
        std::ranges::copy(neighbourMac.octets, arp.begin() + 8);
        std::ranges::copy(family.neighbour.v4().octets, arp.begin() + 14);
        std::ranges::copy(family.ours.v4().octets, arp.begin() + 24);
        return frame;
    }
    std::size_t const      size  = withOption ? 32 : 24;
    Ipv6Address const      ours  = family.ours.v6();
    Ipv6Address const      group = withOption ? ours.solicitedNode() : ours;
    std::vector<std::byte> frame(14 + 40 + size);
    auto const             out = std::span<std::byte>{frame};
    std::ranges::copy(withOption ? ipv6MulticastMac(group).octets : ourMac.octets, out.begin());
    std::ranges::copy(neighbourMac.octets, out.begin() + 6);
    storeBigEndian<std::uint16_t>(out, 12, 0x86dd);
    auto const header = out.subspan(14);
    header[0]         = std::byte{0x60};
    storeBigEndian<std::uint16_t>(header, 4, static_cast<std::uint16_t>(size));
    header[6] = std::byte{58};
    header[7] = std::byte{255};
    std::ranges::copy(family.neighbour.v6().bytes, header.begin() + 8);
    std::ranges::copy(group.bytes, header.begin() + 24);
    auto const message = header.subspan(40);
    message[0]         = std::byte{135};
    std::ranges::copy(ours.bytes, message.begin() + 8);
    if(withOption) {
        message[24] = std::byte{1};
        message[25] = std::byte{1};
        std::ranges::copy(neighbourMac.octets, message.begin() + 26);
    }
    storeBigEndian<std::uint16_t>(
      message,
      2,
      l4ChecksumV6(family.neighbour.v6(), group, 58, std::span<std::byte const>{message}));
    return frame;
}

[[nodiscard]] std::string ms(FuzzClock::duration time) {
    return std::to_string(time.count()) + " ms";
}

// The board's case: datagrams to a neighbour that sends us as many keep the ring full while the neighbour is due to be
// probed. Three refused probes used to give it up, and what was sent to it was thrown away until it answered a question
// to everybody.
void testANeighbourIsNotGivenUpForProbesThatNeverLeft(Family const& family) {
    std::string const name{family.name};
    Board<>           board;
    auto              socket = board.stack.openUdp(5000, PortClass::service);
    (void)sendTo(socket, family.neighbour);
    board.run(4980ms);
    check(board.questions(family.neighbour).empty(),
          name + "precondition: a datagram to a stale neighbour, its probe not due yet");
    board.refusing = true;
    bool everKnown = true;
    for(int step = 0; step < 40; ++step) {
        (void)sendTo(socket, family.neighbour);
        board.run(100ms);
        everKnown = everKnown && board.known(family.neighbour);
    }
    check(everKnown && board.stats().neighborUnreachable == 0,
          name + "four seconds in which the driver takes no frame: the neighbour is kept");
    check(board.stats().neighborProbesSent == 0,
          name + "  no probe is counted as sent ("
            + std::to_string(board.stats().neighborProbesSent) + ")");
    check(board.questionsRefused > 100 && board.questionsRefused <= 1000,
          name + "  it was tried again and again, once a pass of serviceSlow at most ("
            + std::to_string(board.questionsRefused) + " times)");
    board.peers.answerFor(family.neighbour, neighbourMac);
    board.refusing       = false;
    auto const roomSince = FuzzClock::now();
    board.run(10ms);
    auto const probes = board.questions(family.neighbour);
    check(
      probes.size() == 1 && probes.front().to == neighbourMac
        && probes.front().at - roomSince <= 6ms && board.stats().neighborProbesSent == 1,
      name + "the driver takes frames again: the probe goes at once, one, to the neighbour itself");
    check(board.reachable(family.neighbour), name + "  and its answer confirms the neighbour");
    board.run(3s);
    check(board.questions(family.neighbour).empty(), name + "  nothing more is asked");
}

// RFC 4861 section 7.3.3: MAX_UNICAST_SOLICIT probes, RetransTimer apart and "a node MUST NOT send Neighbor
// Solicitations to the same neighbor more frequently than once every RetransTimer milliseconds" - counted from the one
// that left, however long the ring refused it.
void testThreeProbesLeaveASecondApartWhateverIsRefused(Family const& family) {
    std::string const name{family.name};
    Board<>           board;
    auto              socket = board.stack.openUdp(5000, PortClass::service);
    (void)sendTo(socket, family.neighbour);
    std::vector<Seen>                    probes;
    std::optional<FuzzClock::time_point> gone;
    // Of every 1300 ms the last 700 take nothing.
    for(int step = 0; step < 14'000 && !gone; ++step) {
        board.refusing = step % 1300 >= 600;
        board.run(1ms);
        for(auto const& one : board.questions(family.neighbour)) { probes.push_back(one); }
        if(!board.known(family.neighbour)) { gone = FuzzClock::now(); }
    }
    auto least = FuzzClock::duration::max();
    for(std::size_t i = 1; i < probes.size(); ++i) {
        least = std::min(least, probes[i].at - probes[i - 1].at);
    }
    check(probes.size() == 3 && board.questionsRefused > 0 && least >= 995ms,
          name + "a neighbour that is gone, the driver taking nothing half of the time: three probes leave ("
            + std::to_string(probes.size()) + "), a second apart at least ("
            + ms(probes.size() > 1 ? least : 0ms) + ")");
    check(gone && probes.size() == 3 && *gone - probes.back().at >= 995ms
            && *gone - probes.back().at <= 1010ms && board.stats().neighborUnreachable == 1
            && board.stats().neighborProbesSent == 3,
          name + "  and it is given up a second after the third");
}

// Neither is a neighbour kept for ever because the ring is full: one that is gone, or has another hardware address
// since, has to be given up and asked for anew. A source that puts back whatever has left finds one place less from the
// first refusal on (HostContext::questionWaits), so that the probes leave: their answer, or its absence, decides.
void testAFloodDoesNotKeepTheQuestionsIn(Family const& family) {
    std::string const name = std::string{family.name} + "a source fills the ring, nothing kept: ";
    {
        Board<> board;
        auto    source = board.stack.openUdp(5000, PortClass::bulk);
        board.peers.answerFor(family.neighbour, neighbourMac);
        bool everKnown = true;
        for(int step = 0; step < 12'000; ++step) {
            board.pass(source, family.neighbour);
            everKnown = everKnown && board.known(family.neighbour);
        }
        check(everKnown && board.reachable(family.neighbour) && board.stats().neighborProbesSent > 0
                && board.stats().neighborUnreachable == 0,
              name + "a neighbour that is there is asked, answers and is kept");
        board.fill(source, family.neighbour);
        check(board.ring.full(), name + "  and the source has all six places again");
    }
    {
        Board<>                              board;
        auto                                 source = board.stack.openUdp(5000, PortClass::bulk);
        MacAddress const                     moved{"02:00:00:00:00:03"};
        std::optional<FuzzClock::time_point> gone;
        auto const                           began = FuzzClock::now();
        for(int step = 0; step < 12'000 && !gone; ++step) {
            board.pass(source, family.neighbour);
            if(!board.known(family.neighbour)) { gone = FuzzClock::now(); }
        }
        // Five seconds to the first probe, three probes a second apart.
        check(gone && *gone - began <= 8100ms && board.stats().neighborProbesSent == 3,
              name + "one that is gone is given up after its three probes, "
                + (gone ? ms(*gone - began) : "never") + " after the first datagram");
        board.peers.answerFor(family.neighbour, moved);
        for(int step = 0; step < 20; ++step) { board.pass(source, family.neighbour); }
        auto const found = board.cacheOf(family.neighbour, [](auto& cache, auto const& in) {
            return cache.lookup(in);
        });
        check(found && *found == moved,
              name + "  and asked for anew at once: found at its new hardware address");
    }
    {
        // Only a question of ours keeps a place, and only for as long as it is wanted.
        Board<> board;
        auto    source = board.stack.openUdp(5000, PortClass::bulk);
        board.fill(source, family.neighbour);
        for(int i = 0; i < 20; ++i) { receive(board, asked(family)); }
        board.drain(2);
        board.fill(source, family.neighbour);
        check(board.answersRefused == 20 && board.ring.full(),
              name + "questions from outside whose answers are refused keep nothing free");
        (void)board.cacheOf(family.neighbour, [](auto& cache, auto const&) {
            return cache.probeLastHeard(FuzzClock::now());
        });
        board.drain(2);
        board.fill(source, family.neighbour);
        check(board.questionsRefused == 0 && board.ring.size() == 5,
              name + "one of ours that finds none is not offered, and keeps one place");
        board.cacheOf(family.neighbour, [](auto& cache, auto const&) {
            cache.clear();
            return true;
        });
        board.stack.serviceSlow(FuzzClock::now());
        board.stack.arp.insert(v4.neighbour.v4(), neighbourMac, FuzzClock::now());
        board.stack.ndp.insert(v6.neighbour.v6(), neighbourMac, FuzzClock::now());
        board.fill(source, family.neighbour);
        check(board.ring.full(), name + "  and gives it back when nobody wants to ask any more");
    }
    {
        // Refused by the driver, with room in the ring: it waits as one the ring had no room for does.
        Board<> board;
        auto    source = board.stack.openUdp(5000, PortClass::bulk);
        board.fill(source, family.neighbour);
        board.drain(6);
        board.refusing = true;
        (void)board.cacheOf(family.neighbour, [](auto& cache, auto const&) {
            return cache.probeLastHeard(FuzzClock::now());
        });
        board.refusing = false;
        board.fill(source, family.neighbour);
        check(board.questionsRefused == 1 && board.ring.size() == 5,
              name + "one of ours the driver refuses keeps one place too");
    }
}

// mDNS asks for its name (RFC 6762 section 8.1) from outside the stack's timers, and finds the place whichever of the
// two, the source or the responder, is served first.
void testANameIsAskedForBesideASource() {
    for(bool const sourceFirst : {false, true}) {
        Board<> board;
        auto    source = board.stack.openUdp(5000, PortClass::bulk);
        MdnsResponder<Board<>::Stack, FuzzClock, typename Board<>::Traits> mdns{board.stack};
        bool const started = mdns.start("node");
        auto const began   = FuzzClock::now();
        while(!mdns.established() && FuzzClock::now() - began < 20s) {
            FuzzClock::advance(1ms);
            board.peers.answer(board.stack);
            board.service();
            if(!sourceFirst) { mdns.service(NetFuzz::tick()); }
            board.fill(source, v4.neighbour);
            if(sourceFirst) { mdns.service(NetFuzz::tick()); }
            board.drain(1);
        }
        auto const took = FuzzClock::now() - began;
        check(started && took <= 1100ms,
              std::string{"a name asked for "} + (sourceFirst ? "after" : "before")
                + " the source has had its turn is ours after " + ms(took));
    }
}

// What does not ask for room - a service port, a retransmission - may fill the ring for ever, and a driver may take
// nothing at all. Then time decides: twice as long as the three probes would have taken.
void testAProbeIsNotRefusedForEver(Family const& family) {
    std::string const name{family.name};
    for(bool const nothing : {false, true}) {
        Board<> board;
        auto    source = board.stack.openUdp(5000, PortClass::service);
        (void)sendTo(source, family.neighbour);
        board.run(4900ms);
        board.refusing = nothing;
        std::optional<FuzzClock::time_point> gone;
        auto const                           due = FuzzClock::now() + 100ms;
        for(int step = 0; step < 20'000 && !gone; ++step) {
            board.pass(source, family.neighbour);
            if(!board.known(family.neighbour)) { gone = FuzzClock::now(); }
        }
        check(gone && *gone - due >= 5990ms && *gone - due <= 6020ms
                && board.stats().neighborProbesSent == 0 && board.stats().neighborUnreachable == 1,
              name + (nothing ? "a driver that takes nothing" : "a source that asks for no room")
                + ": the neighbour is given up " + (gone ? ms(*gone - due) : "never")
                + " after its first probe was due");
        board.refusing = false;
        board.peers.answerFor(family.neighbour, neighbourMac);
        (void)sendTo(source, family.neighbour);
        board.run(20ms);
        check(board.known(family.neighbour), name + "  and found again as soon as there is room");
    }
}

// RFC 4861 section 7.2.2 and RFC 1122 section 2.3.2.1: a question a second for an address. One that was refused was not
// asked: the next goes as soon as there is room, not a second later - and until then not one with every datagram.
void testARefusedQuestionIsStillToBeAsked(Family const& family) {
    std::string const name{family.name};
    {
        Board<> board;
        auto    socket = board.stack.openUdp(5000, PortClass::service);
        board.refusing = true;
        bool parked    = true;
        for(int step = 0; step < 200; ++step) {
            parked = ok(sendTo(socket, family.stranger)) && parked;
            board.run(1ms);
        }
        check(parked && board.questionsRefused >= 20 && board.questionsRefused <= 51,
              name + "200 ms of datagrams to an address nobody asked for yet, the driver taking nothing: "
                     "the question is tried every 4 ms ("
                + std::to_string(board.questionsRefused) + ")");
        board.peers.answerFor(family.stranger, neighbourMac);
        board.refusing       = false;
        auto const roomSince = FuzzClock::now();
        board.run(10ms);
        auto const asked = board.questions(family.stranger);
        check(asked.size() == 1 && asked.front().at - roomSince <= 6ms
                && asked.front().to != neighbourMac && board.known(family.stranger),
              name + "  there is room: it goes at once, to everybody, and is answered");
    }
    {
        Board<>           board;
        auto              socket = board.stack.openUdp(5000, PortClass::service);
        std::size_t const free   = board.stack.pool.available();
        board.refusing           = true;
        (void)sendTo(socket, family.stranger);
        board.run(1500ms);
        check(board.questions(family.stranger).empty()
                && board.stats().neighborResolutionFailed == 0,
              name + "one datagram waits for a question that does not leave");
        board.refusing = false;
        board.run(10ms);
        check(board.questions(family.stranger).size() == 1,
              name + "  there is room: it is asked, without another datagram");
        // The datagram's own retry, two seconds after it was sent, comes too soon after this one.
        board.run(980ms);
        check(board.questions(family.stranger).empty(),
              name + "  and not again within a second of the question that left");
        using Traits            = Board<>::Traits;
        auto const howLongItMay = family.ours.isV4()
                                  ? Traits::arpRequestRetry * Traits::arpRequestRetries
                                  : Traits::ndpRetry * Traits::ndpRetries;
        board.run(howLongItMay - 2480ms);
        check(board.stats().neighborResolutionFailed == 1 && board.stack.pool.available() == free,
              name + "  the datagram waits no longer than any other: it is given up");
    }
    {
        // No frame waits - the parking area had no packet for one -, only the record of the question.
        Board<> board;
        board.refusing = true;
        board.run(8ms);
        (void)board.cacheOf(family.neighbour, [](auto& cache, auto const&) {
            return cache.probeLastHeard(FuzzClock::now());
        });
        check(board.questionsRefused == 1
                && !board.cacheOf(family.neighbour,
                                  [](auto& cache, auto const& in) {
                                      return cache.askedRecently(in, FuzzClock::now());
                                  }),
              name + "a refused question asked nobody: no answer to it is waited for");
        board.cacheOf(family.neighbour, [](auto& cache, auto const& in) {
            cache.learn(in, neighbourMac, FuzzClock::now(), /*mayCreate=*/false);
            return true;
        });
        check(!board.reachable(family.neighbour),
              name + "  and an announcement that comes then confirms nothing");
    }
}

// The ring is full whenever the timers look, of what asks for no room, and empty in between: who sends to the address
// finds the place they never do. He may ask himself, a second after the last time.
void testWhoSendsMayAskForWhatTheTimersCannot(Family const& family) {
    std::string const name
      = std::string{family.name} + "the ring full at every pass, empty in between: ";
    Board<> board;
    auto    filler = board.stack.openUdp(5000, PortClass::service);
    auto    sender = board.stack.openUdp(5001, PortClass::service);
    board.peers.answerFor(family.stranger, neighbourMac);
    auto const                           began = FuzzClock::now();
    std::optional<FuzzClock::time_point> found;
    for(int step = 0; step < 5'000 && !found; ++step) {
        board.fill(filler, family.neighbour);
        if(step == 0) { (void)sendTo(sender, family.stranger); }
        FuzzClock::advance(1ms);
        board.peers.answer(board.stack);
        board.service();
        board.drain(board.ring.size());
        (void)sendTo(sender, family.stranger);
        if(board.known(family.stranger)) { found = FuzzClock::now(); }
    }
    check(found && *found - began <= 1010ms && board.questions(family.stranger).size() == 1,
          name + "an address first asked for in vain is found after "
            + (found ? ms(*found - began) : "never"));
}

// "To the same neighbor" is a question to everybody as well (the silent-link watch asks so): refused a moment before a
// probe is due, it goes on the next pass, is the only one that second, and its answer confirms the neighbour.
void testARefusedQuestionAndAProbeAreOne(Family const& family) {
    std::string const name{family.name};
    Board<>           board;
    auto              socket = board.stack.openUdp(5000, PortClass::service);
    (void)sendTo(socket, family.neighbour);
    board.run(4990ms);
    board.peers.answerFor(family.neighbour, neighbourMac);
    board.refusing = true;
    (void)board.cacheOf(family.neighbour, [](auto& cache, auto const&) {
        return cache.probeLastHeard(FuzzClock::now());
    });
    board.refusing = false;
    board.run(900ms);
    check(board.questions(family.neighbour).size() == 1 && board.reachable(family.neighbour),
          name
            + "a question to everybody refused just before a probe is due: one of the two leaves");

    // Refused for longer than a second, and room comes in the middle of a pass: after the question, before the probe.
    Board<> late;
    auto    port = late.stack.openUdp(5000, PortClass::service);
    (void)sendTo(port, family.neighbour);
    late.run(3700ms);
    late.refusing = true;
    (void)late.cacheOf(family.neighbour, [](auto& cache, auto const&) {
        return cache.probeLastHeard(FuzzClock::now());
    });
    late.run(1299ms);
    late.refusing = false;
    late.refusals = 1;
    late.run(900ms);
    check(
      late.questions(family.neighbour).size() == 1 && late.stats().neighborProbesSent == 1,
      name
        + "  room for the probe alone, in the middle of a pass: the question is not asked as well");
}

// Lost, and said: whoever asked asks again.
void testARefusedAnswerIsCounted(Family const& family) {
    std::string const name{family.name};
    Board<>           board;
    board.refusing = true;
    receive(board, asked(family));
    check(board.answersRefused == 1 && board.stats().neighborAnswersRefused == 1,
          name + "the neighbour asks for our address, the driver takes nothing: the answer is lost, and counted");
    if(family.ours.isV6()) {
        receive(board, asked(family, /*withOption=*/false));
        check(board.answersRefused == 2 && board.stats().neighborAnswersRefused == 2,
              name + "  one to a solicitation without its sender's hardware address as well");
    }
    board.refusing = false;
    receive(board, asked(family));
    board.run(1ms);
    check(std::ranges::count(board.wire, Kind::answer, &Seen::kind) == 1
            && board.stats().neighborAnswersRefused == board.answersRefused,
          name + "  asked again with room for it, it is answered, and nothing counted");
    {
        // No packet to build it in: the same, as far as the neighbour can tell.
        std::vector<Packet<typename Board<>::Traits>> taken;
        while(auto packet = board.stack.pool.allocate(64)) { taken.push_back(std::move(packet)); }
        auto const before = board.stats().neighborAnswersRefused;
        receive(board, asked(family));
        check(board.stats().neighborAnswersRefused == before + 1,
              name + "  without a packet to build it in: counted as well");
    }
}

// Traits::txStagingReserve: "what cannot wait" finds room behind a flood of datagrams as behind TCP's new data. The
// stack's own clients, on service ports, send one datagram and wait for its answer: they take the last frames.
template<std::size_t Reserve>
void testAFloodOfDatagramsLeavesTheReserve() {
    std::string const name = "a ring of six, " + std::to_string(Reserve) + " kept: ";
    Board<Reserve>    board;
    auto              bulk    = board.stack.openUdp(5000, PortClass::bulk);
    auto              service = board.stack.openUdp(5001, PortClass::service);
    board.stuck               = true;
    std::size_t const free    = board.stack.pool.available();
    std::size_t       queued  = 0;
    for(int i = 0; i < 20; ++i) { queued += ok(sendTo(bulk, v4.neighbour)) ? 1U : 0U; }
    check(queued == 6 - Reserve && board.ring.size() == 6 - Reserve
            && board.stats().udpSendRefused == 20 - queued
            && board.stack.pool.available() == free - queued,
          name + "of 20 datagrams " + std::to_string(6 - Reserve)
            + " are staged, the others refused, counted, and their packets free ("
            + std::to_string(queued) + ")");
    receive(board, asked(v4));
    receive(board, asked(v6));
    check(board.answersRefused == (Reserve == 0 ? 2U : 0U)
            && board.stats().neighborAnswersRefused == board.answersRefused,
          name + "the neighbour's two questions are "
            + (Reserve == 0 ? "not answered, and that is counted" : "answered"));
    check(ok(sendTo(service, v4.neighbour)) == (Reserve > 2),
          name + "a datagram from a service port "
            + (Reserve > 2 ? "goes into the last frames" : "finds none left"));
    check(!ok(sendTo(bulk, v4.neighbour)), name + "a bulk one does not");
    board.stuck = false;
    board.run(1ms);
    check(ok(sendTo(bulk, v4.neighbour)), name + "  until the ring empties");
}

// The silent-link watch (LinkSilence.hpp) judges a link by three unanswered questions, a second apart. Each met a full
// ring here, for a moment: they were lost, and a link that worked was restarted for its silence.
void testTheSilentLinkWatchGetsItsQuestionOut() {
    Board<> board;
    receive(board, asked(v4));   // a frame arrives: the link is watched
    board.run(29s);
    board.refusing = true;
    int waited     = 0;
    for(; board.questionsRefused == 0 && waited < 3000; ++waited) { board.run(1ms); }
    check(board.stats().linkSilenceProbes == 1 && board.questions(v4.neighbour).empty(),
          "the silent-link watch: half a minute without a frame, its question meets a full ring");
    board.peers.answerFor(v4.neighbour, neighbourMac);
    for(int step = 1; step < 5000; ++step) {
        board.refusing = step % 1000 < 20 || step % 1000 > 990;
        board.run(1ms);
    }
    check(board.stats().linkSilentRestarts == 0 && board.stats().linkSilenceProbes == 1,
          "  as does every one after it, for 20 ms: it leaves all the same, is answered, and the "
          "link is kept ("
            + std::to_string(board.stats().linkSilentRestarts) + " restarts)");
}

}   // namespace

int main() {
    std::printf("neighbour discovery in front of a full staging ring\n");
    for(Family const& family : {v4, v6}) {
        testANeighbourIsNotGivenUpForProbesThatNeverLeft(family);
        testThreeProbesLeaveASecondApartWhateverIsRefused(family);
        testAFloodDoesNotKeepTheQuestionsIn(family);
        testAProbeIsNotRefusedForEver(family);
        testARefusedQuestionIsStillToBeAsked(family);
        testWhoSendsMayAskForWhatTheTimersCannot(family);
        testARefusedQuestionAndAProbeAreOne(family);
        testARefusedAnswerIsCounted(family);
    }
    testAFloodOfDatagramsLeavesTheReserve<0>();
    testAFloodOfDatagramsLeavesTheReserve<3>();
    testTheSilentLinkWatchGetsItsQuestionOut();
    testANameIsAskedForBesideASource();

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

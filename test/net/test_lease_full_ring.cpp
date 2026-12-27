// The address clients in front of a link that refuses: a lease must outlive a full staging ring.
//
// RFC 2131 section 4.4.5 has a client whose renewal nobody acknowledges ask every server from T2 on, and give the
// address up when the lease ends. A renewal the driver refused reached no server, but it used to be a copy of the
// exchange all the same: the next was due 4, 8 ... 64 s later, and where the ring was full then too, the address was
// lost with the server in reach. So a message the link refuses stays due, uses up neither interval nor copy, and asks
// for the next free place (HostContext::asked).
//
// The driver is the test: a ring of six frames, one of which leaves a millisecond, refilled by a source right before
// the clients ask - or, where `refusing` is set, nothing is taken at all. A server answers what left. It is the hard
// case, the ring full whenever they ask. A driver's pass sends first, and the ring is full then only now and then:
// beside a source that keeps it full and TCP transfers.

#include "LogCapture.hpp"   // first in the TU: it keeps the debug lines
//
#include "HostEnvironment.hpp"
#include "kvasir/Net/Checksum.hpp"
#include "kvasir/Net/Mdns.hpp"
#include "kvasir/Net/NetStack.hpp"
#include "kvasir/Net/TxStagingRing.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

using namespace Kvasir::Net;
using namespace std::chrono_literals;
using NetFuzz::FuzzClock;
using Bytes = std::vector<std::byte>;

namespace {

int failures = 0;
int checks   = 0;

void check(bool               ok,
           std::string const& what) {
    ++checks;
    std::printf("  %-108s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

struct Sizing : NetFuzz::FuzzSizing {
    static constexpr PacketSizing         packets{.count = 16, .largeSlots = 1};
    static constexpr ServiceSizing        services{.txStagingFrames = 6};
    static constexpr std::chrono::seconds dhcpSilence{20};
};

struct Config {
    using Traits = ResolvedTraits<Sizing>;

    static constexpr MacAddress       mac      = "02:00:00:00:00:01"_mac;
    static constexpr std::string_view hostname = "lease";
    static constexpr DhcpIpConfig     ipConfig{};
    static constexpr bool             enableDhcpv6 = true;
};

using Traits = Config::Traits;
using Stack  = NetStack<FuzzClock, Config>;

MacAddress const  serverMac{"02:00:00:00:00:02"};
Ipv4Address const serverIp{"192.0.2.1"};
Ipv4Address const farServerIp{"198.51.100.1"};   // on another network
Ipv4Address const leased{"192.0.2.77"};
Ipv6Address const serverLl{"fe80::2"};
Ipv6Address const assigned{"2001:db8::42"};

// RFC 2132 section 9.6; RFC 8415 section 7.3.
constexpr unsigned discover = 1;
constexpr unsigned offer    = 2;
constexpr unsigned request  = 3;
constexpr unsigned decline  = 4;
constexpr unsigned ack      = 5;
constexpr unsigned solicit  = 1;
constexpr unsigned renew    = 5;

struct Message {
    unsigned              type{0};
    std::uint32_t         xid{0};
    std::uint16_t         elapsed{0};         // DHCPv6's Elapsed Time, hundredths of a second
    bool                  everybody{false};   // broadcast or multicast
    FuzzClock::time_point at{};
};

[[nodiscard]] unsigned octet(std::span<std::byte const> bytes,
                             std::size_t                at) {
    return at < bytes.size() ? std::to_integer<unsigned>(bytes[at]) : 0U;
}

// A client's message in a frame, if it is one.
[[nodiscard]] std::optional<Message> read(std::span<std::byte const> frame) {
    auto const type = loadBigEndian<std::uint16_t>(frame, 12);
    bool const v6   = type == 0x86dd;
    if((type != 0x0800 && !v6) || octet(frame, 14 + (v6 ? 6U : 9U)) != 17) { return std::nullopt; }
    auto const datagram = frame.subspan(14 + (v6 ? 40U : 20U));
    auto const port     = loadBigEndian<std::uint16_t>(datagram, 2);
    auto const body     = datagram.subspan(8);
    Message    message{.everybody = (octet(frame, 0) & 1U) != 0, .at = FuzzClock::now()};
    if(!v6 && port == 67) {
        message.xid = std::bit_cast<std::uint32_t>(std::array{body[4], body[5], body[6], body[7]});
        // The options follow the 236 fixed octets and the cookie: code, length, value.
        for(std::size_t at = 240; at + 2 < body.size() && octet(body, at) != 255;
            at += 2 + octet(body, at + 1))
        {
            if(octet(body, at) == 53) { message.type = octet(body, at + 2); }
        }
        return message;
    }
    if(v6 && port == 547) {
        message.type = octet(body, 0);
        message.xid  = loadBigEndian<std::uint32_t>(body, 0) & 0x00ff'ffffU;
        // Section 21.1: code and length of two octets each.
        for(std::size_t at = 4; at + 6 <= body.size();
            at += 4U + loadBigEndian<std::uint16_t>(body, at + 2))
        {
            if(loadBigEndian<std::uint16_t>(body, at) == 8) {
                message.elapsed = loadBigEndian<std::uint16_t>(body, at + 4);
            }
        }
        return message;
    }
    return std::nullopt;
}

[[nodiscard]] Bytes ethernet(MacAddress    to,
                             std::uint16_t type,
                             Bytes const&  packet) {
    Bytes frame(14 + packet.size());
    std::ranges::copy(to.octets, frame.begin());
    std::ranges::copy(serverMac.octets, frame.begin() + 6);
    storeBigEndian<std::uint16_t>(frame, 12, type);
    std::ranges::copy(packet, frame.begin() + 14);
    return frame;
}

[[nodiscard]] Bytes udp(std::uint16_t from,
                        std::uint16_t to,
                        Bytes const&  data) {
    Bytes datagram(8 + data.size());
    storeBigEndian<std::uint16_t>(datagram, 0, from);
    storeBigEndian<std::uint16_t>(datagram, 2, to);
    storeBigEndian<std::uint16_t>(datagram, 4, static_cast<std::uint16_t>(datagram.size()));
    std::ranges::copy(data, datagram.begin() + 8);
    return datagram;
}

// A server on another network names 0.0.0.0 as the router here: nothing leads to it.
[[nodiscard]] Bytes dhcpReply(unsigned             type,
                              std::uint32_t        xid,
                              std::chrono::seconds lease,
                              Ipv4Address          server) {
    Bytes boot(240);
    boot[0] = std::byte{2};
    boot[1] = std::byte{1};
    boot[2] = std::byte{6};
    std::ranges::copy(std::bit_cast<std::array<std::byte, 4>>(xid), boot.begin() + 4);
    std::ranges::copy(leased.octets, boot.begin() + 16);
    storeBigEndian<std::uint32_t>(boot, 236, 0x6382'5363);
    auto const option = [&](unsigned code, std::span<std::byte const> value) {
        boot.push_back(static_cast<std::byte>(code));
        boot.push_back(static_cast<std::byte>(value.size()));
        boot.insert(boot.end(), value.begin(), value.end());
    };
    std::array const         kind{static_cast<std::byte>(type)};
    std::array<std::byte, 4> seconds{};
    storeBigEndian<std::uint32_t>(seconds, 0, static_cast<std::uint32_t>(lease.count()));
    option(53, kind);
    option(54, server.octets);
    option(51, seconds);
    option(1, Ipv4Address{"255.255.255.0"}.octets);
    option(3, (server == serverIp ? server : Ipv4Address{}).octets);
    boot.push_back(std::byte{255});

    Ipv4Address const limited{"255.255.255.255"};
    Bytes             datagram = udp(67, 68, boot);
    storeBigEndian<std::uint16_t>(datagram, 6, l4Checksum(server, limited, 17, datagram));
    Bytes packet(20);
    packet[0] = std::byte{0x45};
    storeBigEndian<std::uint16_t>(packet, 2, static_cast<std::uint16_t>(20 + datagram.size()));
    packet[8] = std::byte{64};
    packet[9] = std::byte{17};
    std::ranges::copy(server.octets, packet.begin() + 12);
    std::ranges::copy(limited.octets, packet.begin() + 16);
    storeBigEndian<std::uint16_t>(packet, 10, ipChecksum(std::span<std::byte const>{packet}));
    packet.insert(packet.end(), datagram.begin(), datagram.end());
    return ethernet(MacAddress{"ff:ff:ff:ff:ff:ff"}, 0x0800, packet);
}

// Another host's answer to who has the leased address.
[[nodiscard]] Bytes claim() {
    MacAddress const stranger{"02:00:00:00:00:03"};
    Bytes            packet(28);
    storeBigEndian<std::uint16_t>(packet, 0, 1);
    storeBigEndian<std::uint16_t>(packet, 2, 0x0800);
    packet[4] = std::byte{6};
    packet[5] = std::byte{4};
    storeBigEndian<std::uint16_t>(packet, 6, 2);
    std::ranges::copy(stranger.octets, packet.begin() + 8);
    std::ranges::copy(leased.octets, packet.begin() + 14);
    std::ranges::copy(Config::mac.octets, packet.begin() + 18);
    return ethernet(Config::mac, 0x0806, packet);
}

void put(Bytes&                     into,
         std::uint16_t              code,
         std::span<std::byte const> value) {
    Bytes option(4 + value.size());
    storeBigEndian<std::uint16_t>(option, 0, code);
    storeBigEndian<std::uint16_t>(option, 2, static_cast<std::uint16_t>(value.size()));
    std::ranges::copy(value, option.begin() + 4);
    into.insert(into.end(), option.begin(), option.end());
}

// RFC 8415 sections 8 and 21.2 to 21.6: an address valid for `lease`, T1 half of it and T2 four fifths.
[[nodiscard]] Bytes dhcpv6Reply(unsigned             type,
                                std::uint32_t        xid,
                                std::chrono::seconds lease) {
    auto const life = static_cast<std::uint32_t>(lease.count());
    Bytes      message(4);
    storeBigEndian<std::uint32_t>(message, 0, xid);
    message[0] = static_cast<std::byte>(type);
    put(message, 2, makeDuidLl(serverMac));
    put(message, 1, makeDuidLl(Config::mac));
    Bytes address(24);
    std::ranges::copy(assigned.bytes, address.begin());
    storeBigEndian<std::uint32_t>(address, 16, life);
    storeBigEndian<std::uint32_t>(address, 20, life);
    Bytes association(12);
    storeBigEndian<std::uint32_t>(association, 0, 0x6b76'6e64);   // the client's own, fixed
    storeBigEndian<std::uint32_t>(association, 4, life / 2);
    storeBigEndian<std::uint32_t>(association, 8, life / 5 * 4);
    put(association, 5, address);
    put(message, 3, association);

    Ipv6Address const to       = linkLocalFromMac(Config::mac);
    Bytes             datagram = udp(547, 546, message);
    storeBigEndian<std::uint16_t>(datagram, 6, l4ChecksumV6(serverLl, to, 17, datagram));
    Bytes packet(40);
    packet[0] = std::byte{0x60};
    storeBigEndian<std::uint16_t>(packet, 4, static_cast<std::uint16_t>(datagram.size()));
    packet[6] = std::byte{17};
    packet[7] = std::byte{64};
    std::ranges::copy(serverLl.bytes, packet.begin() + 8);
    std::ranges::copy(to.bytes, packet.begin() + 24);
    packet.insert(packet.end(), datagram.begin(), datagram.end());
    return ethernet(Config::mac, 0x86dd, packet);
}

// A ping to the address DHCPv6 gave: its answer leaves from that address.
[[nodiscard]] Bytes echoRequest() {
    Bytes message(16);
    message[0] = std::byte{128};
    storeBigEndian<std::uint16_t>(message, 2, l4ChecksumV6(serverLl, assigned, 58, message));
    Bytes packet(40);
    packet[0] = std::byte{0x60};
    storeBigEndian<std::uint16_t>(packet, 4, static_cast<std::uint16_t>(message.size()));
    packet[6] = std::byte{58};
    packet[7] = std::byte{64};
    std::ranges::copy(serverLl.bytes, packet.begin() + 8);
    std::ranges::copy(assigned.bytes, packet.begin() + 24);
    packet.insert(packet.end(), message.begin(), message.end());
    return ethernet(Config::mac, 0x86dd, packet);
}

// The server asks for the leased address: the answer names it as its sender (RFC 826).
[[nodiscard]] Bytes arpRequest() {
    Bytes packet(28);
    storeBigEndian<std::uint16_t>(packet, 0, 1);
    storeBigEndian<std::uint16_t>(packet, 2, 0x0800);
    packet[4] = std::byte{6};
    packet[5] = std::byte{4};
    storeBigEndian<std::uint16_t>(packet, 6, 1);
    std::ranges::copy(serverMac.octets, packet.begin() + 8);
    std::ranges::copy(serverIp.octets, packet.begin() + 14);
    std::ranges::copy(leased.octets, packet.begin() + 24);
    return ethernet(Config::mac, 0x0806, packet);
}

// Which of the two clients runs.
enum class Family : std::uint8_t { v4, v6 };

[[nodiscard]] std::string_view nameOf(Family family) {
    return family == Family::v4 ? "DHCP" : "DHCPv6";
}

struct Station {
    Family                     family;
    std::chrono::seconds       lease;
    Stack                      stack{NetFuzz::testKey(0x2131)};
    TxStagingRing<Traits>      ring{};
    UdpSocket<Stack>           source{};
    bool                       flooding{false};
    bool                       refusing{false};
    bool                       held{false};   // the link sends nothing: what is staged waits
    bool                       answering{true};
    bool                       deafToUnicast{false};   // the server hears broadcasts alone
    Ipv4Address                server{serverIp};
    std::vector<Message>       sent{};
    NetFuzz::NeighborResponder peers{};
    unsigned                   milliseconds{0};
    unsigned                   lost{0};   // times the address went
    bool                       had{false};

    Station(Family               which,
            std::chrono::seconds life)
      : family{which}
      , lease{life} {
        FuzzClock::reset();
        FuzzClock::advance(1s);
        LogCapture::lines.clear();
        stack.host.packetSink    = PacketSink<Traits>::template bind<&Station::take>(*this);
        stack.host.mac           = Config::mac;
        stack.dhcpClient.enabled = family == Family::v4;
        stack.dhcpv6.enabled     = family == Family::v6;
        stack.host.stagesInto(ring);
        peers.answerFor(IpAddr{serverIp}, serverMac);
        peers.answerFor(IpAddr{serverLl}, serverMac);
        source = stack.openUdp(5000, PortClass::bulk);
    }

    Station(Station const&)            = delete;
    Station& operator=(Station const&) = delete;

    bool take(Packet<Traits>&& frame) { return !refusing && ring.push(std::move(frame)); }

    [[nodiscard]] bool holds() const {
        return family == Family::v4 ? stack.host.hasIp()
                                    : stack.host.v6HasDhcp && !stack.host.v6DhcpTentative;
    }

    // What the source puts back whenever it may, the clients find in their way.
    void step() {
        for(int i = 0; flooding && i < 12; ++i) {
            std::array<std::byte, 8> const datagram{};
            if(!ok(source.sendTo(UdpEndpoint{IpAddr{serverLl}, 9},
                                 std::span<std::byte const>{datagram})))
            {
                break;
            }
        }
        FuzzClock::advance(1ms);
        peers.answer(stack);
        stack.serviceFast(FuzzClock::now());
        if(++milliseconds % 4 == 0) { stack.serviceSlow(FuzzClock::now()); }
        if(!held && !ring.empty()) {
            auto const frame = ring.front()->data();
            NetFuzz::requireWellFormed(frame, stack.host.mac);
            auto const message = read(frame);
            peers.look(frame);
            ring.pop();
            if(message) {
                sent.push_back(*message);
                if(answering && (message->everybody || !deafToUnicast)) { answer(*message); }
            }
        }
        lost += had && !holds() ? 1U : 0U;
        had = holds();
    }

    void answer(Message const& message) {
        Bytes frame
          = family == Family::v6
            ? dhcpv6Reply(message.type == solicit ? 2 : 7, message.xid, lease)
            : dhcpReply(message.type == discover ? offer : ack, message.xid, lease, server);
        stack.onFrame(std::span{frame}, FuzzClock::now());
    }

    void run(std::chrono::milliseconds time) {
        for(; time.count() > 0; time -= 1ms) { step(); }
    }

    // Hours without load and without an answer, a pass a second.
    void idle(std::chrono::seconds time) {
        for(; time.count() > 0; time -= 1s) {
            FuzzClock::advance(1s);
            peers.answer(stack);
            stack.serviceFast(FuzzClock::now());
            stack.serviceSlow(FuzzClock::now());
            while(!ring.empty()) {
                auto const message = read(ring.front()->data());
                peers.look(ring.front()->data());
                ring.pop();
                if(message) { sent.push_back(*message); }
            }
        }
    }

    // How long until `done`; nullopt: not within `most`.
    template<typename Done>
    [[nodiscard]] std::optional<std::chrono::milliseconds> until(Done&&                    done,
                                                                 std::chrono::milliseconds most) {
        for(auto waited = 0ms; waited < most; waited += 1ms) {
            if(done()) { return waited; }
            step();
        }
        return std::nullopt;
    }

    // Up to the address, and past its announcements.
    void settle() {
        (void)until([&] { return holds(); }, 60s);
        run(3s);   // the second is two seconds after the first (RFC 5227 section 2.3)
        sent.clear();
        lost = 0;
    }

    // To a second before the client's own T1, with the server's hardware address known as a router's is: a renewal to a
    // server not heard from for a minute waits for ARP's answer first.
    void runToT1() {
        auto const due = family == Family::v4 ? stack.dhcpClient.renewAt : stack.dhcpv6.renewAt;
        run(std::chrono::duration_cast<std::chrono::milliseconds>(due - FuzzClock::now()) - 1s);
        stack.arp.learn(serverIp, serverMac, FuzzClock::now());
        sent.clear();
    }

    [[nodiscard]] std::size_t count(unsigned type) const {
        return static_cast<std::size_t>(std::ranges::count(sent, type, &Message::type));
    }

    // The time from message `from` to the next; -1 ms without one.
    [[nodiscard]] std::chrono::milliseconds gap(std::size_t from) const {
        if(from + 1 >= sent.size()) { return -1ms; }
        return std::chrono::duration_cast<std::chrono::milliseconds>(sent[from + 1].at
                                                                     - sent[from].at);
    }
};

[[nodiscard]] std::string text(std::optional<std::chrono::milliseconds> time) {
    return time ? std::to_string(time->count()) + " ms" : std::string{"never"};
}

void testALeaseOutlivesAFlood() {
    std::printf("a source that never pauses, ten leases long\n");
    for(auto const& [family, lease] :
        {
          std::pair{Family::v4,  60s},
          {Family::v4, 600s},
          {Family::v6, 120s}
    })
    {
        for(bool const flooding : {false, true}) {
            Station station{family, lease};
            station.settle();
            station.flooding = flooding;
            bool const began = station.holds();
            station.run(10 * lease);
            // T1 is half the lease, DHCP's up to 1/16 of it sooner: two renewals a lease, or a few more.
            auto const renewals = station.count(family == Family::v4 ? request : renew);
            check(began && station.lost == 0 && renewals >= 19 && renewals <= 23,
                  std::string{nameOf(family)} + " " + std::to_string(lease.count()) + " s"
                    + (flooding ? ", the ring kept full: " : ", no load: ")
                    + std::to_string(renewals) + " renewals left, the address lost "
                    + std::to_string(station.lost) + " times");
        }
    }
}

// The server that gave the lease does not answer, one that hears the broadcast does: REBINDING, from T2 on (RFC 2131
// section 4.4.5), keeps the address, in front of a full ring too.
void testRebindingKeepsTheLeaseInAFlood() {
    std::printf("only a broadcast is answered, five leases long\n");
    for(bool const flooding : {false, true}) {
        Station station{Family::v4, 120s};
        station.settle();
        station.deafToUnicast = true;
        station.flooding      = flooding;
        station.run(600s);
        auto const rebinds = std::ranges::count_if(station.sent, [](Message const& m) {
            return m.type == request && m.everybody;
        });
        // T2 is seven eighths of the lease, up to 1/16 of it sooner: five or six in five leases.
        check(station.holds() && station.lost == 0 && station.count(discover) == 0 && rebinds >= 5
                && rebinds <= 7,
              std::string{flooding ? "the ring kept full: " : "no load: "} + std::to_string(rebinds)
                + " rebinds left, the address lost " + std::to_string(station.lost) + " times");
    }
}

// The server is gone. RFC 2131 section 4.4.5: the renewal to it alone from T1 on, half the lease, and to every server
// from T2 on, seven eighths. RFC 8415 section 18.2.4: Renew from T1 on; at T2 this client asks every server by a new
// Solicit. A full ring moves neither and adds no copy.
void testT1AndT2HoldInAFlood() {
    std::printf("T1 and T2 with a server that is gone\n");
    for(Family const family : {Family::v4, Family::v6}) {
        std::size_t unloaded = 0;
        for(bool const flooding : {false, true}) {
            Station station{family, 600s};
            (void)station.until([&] { return station.holds(); }, 60s);
            auto const asked = station.sent.back().at;
            auto const due   = [&](auto at) {
                return std::chrono::duration_cast<std::chrono::milliseconds>(at - asked);
            };
            auto const dueT1 = due(family == Family::v4 ? station.stack.dhcpClient.renewAt
                                                        : station.stack.dhcpv6.renewAt);
            auto const dueT2 = due(family == Family::v4 ? station.stack.dhcpClient.rebindAt
                                                        : station.stack.dhcpv6.rebindAt.at());
            station.run(2s);
            station.answering = false;
            station.flooding  = flooding;
            station.runToT1();
            station.run(std::chrono::duration_cast<std::chrono::milliseconds>(asked + 590s
                                                                              - FuzzClock::now()));
            auto const first = [&](auto&& wanted) {
                auto const found = std::ranges::find_if(station.sent, wanted);
                return found == station.sent.end()
                       ? -1ms
                       : std::chrono::duration_cast<std::chrono::milliseconds>(found->at - asked);
            };
            bool const v4 = family == Family::v4;
            auto const alone
              = first([&](Message const& m) { return v4 ? !m.everybody : m.type == renew; });
            auto const all
              = first([&](Message const& m) { return v4 ? m.everybody : m.type == solicit; });
            // The DHCP client draws both from the 1/16 of the lease below them ("some random 'fuzz'", section 4.4.5).
            auto const spread = v4 ? 37'500ms : 0ms;
            auto const t2     = v4 ? 525'000ms : 480'000ms;
            check(dueT1 >= 300'000ms - spread && dueT1 <= 300'050ms && dueT2 >= t2 - spread
                    && dueT2 <= t2 + 50ms && alone >= dueT1 && alone <= dueT1 + 50ms && all >= dueT2
                    && all <= dueT2 + 50ms,
                  std::string{nameOf(family)}
                    + (flooding ? ", the ring kept full: T1 " : ", no load: T1 ") + text(alone)
                    + " (due " + text(dueT1) + "), T2 " + text(all) + " (due " + text(dueT2) + ")");
            // The waits are drawn at random: one more or less fits before a deadline.
            if(!flooding) { unloaded = station.sent.size(); }
            check(station.sent.size() + 2 >= unloaded && station.sent.size() <= unloaded + 2,
                  "  " + std::to_string(station.sent.size()) + " messages in all");
        }
    }
}

void testAnAddressIsFoundInAFlood() {
    std::printf("no address yet, and the ring is full\n");
    for(Family const family : {Family::v4, Family::v6}) {
        Station station{family, 3600s};
        station.answering = false;
        (void)station.until([&] { return station.stack.host.hasV6(); }, 10s);
        station.run(1s);
        station.flooding = true;
        station.run(5s);
        station.answering = true;
        auto const took   = station.until([&] { return station.holds(); }, 60s);
        check(took && *took <= 20s,
              std::string{nameOf(family)} + ": the address after " + text(took));
    }
}

// The renewal a link refuses for three seconds: the first that leaves is the first copy.
void testARefusedRenewalStaysDue() {
    std::printf("a renewal the link refuses for three seconds\n");
    for(Family const family : {Family::v4, Family::v6}) {
        std::string const name = std::string{nameOf(family)} + ": ";
        Station           station{family, 100s};
        station.settle();
        station.runToT1();
        station.refusing = true;
        station.run(4s);
        bool const none   = station.sent.empty();
        station.answering = false;
        station.refusing  = false;
        auto const opened = FuzzClock::now();
        station.run(9s);
        check(none && !station.sent.empty() && station.sent[0].at >= opened
                && station.sent[0].at - opened <= 6ms,
              name + "it leaves with the first free place");
        auto const next = station.gap(0);
        // RFC 2131 section 4.1: 4 s, +-1 s. RFC 8415 section 15 from this client's 1 s: +-10 %.
        auto const [least, most]
          = family == Family::v4 ? std::pair{2990ms, 5010ms} : std::pair{890ms, 1110ms};
        check(next >= least && next <= most,
              name + "its next copy waits the first interval: " + text(next));
        if(family == Family::v6) {
            auto const said
              = std::ranges::count_if(LogCapture::lines, [](LogCapture::Line const& line) {
                    return line.format.starts_with("dhcpv6: renew (");
                });
            check(said == std::ssize(station.sent),
                  name + "the log names what left alone: " + std::to_string(said) + " lines");
        }
        if(family == Family::v6 && station.sent.size() > 1) {
            check(station.sent[0].elapsed == 0 && station.sent[1].elapsed >= 89
                    && station.sent[1].elapsed <= 111,
                  name + "Elapsed Time counts from the first that left (RFC 8415 section 21.9): "
                    + std::to_string(station.sent[0].elapsed) + ", "
                    + std::to_string(station.sent[1].elapsed));
        }
    }
    // The lease of an ACK runs from the REQUEST that left (RFC 2131 section 4.4.1), not from one nobody was sent.
    // Nothing leaves for minutes here and below: the silence watch restarts the link (linkSilence).
    UcLogShim::allow("net: frames out and nothing in");
    Station station{Family::v4, 100s};
    station.settle();
    station.runToT1();
    station.refusing = true;
    station.run(4s);
    bool const none  = station.sent.empty();
    station.refusing = false;
    (void)station.until([&] { return !station.sent.empty(); }, 1s);
    station.answering = false;
    station.refusing  = true;
    auto const ends   = station.until([&] { return !station.holds(); }, 200s);
    check(none && ends && *ends >= 99'900ms && *ends <= 100'100ms
            && UcLogShim::taken("dhcp: lease expired") == 1,
          "the lease runs from the copy that left: " + text(ends));
}

// The server's hardware address is not known any more - no neighbour's is, a minute after its last frame -, so the
// renewal waits for ARP's answer; that finds the ring full, and the copy is lost (neighborFlushDropped). The next one,
// section 4.1's first interval later, leaves.
void testARenewalToAServerNotKnownLosesOneInterval() {
    std::printf("a renewal to a server whose hardware address is not known, the ring kept full\n");
    Station station{Family::v4, 600s};
    station.settle();
    auto const due   = station.stack.dhcpClient.renewAt;
    auto const lost  = station.stack.host.stats.neighborFlushDropped;
    station.flooding = true;
    station.run(300s);
    auto const late
      = station.sent.empty()
        ? -1ms
        : std::chrono::duration_cast<std::chrono::milliseconds>(station.sent[0].at - due);
    check(late >= 0ms && late <= 5'050ms && !station.sent[0].everybody && station.lost == 0,
          "it leaves " + text(late) + " after T1, "
            + std::to_string(station.stack.host.stats.neighborFlushDropped - lost)
            + " copy lost behind ARP's answer");
}

// The answer to a copy that left is read while the link refuses the next one, for good.
void testAnAckIsReadWhileTheNextCopyIsRefused() {
    std::printf("an ACK for the copy that left, the next one refused\n");
    Station station{Family::v4, 100s};
    station.settle();
    station.runToT1();
    station.answering = false;
    (void)station.until([&] { return !station.sent.empty(); }, 2s);
    station.refusing = true;
    station.run(6s);
    bool const alone = station.sent.size() == 1;
    if(!station.sent.empty()) { station.answer(Message{station.sent.front()}); }
    station.run(100ms);
    check(alone && station.stack.dhcpClient.renewAt > FuzzClock::now() + 30s,
          "the lease is renewed");
}

// No route to the server that gave the lease: what refuses the renewal is not the link, and no free place helps. It is
// tried once an interval, keeps no place of the ring, and T2's broadcast renews the lease.
void testAServerNoRouteLeadsToIsNotAskedOnEveryPass() {
    std::printf("a renewal to a server no route leads to\n");
    Station station{Family::v4, 600s};
    station.server = farServerIp;
    station.settle();
    station.runToT1();
    auto const tried = station.stack.host.stats.ipNoRoute;
    unsigned   kept  = 0;
    for(int second = 0; second < 200; ++second) {
        station.run(1s);
        kept += station.stack.host.questionWaits ? 1U : 0U;
    }
    // 4, 8, 16, 32, 64 and 64 s apart.
    auto const tries = station.stack.host.stats.ipNoRoute - tried;
    check(tries >= 5 && tries <= 8 && kept == 0,
          std::to_string(tries) + " tries in 200 s, a place of the ring kept in "
            + std::to_string(kept) + " of 200 seconds");
    station.run(400s);
    check(station.holds() && station.lost == 0, "the broadcast from T2 on renews it");
}

// More transmissions than an octet counts: Elapsed Time stays at the largest value it has (RFC 8415 section 21.9).
void testElapsedTimeOfALongExchange() {
    std::printf("no DHCPv6 server for eight hours\n");
    Station station{Family::v6, 3600s};
    station.answering = false;
    station.idle(std::chrono::hours{8});
    std::size_t early = 0;
    for(std::size_t i = 20; i < station.sent.size(); ++i) {
        if(station.sent[i].elapsed != 0xffff) { ++early; }
    }
    check(station.sent.size() > 300 && early == 0,
          std::to_string(station.sent.size()) + " Solicits, " + std::to_string(early)
            + " after the twentieth name a younger exchange");
}

// Somebody else has the address: "the client MUST send a DHCPDECLINE message to the server" (RFC 2131 section 3.1,
// step 5). One the link refused is not sent, nor counted as such; it stays due, and no longer than the client would
// wait after it.
void testADeclineLeavesAFullRing() {
    std::printf("somebody else has the address offered\n");
    UcLogShim::allow("dhcp: {} is in use on the link");
    enum class Link : std::uint8_t { free, full, shut, shutForGood };
    for(Link const link : {Link::free, Link::full, Link::shut, Link::shutForGood}) {
        Station    station{Family::v4, 3600s};
        auto const client = [&] -> auto& { return station.stack.dhcpClient; };
        auto const count  = [&] { return station.stack.host.stats.dhcpDeclinesSent; };
        using State       = std::remove_cvref_t<decltype(client().state)>;
        if(link == Link::shutForGood) {
            // The address was ours, and is asked back: not a second time, once somebody else has it.
            station.settle();
            client().restart();
            station.stack.host.ip = Ipv4Address{};
        }
        (void)station.until([&] { return client().state == State::probing; }, 60s);
        station.flooding = link == Link::full;
        station.refusing = link == Link::shut || link == Link::shutForGood;
        station.run(50ms);
        Bytes frame = claim();
        station.stack.onFrame(std::span{frame}, FuzzClock::now());
        if(link == Link::shut) {
            station.run(5s);
            check(count() == 0 && !station.holds(),
                  "  refused: not counted, the address not taken");
            station.refusing = false;
        }
        if(link == Link::shutForGood) {
            bool       silent = false;
            auto const took   = station.until(
              [&] {
                  silent = silent || client().silence(FuzzClock::now());
                  return silent;
              },
              120s);
            check(took && *took <= 70s && count() == 0,
                  "  never taken: not counted, and silence says so after " + text(took));
            check(UcLogShim::taken("dhcp: {} is in use on the link, which took no DECLINE") == 1,
                  "  and the log says once that the server was not told");
            station.sent.clear();
            station.refusing  = false;
            station.answering = false;
            client().restart();   // a new attachment, where a held address is asked back
            station.run(70s);
            check(station.count(decline) == 0 && station.count(request) == 0
                    && station.count(discover) != 0,
                  "  then a new attachment: any address is asked for, not this one");
            continue;
        }
        station.answering = false;
        station.run(20ms);
        std::size_t const soon = station.count(decline);
        station.run(9s);
        std::size_t const discovers = station.count(discover);
        station.run(3s);
        check(soon == 1 && station.count(decline) == 1 && count() == 1
                && station.count(discover) == discovers + 1 && !station.holds()
                && UcLogShim::taken("dhcp: {} is in use on the link - declined") == 1,
              std::string{link == Link::free   ? "  no load"
                          : link == Link::full ? "  the ring kept full"
                                               : "  the link opens after five seconds"}
                + ": one DECLINE leaves, one is counted, and after ten seconds another is asked "
                  "for");
    }
}

// The REQUEST after an OFFER has five copies in all; those the link refused are none of them.
void testARefusedRequestUsesUpNoCopy() {
    std::printf("the REQUEST after an OFFER, refused for two seconds\n");
    for(bool const answered : {false, true}) {
        Station station{Family::v4, 100s};
        station.answering = false;
        (void)station.until([&] { return station.count(discover) != 0; }, 60s);
        // The OFFER comes; its REQUEST meets a link that takes nothing.
        station.refusing = true;
        Message const asked{station.sent.back()};
        station.sent.clear();
        station.answer(asked);
        station.run(2s);
        station.refusing  = false;
        station.answering = answered;
        auto const first  = station.until([&] { return station.count(request) != 0; }, 5s);
        // Its answer would be waited for 3 s at least: one that waits that long is not out yet.
        check(first && *first <= 20ms,
              "  the first leaves with the link's first place: " + text(first));
        if(answered) {
            station.answering = false;
            station.run(5s);   // ours after ARP's probes (RFC 5227)
            bool const ours  = station.holds();
            station.refusing = true;
            auto const ends  = station.until([&] { return !station.holds(); }, 200s);
            check(ours && ends && *ends >= 94'900ms && *ends <= 95'100ms
                    && UcLogShim::taken("dhcp: lease expired") == 1,
                  "  the lease runs from the first that left: 5 s and " + text(ends));
            continue;
        }
        station.run(80s);
        std::size_t const copies = station.count(request);
        bool              timed  = copies == 5;
        for(std::size_t i = 0; i < 4 && timed; ++i) {
            auto const wait = 4000ms * (1U << i);
            timed           = station.gap(i) >= wait - 1010ms && station.gap(i) <= wait + 1010ms;
        }
        check(timed, std::to_string(copies) + " copies leave, 4, 8, 16 and 32 s apart");
        check(station.count(discover) != 0, "  and the client starts over when none is answered");
    }
}

// A held address asked back after the link was gone (INIT-REBOOT): the question must reach the server before the
// client falls back to asking for any.
void testARefusedRebootStaysDue() {
    std::printf("INIT-REBOOT, refused for fifteen seconds\n");
    Station station{Family::v4, 3600s};
    station.settle();
    station.stack.dhcpClient.restart();
    station.stack.host.ip = Ipv4Address{};
    station.refusing      = true;
    station.run(15s);
    station.refusing = false;
    auto const took  = station.until([&] { return station.holds(); }, 60s);
    check(!station.sent.empty() && station.sent[0].type == request && station.count(discover) == 0,
          "the old address is asked for, not any");
    check(took && *took <= 5s, "  and is ours again after " + text(took));
}

// A held lease asked about on a new attachment: the interval doubles with what left alone.
void testARefusedQuestionForAHeldLeaseStaysDue() {
    std::printf("attached anew with a lease, refused for three seconds\n");
    Station station{Family::v4, 3600s};
    station.settle();
    station.answering = false;
    station.refusing  = true;
    station.stack.dhcpClient.attached(FuzzClock::now());
    station.run(4s);
    station.refusing  = false;
    auto const opened = FuzzClock::now();
    station.run(6s);
    check(!station.sent.empty() && station.sent[0].at - opened <= 6ms,
          "it leaves with the first free place");
    auto const next = station.gap(0);
    check(next >= 2990ms && next <= 5010ms,
          "its next copy waits the first interval: " + text(next));
}

// A link that takes nothing brings no answer either: silence() (Traits::dhcpSilence, 20 s) has its verdict, so that the
// driver attaches anew.
void testALinkThatTakesNothingIsSilent() {
    std::printf("a link that takes nothing at all\n");
    for(bool const held : {false, true}) {
        Station station{Family::v4, 3600s};
        if(held) { station.settle(); }
        station.refusing = true;
        if(held) { station.stack.dhcpClient.attached(FuzzClock::now()); }
        bool       silent = false;
        auto const took   = station.until(
          [&] {
              silent = silent || station.stack.dhcpClient.silence(FuzzClock::now());
              return silent;
          },
          120s);
        check(took && *took >= 20s && *took <= 40s,
              std::string{held ? "attached anew with a lease" : "no address"}
                + ": silence says so after " + text(took));
    }
}

// Which address a frame names as its sender.
[[nodiscard]] bool isFrom(std::span<std::byte const> frame,
                          Family                     family) {
    auto const type = loadBigEndian<std::uint16_t>(frame, 12);
    if(family == Family::v6) {
        return type == 0x86dd && std::ranges::equal(frame.subspan(22, 16), assigned.bytes);
    }
    if(type == 0x0806) { return std::ranges::equal(frame.subspan(28, 4), leased.octets); }
    return type == 0x0800 && std::ranges::equal(frame.subspan(26, 4), leased.octets);
}

// Six frames from the leased address in front of a link that sends nothing: datagrams and an ARP reply, or echo replies.
void stageSix(Station& station) {
    station.held = true;
    while(!station.ring.empty()) { station.ring.pop(); }
    station.stack.arp.learn(serverIp, serverMac, FuzzClock::now());
    station.stack.ndp.learn(serverLl, serverMac, FuzzClock::now());
    for(int i = 0; i < 6; ++i) {
        if(station.family == Family::v4 && i != 5) {
            std::array<std::byte, 8> const datagram{};
            (void)station.source.sendTo(UdpEndpoint{IpAddr{serverIp}, 9},
                                        std::span<std::byte const>{datagram});
            continue;
        }
        Bytes frame = station.family == Family::v4 ? arpRequest() : echoRequest();
        station.stack.onFrame(std::span{frame}, FuzzClock::now());
    }
}

struct Left {
    std::size_t           old{0};   // from the address that went
    std::size_t           others{0};
    std::vector<unsigned> messages{};       // of the clients, in their order
    bool                  oldFirst{true};   // none from the old address behind another
};

[[nodiscard]] Left drain(Station& station) {
    Left left;
    for(; !station.ring.empty(); station.ring.pop()) {
        auto const frame = station.ring.front()->data();
        if(isFrom(frame, station.family)) {
            ++left.old;
            left.oldFirst = left.oldFirst && left.others == 0;
            continue;
        }
        ++left.others;
        if(auto const message = read(frame)) { left.messages.push_back(message->type); }
    }
    return left;
}

// Frames of ours wait for the link when their source address is taken from us. "The client ... MUST immediately stop any
// other network processing" (RFC 2131 section 4.4.5); "An invalid address MUST NOT be used as a source address in
// outgoing communications" (RFC 4862 section 5.5.4). One the driver has begun with is finished.
void testNothingLeavesFromAnAddressThatWasTaken() {
    std::printf("the lease ends while frames wait for the link\n");
    UcLogShim::allow("net: frames out and nothing in");
    for(Family const family : {Family::v4, Family::v6}) {
        for(bool const begun : {false, true}) {
            Station station{family, 100s};
            station.settle();
            station.answering = false;
            station.runToT1();
            station.run(40s);
            stageSix(station);
            if(begun) { station.ring.begin(); }
            std::size_t const staged  = station.ring.size();
            auto&             stats   = station.stack.host.stats;
            std::size_t const counted = stats.stagedSourceGone;
            std::size_t const free    = station.stack.pool.available();
            auto const        ends    = station.until([&] { return !station.holds(); }, 200s);
            std::size_t const back    = station.stack.pool.available() - free;
            std::size_t const gone    = stats.stagedSourceGone - counted;
            Left const        left    = drain(station);
            std::size_t const stays   = begun ? 1 : 0;
            check(staged == 6 && ends && left.old == stays && gone == 6 - stays,
                  std::string{nameOf(family)} + (begun ? ", the first begun: " : ": ")
                    + std::to_string(staged) + " staged, the lease over after " + text(ends) + ", "
                    + std::to_string(left.old) + " leave from it, " + std::to_string(gone)
                    + " counted");
            check(back >= gone - left.others,
                  "  their packets are free again: " + std::to_string(back));
            (void)UcLogShim::taken("dhcp: lease expired");
            (void)UcLogShim::taken("dhcpv6: lease expired");
        }
    }
}

// The application gives the address up: what it had sent leaves, in front of the RELEASE (RFC 8415 section 18.2.7: the
// client stops using the address "before the client begins the Release message exchange").
void testWhatWasSentLeavesWhenTheAddressIsGivenUp() {
    std::printf("the application gives the address up while frames wait for the link\n");
    constexpr unsigned release = 8;
    for(Family const family : {Family::v4, Family::v6}) {
        Station station{family, 3600s};
        station.settle();
        stageSix(station);
        station.ring.pop();   // room for the RELEASE
        bool const v4 = family == Family::v4;
        if(v4) {
            station.stack.dhcpClient.restart();
        } else {
            station.stack.dhcpv6.restart();
        }
        bool const gone = !station.holds();
        Left const left = drain(station);
        check(gone && left.old == 5 && left.oldFirst
                && station.stack.host.stats.stagedSourceGone == 0,
              std::string{nameOf(family)} + ": " + std::to_string(left.old) + " of 5 leave");
        if(!v4) { check(left.messages == std::vector{release}, "  and the RELEASE behind them"); }
    }
    // One of the application's own.
    Station station{Family::v6, 3600s};
    station.settle();
    check(station.stack.host.setStaticV6Address(assigned), "a static address");
    station.stack.dhcpv6.restart();
    stageSix(station);
    station.stack.host.removeV6Address(assigned);
    Left const left = drain(station);
    check(left.old == 6 && !station.stack.host.isOurUnicast(IpAddr{assigned}),
          "  removed: " + std::to_string(left.old) + " of 6 leave");
}

// The last word of a connection or of the mDNS responder.
enum class Last : std::uint8_t { fin, reset, goodbye };

[[nodiscard]] std::string_view nameOf(Last last) {
    return last == Last::fin ? "a FIN" : last == Last::reset ? "a RST" : "an mDNS goodbye";
}

constexpr unsigned finFlag   = 0x01;
constexpr unsigned synFlag   = 0x02;
constexpr unsigned resetFlag = 0x04;
constexpr unsigned ackFlag   = 0x10;

// A segment of the server's to port 7 of the leased address, without data.
[[nodiscard]] Bytes segmentToLease(Family        family,
                                   unsigned      flags,
                                   std::uint32_t sequence,
                                   std::uint32_t acknowledgment) {
    Bytes segment(20);
    storeBigEndian<std::uint16_t>(segment, 0, 4000);
    storeBigEndian<std::uint16_t>(segment, 2, 7);
    storeBigEndian<std::uint32_t>(segment, 4, sequence);
    storeBigEndian<std::uint32_t>(segment, 8, acknowledgment);
    segment[12] = std::byte{5U << 4U};
    segment[13] = static_cast<std::byte>(flags);
    storeBigEndian<std::uint16_t>(segment, 14, 1024);
    if(family == Family::v6) {
        storeBigEndian<std::uint16_t>(segment, 16, l4ChecksumV6(serverLl, assigned, 6, segment));
        Bytes packet(40);
        packet[0] = std::byte{0x60};
        storeBigEndian<std::uint16_t>(packet, 4, 20);
        packet[6] = std::byte{6};
        packet[7] = std::byte{64};
        std::ranges::copy(serverLl.bytes, packet.begin() + 8);
        std::ranges::copy(assigned.bytes, packet.begin() + 24);
        packet.insert(packet.end(), segment.begin(), segment.end());
        return ethernet(Config::mac, 0x86dd, packet);
    }
    storeBigEndian<std::uint16_t>(segment, 16, l4Checksum(serverIp, leased, 6, segment));
    Bytes packet(20);
    packet[0] = std::byte{0x45};
    storeBigEndian<std::uint16_t>(packet, 2, 40);
    packet[8] = std::byte{64};
    packet[9] = std::byte{6};
    std::ranges::copy(serverIp.octets, packet.begin() + 12);
    std::ranges::copy(leased.octets, packet.begin() + 16);
    storeBigEndian<std::uint16_t>(packet, 10, ipChecksum(std::span<std::byte const>{packet}));
    packet.insert(packet.end(), segment.begin(), segment.end());
    return ethernet(Config::mac, 0x0800, packet);
}

// The TCP segment in a frame from the leased address; empty: none.
[[nodiscard]] std::span<std::byte const> segmentIn(std::span<std::byte const> frame,
                                                   Family                     family) {
    bool const v6 = family == Family::v6;
    if(!isFrom(frame, family) || octet(frame, 14 + (v6 ? 6U : 9U)) != 6) { return {}; }
    return frame.subspan(14 + (v6 ? 40U : 20U));
}

[[nodiscard]] bool isLast(std::span<std::byte const> frame,
                          Family                     family,
                          Last                       last) {
    if(last == Last::goodbye) {
        return isFrom(frame, family) && octet(frame, 14 + 9) == 17
            && loadBigEndian<std::uint16_t>(frame, 14 + 20 + 2) == mdns::port;
    }
    auto const segment = segmentIn(frame, family);
    return !segment.empty()
        && (octet(segment, 13) & (last == Last::fin ? finFlag : resetFlag)) != 0;
}

// The server's connection to port 7; the link holds what leaves from here on.
[[nodiscard]] TcpStream<Stack> connected(Station& station) {
    station.stack.arp.learn(serverIp, serverMac, FuzzClock::now());
    station.stack.ndp.learn(serverLl, serverMac, FuzzClock::now());
    station.held = true;
    while(!station.ring.empty()) { station.ring.pop(); }
    Bytes syn = segmentToLease(station.family, synFlag, 1000, 0);
    station.stack.onFrame(std::span{syn}, FuzzClock::now());
    station.run(5ms);
    for(; !station.ring.empty(); station.ring.pop()) {
        auto const segment = segmentIn(station.ring.front()->data(), station.family);
        if(segment.empty() || (octet(segment, 13) & synFlag) == 0) { continue; }
        Bytes answer = segmentToLease(station.family,
                                      ackFlag,
                                      1001,
                                      loadBigEndian<std::uint32_t>(segment, 4) + 1);
        station.stack.onFrame(std::span{answer}, FuzzClock::now());
    }
    return station.stack.accept(7);
}

// RFC 6762 section 10.1 and RFC 9293 section 3.6: the last word tells the others that nothing more comes. Said before
// the application gave the address up, it leaves; from an address that was taken it would speak for whoever has it now.
void testTheLastWord() {
    std::printf("a last word waits for the link when the address goes\n");
    for(auto const& [family, last] :
        {
          std::pair{Family::v4,     Last::fin},
          {Family::v4,   Last::reset},
          {Family::v4, Last::goodbye},
          {Family::v6,     Last::fin},
          {Family::v6,   Last::reset}
    })
    {
        for(bool const taken : {false, true}) {
            Station                                 station{family, 100s};
            MdnsResponder<Stack, FuzzClock, Traits> mdns{station.stack};
            (void)station.stack.tcpListen(7);
            station.settle();
            station.answering = false;
            if(last == Last::goodbye) {
                (void)mdns.start("lease");
                for(auto waited = 0ms; waited < 5s; waited += 1ms) {
                    station.step();
                    mdns.service(NetFuzz::tick());
                }
            }
            station.runToT1();
            station.run(40s);
            auto stream = connected(station);
            if(last == Last::goodbye) {
                mdns.stop();
            } else if(last == Last::fin) {
                stream.close();
            } else {
                stream.abort();
            }
            station.run(5ms);
            bool staged = false;
            (void)station.ring.drop([&](std::span<std::byte const> frame) {
                staged = staged || isLast(frame, family, last);
                return false;
            });
            if(taken) {
                (void)station.until([&] { return !station.holds(); }, 200s);
            } else if(family == Family::v4) {
                station.stack.dhcpClient.restart();
            } else {
                station.stack.dhcpv6.restart();
            }
            bool leaves = false;
            for(; !station.ring.empty(); station.ring.pop()) {
                leaves = leaves || isLast(station.ring.front()->data(), family, last);
            }
            check(staged && !station.holds() && leaves == !taken,
                  std::string{nameOf(family)} + (taken ? ", taken: " : ", given up: ")
                    + std::string{nameOf(last)}
                    + (!staged  ? " was not staged"
                       : leaves ? " leaves"
                                : " is dropped"));
            (void)UcLogShim::taken("dhcp: lease expired");
            (void)UcLogShim::taken("dhcpv6: lease expired");
        }
    }
}

// The ring's numbers hold for the frames that stay, whichever go, and its front is a frame.
void testTheRingWithoutSomeOfItsFrames() {
    std::printf("the staging ring, some of its frames dropped\n");
    PacketPool<Traits> pool{};
    unsigned           wrong = 0;
    for(unsigned gone = 0; gone < 64; ++gone) {
        for(bool const begun : {false, true}) {
            TxStagingRing<Traits> ring{};
            for(unsigned i = 0; i < 6; ++i) {
                auto packet      = pool.allocate(60);
                packet.data()[0] = static_cast<std::byte>(i);
                if(!ring.push(std::move(packet))) { ++wrong; }
            }
            if(begun) { ring.begin(); }
            unsigned const    goes    = begun ? gone & ~1U : gone;
            std::size_t const dropped = ring.drop([&](std::span<std::byte const> frame) {
                return ((gone >> octet(frame, 0)) & 1U) != 0;
            });
            wrong += dropped == static_cast<unsigned>(std::popcount(goes)) ? 0U : 1U;
            for(unsigned i = 0; i < 6; ++i) {
                if(((goes >> i) & 1U) != 0) { continue; }
                // Frame i has the number i + 1.
                wrong += !ring.empty() && octet(ring.front()->data(), 0) == i && ring.left() == i
                          && !ring.hasLeft(i + 1) && ring.newest() == 6
                         ? 0U
                         : 1U;
                ring.pop();
                wrong += ring.hasLeft(i + 1) ? 0U : 1U;
            }
            wrong += ring.empty() && ring.front() == nullptr && ring.left() == 6 ? 0U : 1U;

            // One behind a front that has left has not begun.
            for(unsigned i = 0; i < 2; ++i) {
                if(!ring.push(pool.allocate(60))) { ++wrong; }
            }
            ring.begin();
            ring.pop();
            wrong += ring.drop([](auto const&) { return true; }) == 1 && ring.empty() ? 0U : 1U;

            // What a lost link takes with it is what was still there.
            for(unsigned i = 0; i < 6; ++i) {
                auto packet      = pool.allocate(60);
                packet.data()[0] = static_cast<std::byte>(i);
                if(!ring.push(std::move(packet))) { ++wrong; }
            }
            if(begun) { ring.begin(); }
            (void)ring.drop([&](std::span<std::byte const> frame) {
                return ((gone >> octet(frame, 0)) & 1U) != 0;
            });
            std::size_t const stays = 6U - static_cast<unsigned>(std::popcount(goes));
            wrong += ring.clear() == stays && ring.empty() && ring.left() == 14 ? 0U : 1U;
        }
    }
    check(wrong == 0,
          "each of 64 choices, the front begun or not: " + std::to_string(wrong) + " wrong");
}

}   // namespace

int main() {
    // The flood first: no line above a debug line is expected of it.
    testALeaseOutlivesAFlood();
    testRebindingKeepsTheLeaseInAFlood();
    testT1AndT2HoldInAFlood();
    testAnAddressIsFoundInAFlood();
    testARenewalToAServerNotKnownLosesOneInterval();
    testAServerNoRouteLeadsToIsNotAskedOnEveryPass();
    testElapsedTimeOfALongExchange();
    testARefusedRenewalStaysDue();
    testAnAckIsReadWhileTheNextCopyIsRefused();
    testARefusedRequestUsesUpNoCopy();
    testARefusedRebootStaysDue();
    testADeclineLeavesAFullRing();
    testARefusedQuestionForAHeldLeaseStaysDue();
    testALinkThatTakesNothingIsSilent();
    testNothingLeavesFromAnAddressThatWasTaken();
    testWhatWasSentLeavesWhenTheAddressIsGivenUp();
    testTheLastWord();
    testTheRingWithoutSomeOfItsFrames();

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

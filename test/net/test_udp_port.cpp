// UdpPort - the UDP analogue of TcpConnectionPool::Port, and the last of
// the "included by the application, instantiated by no test" headers.
//
// It is 100 lines and almost all of it is a four-flag state machine, which is
// the part worth testing: `opened_once_`, `recovered_`, `failing_` and
// `just_failed_` exist to answer two questions a service asks every poll -
// "am I bound?" and "has that just CHANGED?" - without the service keeping a
// flag of its own.
//
// That flag is the bug this class was written to remove. Its own header says
// it: "Code that bound once and latched a 'listening' flag left that port dead
// until the next reboot, which from the outside is indistinguishable from a
// firewall." The socket table is small and shared - DNS and SNTP take ephemeral
// sockets around an exchange - so a bind really does fail for a few hundred
// milliseconds at start-up and really does succeed straight afterwards.
//
// So the tests below are mostly about EDGES, not states: a failure reported
// once per streak rather than once per poll, a recovery reported once and only
// when the port had genuinely been bound before.

#include "HostEnvironment.hpp"
#include "kvasir/Net/UdpPort.hpp"

#include <chrono>
#include <cstdio>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

using namespace Kvasir::Net;
using NetFuzz::FuzzClock;

namespace {

int failures = 0;
int checks   = 0;

void check(bool               ok,
           std::string const& what) {
    ++checks;
    std::printf("  %-70s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

// The three things UdpPort asks an Eth for. A driver supplies these
// alongside a great deal of hardware; the binding uses only these.
struct HostEth {
    using Stack     = NetFuzz::NullLink::Stack;
    using Clock     = FuzzClock;
    using UdpSocket = Kvasir::Net::UdpSocket<Stack>;

    Stack* stack{};

    UdpSocket openUdp(std::uint16_t port,
                      PortClass     which) {
        return stack->openUdp(port, which);
    }
};

using Binding = UdpPort<HostEth>;

// FuzzTraits gives four UDP sockets in total, and the DHCP clients are disabled
// in NullLink, so all four are available to a test. Small enough that
// exhaustion - the whole reason this class retries - is reachable.
constexpr std::uint16_t sockets = 4;

struct Board {
    NetFuzz::NullLink link;
    HostEth           eth{};

    Board() {
        FuzzClock::reset();
        eth.stack = &link.stack;
    }

    Board(Board const&)            = delete;
    Board& operator=(Board const&) = delete;

    // Hold every remaining socket, so the next bind must fail.
    std::vector<Kvasir::Net::UdpSocket<NetFuzz::NullLink::Stack>> hog(std::uint16_t from) {
        std::vector<Kvasir::Net::UdpSocket<NetFuzz::NullLink::Stack>> held;
        for(std::uint16_t i = 0; i < sockets + 2; ++i) {
            auto p = link.stack.openUdp(static_cast<std::uint16_t>(from + i));
            if(!p) { break; }
            held.push_back(std::move(p));
        }
        return held;
    }
};

// ---------------------------------------------------------------------------

void testAFreshBindingOpensOnDemand() {
    // Positive control: without it, every "did not report" below could be a
    // binding that never bound anything.
    Board   board;
    Binding binding{board.eth, 9000};

    check(!static_cast<bool>(binding), "a fresh binding holds no socket");
    check(binding.number() == 9000, "and reports the port it was constructed for");
    check(binding.open(), "open() binds the port");
    check(static_cast<bool>(binding), "and the binding now holds a socket");
}

void testTheFirstBindIsNotARecovery() {
    // A start-up bind is not a recovery, and reporting it as one would put a
    // "port recovered" line in the log of every clean boot - which is how a log
    // line stops meaning anything.
    Board   board;
    Binding binding{board.eth, 9000};
    check(binding.open(), "the port binds");
    check(!binding.wasRecovered(), "the first successful bind is not reported as a recovery");
    check(!binding.justFailed(), "nor as a failure");
}

void testOpenIsIdempotent() {
    // Services call open() every pass rather than tracking a flag of their own.
    // It must not rebind, and must not keep reporting anything.
    Board   board;
    Binding binding{board.eth, 9000};
    check(binding.open(), "the port binds");

    for(int i = 0; i < 10; ++i) {
        check(binding.open() && !binding.wasRecovered() && !binding.justFailed(),
              "open() on an already-bound port is silent and succeeds");
    }
}

void testAFailingBindIsReportedOncePerStreak() {
    // The contract that makes it safe to call open() every poll: a service that
    // logs on just_failed() gets one line per outage, not one per pass. At a
    // few hundred polls a second the difference is a usable log and an unusable
    // one.
    Board      board;
    auto const held = board.hog(9100);
    Binding    binding{board.eth, 9000};

    check(!binding.open(), "with the socket table full, the bind fails");
    check(binding.justFailed(), "and the first failure is reported");

    std::size_t reported = 0;
    for(int i = 0; i < 20; ++i) {
        (void)binding.open();
        if(binding.justFailed()) { ++reported; }
    }
    check(reported == 0, "but the next twenty failures are not reported again");
    check(!binding.wasRecovered(), "and nothing claims a recovery while it is still failing");
}

void testAPortThatFailedFirstCanStillBindLater() {
    // The bug this class exists to prevent. A port whose first bind failed must
    // not stay dead - from outside, a permanently unbound service is
    // indistinguishable from a firewall.
    Board   board;
    auto    held = board.hog(9100);
    Binding binding{board.eth, 9000};
    check(!binding.open(), "the first bind fails because nothing is free");

    held.clear();   // the ephemeral sockets go back
    check(binding.open(), "and the port binds as soon as a socket is free again");
    check(static_cast<bool>(binding), "the binding holds a socket afterwards");
    check(!binding.wasRecovered(),
          "this is still a first bind, not a recovery - it had never been bound");
}

void testAPortThatWasLostAndComesBackReportsARecovery() {
    // The other edge, and the one worth a log line: a port that WAS serving,
    // was torn down, and is serving again. Reported exactly once.
    Board   board;
    Binding binding{board.eth, 9000};
    check(binding.open(), "the port binds");
    check(!binding.wasRecovered(), "the first bind is not a recovery");

    binding.reset();
    check(!static_cast<bool>(binding), "reset() gives the socket back");

    check(binding.open(), "the port re-binds");
    check(binding.wasRecovered(), "and THIS is reported as a recovery");
    check(binding.open() && !binding.wasRecovered(), "reported once, not on every pass afterwards");
}

void testARecoverySurvivesAFailingStreakInBetween() {
    // The realistic sequence: serving, link lost, socket table busy for a
    // while, then free. The recovery must still be reported when it finally
    // comes back, and the failures in between must not consume it.
    Board   board;
    Binding binding{board.eth, 9000};
    check(binding.open(), "the port binds");
    binding.reset();

    auto held = board.hog(9100);
    check(!binding.open(), "while the table is full it cannot re-bind");
    check(binding.justFailed(), "the outage is reported once");
    for(int i = 0; i < 5; ++i) { (void)binding.open(); }

    held.clear();
    check(binding.open(), "it re-binds once a socket frees up");
    check(binding.wasRecovered(), "and the recovery is still reported after a run of failures");
}

void testTheSocketIsReachableThroughTheBinding() {
    // A service uses the binding in place of the socket, so the accessors have
    // to actually reach it - and a datagram sent to the bound port has to
    // arrive through them.
    Board   board;
    Binding binding{board.eth, 9000, PortClass::service};
    check(binding.open(), "a service-class port binds");
    check(!binding->receive().has_value(),
          "operator-> reaches the bound socket, with nothing queued");
}

void testAnExhaustedPoolIsNamedNoPacket() {
    // The copying send_to needs a pool packet to copy into. With every slot
    // held it used to return the same `false` as "no route", and a service
    // could not tell a pool sized too small from a peer that is not there.
    Board board;
    auto& stack = board.link.stack;
    stack.arp.insert(Ipv4Address{"192.0.2.60"}, MacAddress{"02:00:00:00:00:02"}, FuzzClock::now());
    Binding binding{board.eth, 9003};
    check(binding.open(), "a port binds");
    UdpEndpoint const              peer{IpAddr{Ipv4Address{"192.0.2.60"}}, 9002};
    std::array<std::byte, 8> const payload{};

    check(binding->sendTo(peer, std::span<std::byte const>{payload}) == SendResult::queued,
          "with a free pool the datagram is queued");

    std::vector<decltype(binding->allocate(1))> held;
    for(int i = 0; i < 4096; ++i) {
        auto packet = binding->allocate(64);
        if(!packet) { break; }
        held.push_back(std::move(packet));
    }
    check(!held.empty() && held.size() < 4096, "every pool slot is now held");
    auto const exhausted = stack.host.stats.packetPoolExhausted;
    check(binding->sendTo(peer, std::span<std::byte const>{payload}) == SendResult::noPacket,
          "and the copying send says no_packet");
    check(stack.host.stats.packetPoolExhausted == exhausted + 1,
          "which is counted: the services that send do not look at what a send returns");

    held.clear();
    check(binding->sendTo(peer, std::span<std::byte const>{payload}) == SendResult::queued,
          "releasing them makes it queued again");
}

void testAZeroCopyPacketDoesNotCarryThePreviousOccupant() {
    // A pool slot is reused, and allocate() does not clear it. A service that
    // fills only part of the packet therefore sends the rest of whatever was
    // there before - which is what UdpSourceService did with 1020 of its
    // 1024 bytes. allocate_zeroed is the contract a
    // partial fill needs; this proves the hazard is real and the remedy works.
    Board board;
    auto& stack = board.link.stack;
    stack.arp.insert(Ipv4Address{"192.0.2.60"}, MacAddress{"02:00:00:00:00:02"}, FuzzClock::now());
    Binding binding{board.eth, 9001};
    check(binding.open(), "a port binds");
    UdpEndpoint const peer{IpAddr{Ipv4Address{"192.0.2.60"}}, 9002};

    // Leave a recognisable pattern in a slot by sending it.
    {
        auto packet = binding->allocate(512);
        check(static_cast<bool>(packet), "a pool packet is allocated");
        std::ranges::fill(packet.data(), std::byte{0xAB});
        check(binding->sendTo(peer, std::move(packet)) == SendResult::queued, "and queued");
    }
    // The pool hands slots out in some order; take every slot once so the
    // patterned one is certainly among them, and look at what each holds.
    bool staleSeen = false;
    bool zeroClean = true;
    for(int round = 0; round < 16; ++round) {
        auto raw = binding->allocate(512);
        if(!raw) { break; }
        auto const bytes = raw.data();
        if(std::ranges::any_of(bytes, [](std::byte b) { return b == std::byte{0xAB}; })) {
            staleSeen = true;
        }
        raw.reset();
        auto clean = binding->allocateZeroed(512);
        if(!clean) { break; }
        if(std::ranges::any_of(clean.data(), [](std::byte b) { return b != std::byte{0}; })) {
            zeroClean = false;
        }
        clean.reset();
    }
    check(staleSeen,
          "allocate() hands back a slot still holding the previous datagram (the hazard)");
    check(zeroClean, "allocate_zeroed() never does");
}

// Ethernet + IPv4 + UDP from 192.0.2.60 to `dst`:`port`, checksum 0
// (legal for v4) and the IP header checksummed.
std::vector<std::byte> udpFrameTo(Ipv4Address                dst,
                                  std::uint16_t              port,
                                  std::span<std::byte const> payload,
                                  bool                       broadcastMac = false) {
    std::vector<std::byte> f(14 + 20 + 8 + payload.size(), std::byte{0});
    MacAddress const       our{"02:00:00:00:00:01"};
    if(broadcastMac) {
        std::ranges::fill(std::span{f}.first(6), std::byte{0xff});
    } else {
        std::ranges::copy(our.octets, f.begin());
    }
    MacAddress const peer{"02:00:00:00:00:02"};
    std::ranges::copy(peer.octets, f.begin() + 6);
    storeBigEndian<std::uint16_t>(f, 12, 0x0800);
    auto const ip = std::span{f}.subspan(14);
    ip[0]         = std::byte{0x45};
    storeBigEndian<std::uint16_t>(ip, 2, static_cast<std::uint16_t>(20 + 8 + payload.size()));
    ip[8] = std::byte{64};
    ip[9] = std::byte{17};
    std::ranges::copy(Ipv4Address{"192.0.2.60"}.octets, ip.subspan(12).begin());
    std::ranges::copy(dst.octets, ip.subspan(16).begin());
    storeBigEndian<std::uint16_t>(ip, 10, ipChecksum(std::span<std::byte const>{ip.first(20)}));
    auto const udp = ip.subspan(20);
    storeBigEndian<std::uint16_t>(udp, 0, 40000);
    storeBigEndian<std::uint16_t>(udp, 2, port);
    storeBigEndian<std::uint16_t>(udp, 4, static_cast<std::uint16_t>(8 + payload.size()));
    std::ranges::copy(payload, udp.subspan(8).begin());
    return f;
}

void testAFullSocketQueueDropsAndCounts() {
    // The socket-level receive path had no test: queue-full drops were
    // silent (no counter), and a service could not tell a datagram sent to
    // it from one sent to everybody, nor a truncated copy from a whole one.
    Board board;
    auto& stack   = board.link.stack;
    stack.host.ip = Ipv4Address{"192.0.2.50"};
    // FuzzTraits has no service pool, so this port comes from the bulk pool
    // and its queue is udpRxDatagrams deep.
    constexpr std::size_t depth = NetFuzz::FuzzTraits::udpRxDatagrams;
    Binding               binding{board.eth, 9010, PortClass::service};
    check(binding.open(), "a port binds");

    std::array<std::byte, 300> const body{};
    auto const                       before = stack.host.stats.udpDroppedNoRoom;
    for(std::size_t i = 0; i < depth + 3; ++i) {
        auto f = udpFrameTo(Ipv4Address{"192.0.2.50"}, 9010, std::span<std::byte const>{body});
        stack.onFrame(std::span<std::byte>{f}, FuzzClock::now());
    }
    check(stack.host.stats.udpDroppedNoRoom == before + 3,
          "three datagrams more than the queue holds: three dropped, and counted");

    std::array<std::byte, 64> small{};
    auto const                first = binding->receive(std::span<std::byte>{small});
    check(first.has_value() && first->truncated && first->data.size() == 64,
          "a 300-byte datagram into a 64-byte buffer is reported truncated");
    check(stack.host.stats.udpRxTruncated == 1,
          "and counted: no reader in the stack looks at the flag");
    check(first.has_value() && first->to.isV4() && first->to.v4() == Ipv4Address{"192.0.2.50"},
          "and carries the address it was sent to");
    auto const second = binding->receive();
    check(second.has_value() && second->toUnicast(), "the zero-copy form says it was unicast");
    for(std::size_t i = 2; i < depth; ++i) { (void)binding->receive(); }
    check(!binding->receive().has_value(), "and the queue is empty again");

    // A broadcast to the port is delivered and says so.
    auto bf
      = udpFrameTo(Ipv4Address{"255.255.255.255"}, 9010, std::span<std::byte const>{small}, true);
    stack.onFrame(std::span<std::byte>{bf}, FuzzClock::now());
    auto const bcast = binding->receive();
    check(bcast.has_value() && !bcast->toUnicast(),
          "a datagram to 255.255.255.255 is marked as not unicast");
}

// "Refused by the IP layer" is told to the caller - and the resolver, the address clients and both address servers
// do not look. And a frame the stack builds for itself (here: the ARP request for the datagram's neighbour) had no
// way at all to say that there was no packet for it.
void testADatagramThatDoesNotLeaveIsCounted() {
    std::printf("datagrams that do not leave\n");
    {
        Board board;
        auto& stack = board.link.stack;
        stack.arp.insert(Ipv4Address{"192.0.2.60"},
                         MacAddress{"02:00:00:00:00:02"},
                         FuzzClock::now());
        Binding binding{board.eth, 9040};
        (void)binding.open();
        UdpEndpoint const              peer{IpAddr{Ipv4Address{"192.0.2.60"}}, 9002};
        std::array<std::byte, 8> const payload{};
        board.link.refuseFrames = true;
        check(binding->sendTo(peer, std::span<std::byte const>{payload}) == SendResult::refused
                && stack.host.stats.udpSendRefused == 1,
              "a datagram the driver has no room for: refused, and counted");
    }
    {
        // The neighbour is not known: the datagram would wait in its own packet, and the ARP request needs
        // another. With none left the datagram does not wait (NeighborCache::mayPark: not in the pool's receive
        // reserve) - its packet goes back, and the ARP request leaves in it.
        Board   board;
        auto&   stack = board.link.stack;
        Binding binding{board.eth, 9041};
        (void)binding.open();
        auto                                        datagram = binding->allocate(8);
        std::vector<decltype(binding->allocate(1))> held;
        for(int i = 0; i < 4096; ++i) {
            auto packet = binding->allocate(64);
            if(!packet) { break; }
            held.push_back(std::move(packet));
        }
        auto const dropped = stack.host.stats.neighborParkedDropped;
        auto const frames  = board.link.transmitted;
        (void)binding->sendTo(UdpEndpoint{IpAddr{Ipv4Address{"192.0.2.61"}}, 9002},
                              std::move(datagram));
        check(
          board.link.transmitted == frames + 1 && !stack.arp.pendingFor(Ipv4Address{"192.0.2.61"})
            && stack.host.stats.neighborParkedDropped == dropped + 1,
          "with no packet left a datagram does not wait for its neighbour: the ARP request leaves "
          "in its packet, and that is counted");
    }
    {
        // A datagram that waits, and no packet left when its ARP request is due again. What else the stack
        // sends in that pass finds no packet either (a router solicitation, a report): the same pass on a board
        // with no datagram waiting sends as much. The pool run dry is counted once, whoever asks it.
        struct Pass {
            std::size_t   sent{};
            std::uint32_t exhausted{};
            bool          waited{};
        };

        auto const passWith = [](bool waiting) {
            Board   board;
            auto&   stack = board.link.stack;
            Binding binding{board.eth, 9042};
            (void)binding.open();
            std::array<std::byte, 8> const payload{};
            Ipv4Address const              stranger{"192.0.2.62"};
            if(waiting) {
                (void)binding->sendTo(UdpEndpoint{IpAddr{stranger}, 9002},
                                      std::span<std::byte const>{payload});
            }
            std::vector<decltype(binding->allocate(1))> held;
            for(int i = 0; i < 4096; ++i) {
                auto packet = binding->allocate(64);
                if(!packet) { break; }
                held.push_back(std::move(packet));
            }
            auto const before = stack.host.stats.packetPoolExhausted;
            auto const frames = board.link.transmitted;
            FuzzClock::advance(NetFuzz::FuzzTraits::arpRequestRetry + std::chrono::milliseconds{1});
            stack.serviceSlow(FuzzClock::now());
            return Pass{board.link.transmitted - frames,
                        stack.host.stats.packetPoolExhausted - before,
                        stack.arp.pendingFor(stranger)};
        };
        Pass const waiting = passWith(true);
        Pass const control = passWith(false);
        check(waiting.waited, "precondition: the datagram waits for its neighbour");
        check(waiting.sent == control.sent && waiting.exhausted == 1,
              "an ARP request there is no packet for is not sent - and that is counted");
    }
    {
        // An answer copied into a packet of its own, with none to be had.
        Board board;
        auto& stack = board.link.stack;
        stack.arp.insert(Ipv4Address{"192.0.2.60"},
                         MacAddress{"02:00:00:00:00:02"},
                         FuzzClock::now());
        Binding binding{board.eth, 9043};
        (void)binding.open();
        std::array<std::byte, 8> const payload{};
        auto                           request
          = udpFrameTo(Ipv4Address{"192.0.2.50"}, 9043, std::span<std::byte const>{payload});
        stack.onFrame(std::span<std::byte>{request}, FuzzClock::now());
        std::vector<decltype(binding->allocate(1))> held;
        SendResult                                  said   = SendResult::queued;
        auto const                                  before = stack.host.stats.packetPoolExhausted;
        binding.service<64>([&](auto& d) {
            for(int i = 0; i < 4096; ++i) {
                auto packet = binding->allocate(64);
                if(!packet) { break; }
                held.push_back(std::move(packet));
            }
            said = binding->reply(d, std::span<std::byte const>{d.data});
        });
        check(said == SendResult::noPacket && stack.host.stats.packetPoolExhausted == before + 1,
              "an answer there is no packet for: said, and counted");
    }
    {
        // A packet that was not made for sending has no room in front for the headers.
        Board board;
        auto& stack = board.link.stack;
        stack.arp.insert(Ipv4Address{"192.0.2.60"},
                         MacAddress{"02:00:00:00:00:02"},
                         FuzzClock::now());
        Binding binding{board.eth, 9044};
        (void)binding.open();
        auto bare = stack.pool.allocate(8, 0);
        check(binding->sendTo(UdpEndpoint{IpAddr{Ipv4Address{"192.0.2.60"}}, 9002}, std::move(bare))
                  == SendResult::refused
                && stack.host.stats.udpSendRefused == 1,
              "a packet without room for the headers: refused, and counted");
    }
    {
        // A datagram that arrives, not in a pool packet of its own, while every packet is held: nothing to keep
        // it in.
        Board   board;
        auto&   stack = board.link.stack;
        Binding receiver{board.eth, 9042};
        (void)receiver.open();
        std::vector<decltype(receiver->allocate(1))> held;
        for(int i = 0; i < 4096; ++i) {
            auto packet = receiver->allocate(64);
            if(!packet) { break; }
            held.push_back(std::move(packet));
        }
        std::array<std::byte, 8> const payload{};
        auto const                     before = stack.host.stats.packetPoolExhausted;
        auto                           incoming
          = udpFrameTo(Ipv4Address{"192.0.2.50"}, 9042, std::span<std::byte const>{payload});
        stack.onFrame(std::span<std::byte>{incoming}, FuzzClock::now());
        check(!receiver->receive().has_value()
                && stack.host.stats.packetPoolExhausted == before + 1,
              "a datagram with no packet to be kept in is dropped, and counted");
    }
}

// A UDP datagram over IPv6 in an Ethernet frame, from the header layouts: RFC 8200 section 3 (version 6, payload
// length, next header 17, hop limit, the two addresses), RFC 768 (ports, length, checksum - which over IPv6 may
// not be left out, RFC 8200 section 8.1). From the peer's port 40000.
std::vector<std::byte> udp6Frame(Ipv6Address                from,
                                 Ipv6Address                dst,
                                 MacAddress                 dstMac,
                                 std::uint16_t              port,
                                 std::span<std::byte const> payload) {
    std::vector<std::byte> f(14 + 40 + 8 + payload.size(), std::byte{0});
    std::ranges::copy(dstMac.octets, f.begin());
    MacAddress const peer{"02:00:00:00:00:02"};
    std::ranges::copy(peer.octets, f.begin() + 6);
    storeBigEndian<std::uint16_t>(f, 12, 0x86dd);
    auto const ip = std::span{f}.subspan(14);
    ip[0]         = std::byte{0x60};
    storeBigEndian<std::uint16_t>(ip, 4, static_cast<std::uint16_t>(8 + payload.size()));
    ip[6] = std::byte{17};
    ip[7] = std::byte{64};
    std::ranges::copy(from.bytes, ip.subspan(8).begin());
    std::ranges::copy(dst.bytes, ip.subspan(24).begin());
    auto const udp = ip.subspan(40);
    storeBigEndian<std::uint16_t>(udp, 0, 40000);
    storeBigEndian<std::uint16_t>(udp, 2, port);
    storeBigEndian<std::uint16_t>(udp, 4, static_cast<std::uint16_t>(8 + payload.size()));
    std::ranges::copy(payload, udp.subspan(8).begin());
    storeBigEndian<std::uint16_t>(
      udp,
      6,
      l4ChecksumIp(IpAddr{from}, IpAddr{dst}, 17, std::span<std::byte const>{udp}));
    return f;
}

// Where a UDP datagram we sent came from and went to, read off the frame.
struct SentUdp {
    IpAddr        from{};
    IpAddr        to{};
    std::uint16_t fromPort{};
    std::uint16_t toPort{};
    std::size_t   payload{};
};

std::optional<SentUdp> lastUdpAmong(std::vector<std::vector<std::byte>> const& frames) {
    std::optional<SentUdp> last;
    for(auto const& frame : frames) {
        auto const f = std::span<std::byte const>{frame};
        if(f.size() < 14 + 20 + 8) { continue; }
        std::size_t udp = 0;
        SentUdp     sent{};
        if(loadBigEndian<std::uint16_t>(f, 12) == 0x0800 && f[14 + 9] == std::byte{17}) {
            Ipv4Address from{};
            Ipv4Address to{};
            std::ranges::copy(f.subspan(14 + 12, 4), from.octets.begin());
            std::ranges::copy(f.subspan(14 + 16, 4), to.octets.begin());
            sent.from = IpAddr{from};
            sent.to   = IpAddr{to};
            udp       = 14 + 20;
        } else if(loadBigEndian<std::uint16_t>(f, 12) == 0x86dd && f.size() >= 14 + 40 + 8
                  && f[14 + 6] == std::byte{17})
        {
            Ipv6Address from{};
            Ipv6Address to{};
            std::ranges::copy(f.subspan(14 + 8, 16), from.bytes.begin());
            std::ranges::copy(f.subspan(14 + 24, 16), to.bytes.begin());
            sent.from = IpAddr{from};
            sent.to   = IpAddr{to};
            udp       = 14 + 40;
        } else {
            continue;
        }
        sent.fromPort = loadBigEndian<std::uint16_t>(f, udp);
        sent.toPort   = loadBigEndian<std::uint16_t>(f, udp + 2);
        sent.payload  = loadBigEndian<std::uint16_t>(f, udp + 4) - 8U;
        last          = sent;
    }
    return last;
}

// RFC 1122 section 4.1.3.5: "A request/response application that uses UDP should use a source address for the
// response that is the same as the specific destination address of the request."
//
// Every service answered with sendTo(request.from), which lets source selection choose - and for a link-local
// peer that is our link-local address, whichever address the peer asked. A request from a link-local peer to
// the address a DHCPv6 server gave us was answered from the link-local one; the peer's connected socket took
// no datagram from there, and its host answered ours with a port unreachable. (The same fault TCP had for its
// connections.) Seen against the Linux kernel: 0 of 20 echoes arrived.
void testAReplyLeavesFromTheAddressTheRequestWasSentTo() {
    std::printf("the source of a reply\n");
    Board             board;
    auto&             link      = board.link;
    auto&             stack     = link.stack;
    Ipv6Address const linkLocal = linkLocalFromMac(stack.host.mac);
    Ipv6Address const assigned{"2001:db8::50"};
    Ipv6Address const peer{"fe80::2"};
    Ipv6Address const allNodes{"ff02::1"};
    MacAddress const  ourMac{"02:00:00:00:00:01"};
    MacAddress const  allNodesMac{"33:33:00:00:00:01"};
    stack.host.ip          = Ipv4Address{"192.0.2.50"};
    stack.host.v6LinkLocal = linkLocal;
    stack.host.v6Dhcp      = assigned;
    stack.host.v6HasDhcp   = true;
    stack.ndp.insert(peer, MacAddress{"02:00:00:00:00:02"}, FuzzClock::now());
    stack.arp.insert(Ipv4Address{"192.0.2.60"}, MacAddress{"02:00:00:00:00:02"}, FuzzClock::now());
    Binding binding{board.eth, 9030, PortClass::service};
    check(binding.open(), "a port binds");
    link.keepFrames = true;

    std::array<std::byte, 40> body{};
    body.fill(std::byte{0x5a});
    // One request in, the service's answer out: in a fresh packet, or in the request's own.
    auto const answerTo = [&](std::vector<std::byte> request, bool inTheSamePacket) {
        link.frames.clear();
        stack.onFrame(std::span<std::byte>{request}, FuzzClock::now());
        binding.service([&](auto& d) {
            if(inTheSamePacket && d.pkt) {
                (void)binding->reply(d, std::move(d.pkt));
            } else {
                (void)binding->reply(d, std::span<std::byte const>{d.data});
            }
        });
        return lastUdpAmong(link.frames);
    };
    auto const request6 = [&](Ipv6Address to, MacAddress mac) {
        return udp6Frame(peer, to, mac, 9030, std::span<std::byte const>{body});
    };

    auto const toAssigned = answerTo(request6(assigned, ourMac), false);
    check(toAssigned.has_value() && toAssigned->from == IpAddr{assigned},
          "asked at the assigned address by a link-local peer: answered from the assigned address");
    check(toAssigned.has_value() && toAssigned->to == IpAddr{peer} && toAssigned->toPort == 40000
            && toAssigned->fromPort == 9030 && toAssigned->payload == body.size(),
          "to the sender, port to port, with the payload");
    auto const inPlace = answerTo(request6(assigned, ourMac), true);
    check(inPlace.has_value() && inPlace->from == IpAddr{assigned} && inPlace->to == IpAddr{peer},
          "the same when the answer goes out in the request's own packet");
    auto const toLinkLocal = answerTo(request6(linkLocal, ourMac), false);
    check(toLinkLocal.has_value() && toLinkLocal->from == IpAddr{linkLocal},
          "asked at the link-local address: answered from that");
    auto const toGroup = answerTo(request6(allNodes, allNodesMac), false);
    check(toGroup.has_value() && toGroup->from == IpAddr{linkLocal},
          "asked at a group: no address of ours in the request, the one selected for the sender");

    link.frames.clear();
    (void)binding->sendTo(UdpEndpoint{IpAddr{peer}, 40000}, std::span<std::byte const>{body});
    auto const unasked = lastUdpAmong(link.frames);
    check(unasked.has_value() && unasked->from == IpAddr{linkLocal},
          "a datagram nobody asked for leaves from the selected address, as before");

    // Over IPv4 the host has one address.
    auto const v4
      = answerTo(udpFrameTo(Ipv4Address{"192.0.2.50"}, 9030, std::span<std::byte const>{body}),
                 false);
    check(v4.has_value() && v4->from == IpAddr{Ipv4Address{"192.0.2.50"}}
            && v4->to == IpAddr{Ipv4Address{"192.0.2.60"}},
          "IPv4: answered from the host's address");
    auto const broadcast = answerTo(
      udpFrameTo(Ipv4Address{"255.255.255.255"}, 9030, std::span<std::byte const>{body}, true),
      false);
    check(
      broadcast.has_value() && broadcast->from == IpAddr{Ipv4Address{"192.0.2.50"}},
      "IPv4, asked by broadcast: answered from the host's address, never from the broadcast one");
}

// A counter by its name, so that this file also builds against a stack without it (-1: no such counter).
long counter(NetFuzz::NullLink::Stack const& stack,
             std::string_view                name) {
    long value = -1;
    stack.host.stats.forEach([&](std::string_view n, std::string_view, std::uint32_t v) {
        if(n == name) { value = static_cast<long>(v); }
    });
    return value;
}

// RFC 1122 section 3.2.1.3: "When a host sends any datagram, the IP source address MUST be one of its own IP
// addresses", and 0.0.0.0 "MUST NOT be sent, except as a source address as part of an initialization procedure by
// which the host learns its own IP address" - which is the DHCP client's, and it does not send through a socket.
// The unspecified IPv6 address only on a duplicate address probe and MLD (RFC 4862 section 5.4.2, RFC 3590).
//
// After a lease ran out the host has no IPv4 address and still the gateway, the mask and the resolver (Dhcp.hpp
// clears the address alone), and the resolver's retransmissions left from 0.0.0.0 to the old resolver - seen in
// test_sim_addresses, 'everything' seed 242. Over IPv6 the link-local address is gone for its test after a link
// change (Slaac::restart), and source selection then gave ::. Every datagram the IP layers have no address of ours
// for is refused and counted, and the next one after an address came back leaves from it.
void testADatagramWithNoAddressToLeaveFromIsRefused() {
    std::printf("a datagram with no address of ours to leave from\n");
    std::array<std::byte, 8> const payload{};
    {
        Board board;
        auto& link  = board.link;
        auto& stack = link.stack;
        stack.arp.insert(Ipv4Address{"192.0.2.60"},
                         MacAddress{"02:00:00:00:00:02"},
                         FuzzClock::now());
        stack.arp.insert(Ipv4Address{"192.0.2.1"},
                         MacAddress{"02:00:00:00:00:aa"},
                         FuzzClock::now());
        Binding binding{board.eth, 9050};
        check(binding.open(), "precondition: a port binds");
        link.keepFrames = true;
        // What an expired lease leaves (DhcpClient::service): the address gone, the rest kept.
        stack.host.ip = Ipv4Address{};
        auto const sendTo
          = [&](Ipv4Address to) { return binding->sendTo(UdpEndpoint{IpAddr{to}, 53}, payload); };
        check(sendTo(Ipv4Address{"192.0.2.60"}) == SendResult::refused
                && sendTo(Ipv4Address{"192.0.2.1"}) == SendResult::refused
                && sendTo(Ipv4Address{"224.0.1.129"}) == SendResult::refused
                && sendTo(Ipv4Address{"255.255.255.255"}) == SendResult::refused,
              "IPv4, no address: to a neighbour, to the lease's resolver, to a group, to everyone "
              "- refused");
        check(counter(stack, "ip_no_source") == 4 && counter(stack, "udp_send_refused") == 4,
              "each counted where it was refused, and as a datagram that did not leave");
        // The layer's copying send, the one answers are built with (a port unreachable). A datagram to 0.0.0.0, which
        // used to draw one while the layer took it as its own, is nobody's now (test_ip_refusals).
        check(stack.ipv4.send(Ipv4Address{"192.0.2.60"},
                              IpProto::udp,
                              std::span<std::byte const>{payload},
                              FuzzClock::now())
                  == Dispatch::refused
                && counter(stack, "ip_no_source") == 5,
              "the copying send is refused as well");
        check(link.frames.empty(), "and nothing went out: no datagram, no ARP request");

        stack.host.ip = Ipv4Address{"192.0.2.50"};
        check(sendTo(Ipv4Address{"192.0.2.60"}) == SendResult::queued,
              "the address back: the next datagram goes");
        auto const sent = lastUdpAmong(link.frames);
        check(sent.has_value() && sent->from == IpAddr{Ipv4Address{"192.0.2.50"}}
                && counter(stack, "ip_no_source") == 5,
              "from it");
    }
    {
        Board             board;
        auto&             link  = board.link;
        auto&             stack = link.stack;
        Ipv6Address const peer{"fe80::2"};
        stack.ndp.insert(peer, MacAddress{"02:00:00:00:00:02"}, FuzzClock::now());
        Binding binding{board.eth, 9051};
        check(binding.open(), "precondition: a port binds");
        link.keepFrames = true;
        // The link-local address under its test, as Slaac::restart leaves it after a link change.
        stack.host.v6LinkLocal = Ipv6Address{};
        auto const sendTo
          = [&](Ipv6Address to) { return binding->sendTo(UdpEndpoint{IpAddr{to}, 53}, payload); };
        check(sendTo(peer) == SendResult::refused
                && sendTo(Ipv6Address{"ff02::1:2"}) == SendResult::refused,
              "IPv6, no link-local address: to a link-local neighbour, to a group - refused");
        check(counter(stack, "ip_no_source") == 2 && counter(stack, "udp_send_refused") == 2,
              "and counted");
        check(link.frames.empty(), "nothing went out from ::");

        // The layer's other ways out, each asked with the source it wrote: a datagram cut in fragments (RFC 8200
        // section 4.5) on a link of 1280 octets (section 5), and the copying send answers are built with (a port
        // unreachable). A packet to ::, which used to draw a port unreachable or a Parameter Problem while the layer
        // took it as its own, is nobody's now (test_ip_refusals).
        stack.host.v6LinkMtu = 1280;
        std::vector<std::byte> const large(1300);
        check(binding->sendTo(UdpEndpoint{IpAddr{peer}, 53}, std::span<std::byte const>{large})
                  == SendResult::refused
                && counter(stack, "ip_no_source") == 4 && counter(stack, "udp_send_refused") == 3,
              "IPv6, a datagram in two fragments: refused, each fragment counted");
        check(stack.ipv6.send(peer, 17, std::span<std::byte const>{payload}, FuzzClock::now())
                  == Dispatch::refused
                && counter(stack, "ip_no_source") == 5,
              "IPv6: the copying send is refused");
        check(link.frames.empty(), "nothing went out from :: on any of these ways");
        stack.host.v6LinkMtu = 0;

        stack.host.v6LinkLocal = linkLocalFromMac(stack.host.mac);
        check(sendTo(peer) == SendResult::queued, "the address back: the next datagram goes");
        auto const sent = lastUdpAmong(link.frames);
        check(sent.has_value() && sent->from == IpAddr{stack.host.v6LinkLocal}
                && counter(stack, "ip_no_source") == 5,
              "from it");
    }
}

// The arrival stamp a queued datagram carries (PTP's only input that is not
// on the wire): the time the frame came in, as the host timeline holds it.
// `Traits::udpRxTimestamps == false` swaps it for an empty type - 8 bytes off
// every queue slot - that reads as the epoch. No configuration used that, and
// it did not compile; this instantiates both.
struct StamplessSizing : NetFuzz::FuzzSizing {
    static constexpr bool udpRxTimestamps = false;
};

struct StamplessConfig : NetFuzz::FuzzConfig {
    using Traits = ResolvedTraits<StamplessSizing>;
};

template<typename Config>
std::optional<HostTime<std::chrono::nanoseconds>> arrivalOfOneDatagram() {
    using Stack     = NetStack<FuzzClock, Config>;
    auto stack      = std::make_unique<Stack>(NetFuzz::testKey());
    stack->host.ip  = Ipv4Address{"192.0.2.50"};
    stack->host.mac = Config::mac;
    auto socket     = stack->openUdp(9030);
    FuzzClock::advance(std::chrono::milliseconds{1234});
    std::array<std::byte, 8> const body{};
    auto f = udpFrameTo(Ipv4Address{"192.0.2.50"}, 9030, std::span<std::byte const>{body});
    stack->onFrame(std::span<std::byte>{f}, FuzzClock::now());
    FuzzClock::advance(std::chrono::milliseconds{50});   // drained later than it arrived
    auto const datagram = socket.receive();
    if(!datagram) { return std::nullopt; }
    return HostTime<std::chrono::nanoseconds>{datagram->arrival};
}

void testADatagramCarriesWhenItArrived() {
    FuzzClock::reset();
    auto const arrival = arrivalOfOneDatagram<NetFuzz::FuzzConfig>();
    check(arrival.has_value()
            && *arrival == HostTime<std::chrono::nanoseconds>{std::chrono::milliseconds{1234}},
          "a queued datagram carries the time its frame arrived, not when it was drained");

    using Stamped   = UdpSocketBase<FuzzClock, NetFuzz::FuzzTraits>::Queued;
    using Stampless = UdpSocketBase<FuzzClock, StamplessConfig::Traits>::Queued;
    static_assert(sizeof(Stampless) + sizeof(HostTime<std::chrono::nanoseconds>)
                  == sizeof(Stamped));
    FuzzClock::reset();
    auto const none = arrivalOfOneDatagram<StamplessConfig>();
    check(none.has_value() && *none == HostTime<std::chrono::nanoseconds>{},
          "without udpRxTimestamps the datagram still arrives, stamped with the epoch");
}

void testResetOnAnUnboundBindingIsHarmless() {
    // Services call reset() on teardown without knowing whether they ever
    // bound.
    Board   board;
    Binding binding{board.eth, 9000};
    binding.reset();
    check(!static_cast<bool>(binding), "reset() on a never-bound binding leaves it unbound");
    check(binding.open(), "and it can still bind afterwards");
    check(!binding.wasRecovered(),
          "a reset that gave nothing back does not manufacture a recovery");
}

std::vector<BindEvent> events{};

void record(BindEvent const& event) { events.push_back(event); }

void testTheReporterHearsEachTransitionOnce() {
    // The hook is what replaced the `bound()` helper every service carried:
    // one call per outage with the reason, one per recovery, nothing else.
    events.clear();
    Board   board;
    auto    held = board.hog(9100);
    Binding binding{board.eth, 9000, PortClass::bulk, &record};

    for(int i = 0; i < 5; ++i) { (void)binding.open(); }
    check(events.size() == 1, "a failing streak is reported once");
    check(events.size() == 1 && events[0].kind == BindEvent::Kind::failed && events[0].port == 9000
            && events[0].failure == BindFailure::noSocket,
          "as a failure on this port, with the reason");

    held.clear();
    check(binding.open(), "the port binds once a socket is free");
    check(events.size() == 1, "a first bind is not reported");

    binding.reset();
    (void)binding.open();
    check(events.size() == 2 && events[1].kind == BindEvent::Kind::recovered
            && events[1].port == 9000,
          "a re-bind after a loss is reported as a recovery");
    for(int i = 0; i < 5; ++i) { (void)binding.open(); }
    check(events.size() == 2, "and only once");

    Binding silent{board.eth, 9001};
    check(silent.open(), "a binding without a reporter still works");
}

// ---------------------------------------------------------------------------
// The pass shape: service(handler) opens, then drains.

void testServiceReceivesWithoutTheCallerEverCallingOpen() {
    Board   board{};
    auto&   stack = board.link.stack;
    Binding port{board.eth, 9020, PortClass::service};
    // Never open() here: that is the point. A datagram is queued only once the
    // port is bound, so the frame is offered on every pass exactly as a peer
    // that retries would - the first pass binds, the second delivers.
    std::array<std::byte, 8> const body{std::byte{1}, std::byte{2}, std::byte{3}};
    std::size_t                    handled = 0;
    for(int pass = 0; pass < 2; ++pass) {
        auto f = udpFrameTo(Ipv4Address{"192.0.2.50"}, 9020, std::span<std::byte const>{body});
        stack.onFrame(std::span<std::byte>{f}, FuzzClock::now());
        port.service([&](auto& datagram) {
            ++handled;
            check(datagram.data.size() == body.size() && datagram.data[2] == std::byte{3},
                  "the handler sees the payload");
            check(static_cast<bool>(datagram.pkt)
                    && datagram.data.data() == datagram.pkt.data().data(),
                  "the owning form hands out the pool packet, and `data` views it");
            check(!datagram.truncated, "nothing was cut");
        });
    }
    check(static_cast<bool>(port), "service() bound the port");
    check(handled == 1, "and delivered the datagram that arrived after the bind");
}

void testServiceWithABufferCopiesAndReportsTruncation() {
    Board   board{};
    auto&   stack = board.link.stack;
    Binding port{board.eth, 9021, PortClass::service};
    check(port.open(), "bound");
    std::array<std::byte, 300> body{};
    body[0]   = std::byte{0xAB};
    body[299] = std::byte{0xCD};
    auto f    = udpFrameTo(Ipv4Address{"192.0.2.50"}, 9021, std::span<std::byte const>{body});
    stack.onFrame(std::span<std::byte>{f}, FuzzClock::now());
    std::size_t handled = 0;
    port.service<64>([&](auto& datagram) {
        ++handled;
        check(datagram.truncated, "a 300-byte datagram into 64 bytes is reported truncated");
        check(datagram.data.size() == 64, "and the span is the filled prefix");
        check(datagram.data[0] == std::byte{0xAB}, "of the right bytes");
        check(!static_cast<bool>(datagram.pkt), "the copying form holds no pool packet");
    });
    check(handled == 1, "one datagram, one call");
    check(!port->receive().has_value(), "and it was consumed");
}

}   // namespace

int main() {
    std::printf("UDP port binding\n");
    testTheReporterHearsEachTransitionOnce();
    testAFreshBindingOpensOnDemand();
    testTheFirstBindIsNotARecovery();
    testOpenIsIdempotent();
    testAFailingBindIsReportedOncePerStreak();
    testAPortThatFailedFirstCanStillBindLater();
    testAPortThatWasLostAndComesBackReportsARecovery();
    testARecoverySurvivesAFailingStreakInBetween();
    testTheSocketIsReachableThroughTheBinding();
    testResetOnAnUnboundBindingIsHarmless();
    testAZeroCopyPacketDoesNotCarryThePreviousOccupant();
    testAFullSocketQueueDropsAndCounts();
    testAReplyLeavesFromTheAddressTheRequestWasSentTo();
    testADatagramThatDoesNotLeaveIsCounted();
    testADatagramWithNoAddressToLeaveFromIsRefused();
    testServiceReceivesWithoutTheCallerEverCallingOpen();
    testServiceWithABufferCopiesAndReportsTruncation();
    testAnExhaustedPoolIsNamedNoPacket();
    testADatagramCarriesWhenItArrived();

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

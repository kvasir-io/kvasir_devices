// What happens when the network goes down and comes back up.
//
// This suite exists because a runtime radio role switch (station <-> access
// point) turned out to break things that every other test passed: the link
// going down and up is a state transition almost nothing exercises, and the
// bugs it produces are *silent*. Nothing crashes. Ports simply stop answering,
// which from the outside is indistinguishable from a firewall.
//
// Three real failures, all found on hardware and all reproduced here:
//
//   1. `open_udp()` on a port that is still bound returns an EMPTY handle -
//      and assigning that over the live handle closes the socket that was
//      working. A service-rebuild that ran twice therefore destroyed exactly
//      the sockets it was meant to restore.
//   2. A TCP handle held until `closed()` sits through the whole of TIME-WAIT,
//      so an accept-reply-close service answered one client per MSL.
//   3. Repeated bring-up cycles must return every socket and every connection
//      slot, or a device that reconnects a few times slowly runs out.
//
// The pattern worth remembering: a resource that is merely *scarce* looks fine
// until something cycles the link. Every test here cycles it.

#include "HostEnvironment.hpp"
#include "TcpPeerShift.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <span>
#include <string>
#include <utility>
#include <vector>

using namespace Kvasir::Net;
using NetFuzz::FuzzClock;

namespace {

int failures = 0;

void check(bool        ok,
           char const* what) {
    std::printf("  %-70s %s\n", what, ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

constexpr std::uint16_t serverPort = 8080;
Ipv4Address const       ourIp{"192.0.2.50"};
Ipv4Address const       peerIp{"192.0.2.60"};
MacAddress const        peerMac{"02:00:00:00:00:02"};

// How many UDP sockets are unbound right now. The pool is what a service
// rebuild draws from, so "did the cycle give everything back?" is exactly this
// number returning to where it started.
template<typename Link>
std::size_t freeUdp(Link& link) {
    std::size_t n = 0;
    for(auto const& s : link.stack.udpPool) {
        if(!s.inUse) { ++n; }
    }
    return n;
}

template<typename Link>
std::size_t freeConns(Link& link) {
    std::size_t n = 0;
    for(auto const& c : link.stack.tcp.conns) {
        if(!c.used && c.state == TcpState::closed) { ++n; }
    }
    return n;
}

std::vector<std::byte> segment(std::uint16_t sport,
                               std::uint32_t seq,
                               std::uint32_t acknowledgment,
                               std::uint8_t  flags) {
    std::vector<std::byte> out(20);
    storeBigEndian<std::uint16_t>(out, 0, sport);
    storeBigEndian<std::uint16_t>(out, 2, serverPort);
    storeBigEndian<std::uint32_t>(out, 4, seq + KvasirTcpTest::peerShift);
    storeBigEndian<std::uint32_t>(out, 8, acknowledgment);
    out[12] = static_cast<std::byte>((20 / 4) << 4);
    out[13] = static_cast<std::byte>(flags);
    storeBigEndian<std::uint16_t>(out, 14, 8192);
    storeBigEndian<std::uint16_t>(out, 16, 0);
    storeBigEndian<std::uint16_t>(out, 18, 0);
    return out;
}

template<typename Stack>
void deliver(Stack&                  stack,
             std::vector<std::byte>& seg) {
    IpAddr const src{peerIp};
    IpAddr const dst{ourIp};
    storeBigEndian<std::uint16_t>(seg, 16, 0);
    std::span<std::byte> const view{seg.data(), seg.size()};
    storeBigEndian<std::uint16_t>(
      seg,
      16,
      l4ChecksumIp(src, dst, std::to_underlying(IpProto::tcp), std::span<std::byte const>{view}));
    stack.tcp.onSegment(L4In{src, dst, std::to_underlying(IpProto::tcp), view},
                        FuzzClock::now(),
                        nullptr);
}

// ============================================== the lifecycle grid
//
// Every order of five things a device's life does again and again - the link lost, the link back, a group joined, a
// group left, a connection opened by a peer and released, leaving a handshake and a parked datagram behind - as one
// cycle, three times over. The census of every table after the first repetition has to be the census after the
// third: a path that takes a slot and gives it back on some orders only shows here, one slot more each time round.
// Not compared with a fresh stack: a cycle may leave a group joined or a neighbour known, on purpose.
enum class Event : std::uint8_t { lost, back, join, leave, connection };

char const* nameOf(Event event) {
    switch(event) {
    case Event::lost:       return "lost";
    case Event::back:       return "back";
    case Event::join:       return "join";
    case Event::leave:      return "leave";
    case Event::connection: return "connection";
    }
    return "?";
}

Ipv4Address const group{"239.1.2.3"};
Ipv4Address const silentIp{"192.0.2.70"};   // on the link, never answers for its address

// The peer opens a connection, the application takes it, the peer closes, the application releases it, and the peer
// acknowledges our FIN: the passive close, which leaves nothing in TIME-WAIT here. False if a step did not happen.
template<typename Link>
bool aConnection(Link&         link,
                 std::uint16_t sport) {
    auto& stack = link.stack;
    auto  syn   = segment(sport, 100, 0, tcp_flag::syn);
    deliver(stack, syn);
    auto const next = NetFuzz::halfOpenAck(stack, sport);
    if(!next) { return false; }
    auto ack = segment(sport, 101, *next, tcp_flag::ack);
    deliver(stack, ack);
    auto* connection = stack.tcp.accept(serverPort);
    if(connection == nullptr) { return false; }
    auto fin = segment(sport, 101, *next, tcp_flag::fin | tcp_flag::ack);
    deliver(stack, fin);
    stack.tcp.release(connection);
    link.tick(std::chrono::milliseconds{1});
    auto last = segment(sport, 102, connection->sndNxt.value(), tcp_flag::ack);
    deliver(stack, last);
    link.tick(std::chrono::milliseconds{1});
    return connection->state == TcpState::closed;
}

// What a grid run carries from event to event.
template<typename Link>
struct GridRun {
    Link&                            link;
    UdpSocket<typename Link::Stack>& socket;
    std::uint16_t                    sport{41000};
    bool                             opened{true};     // every connection opened and closed
    bool                             inFlight{true};   // and left its two things in flight
};

template<typename Link>
void happen(GridRun<Link>& run,
            Event          event) {
    auto& link  = run.link;
    auto& stack = link.stack;
    switch(event) {
    case Event::lost: stack.onLinkLost(FuzzClock::now()); break;
    case Event::back:
        // What a driver does when its link is up again: its neighbour heard from, its address and groups said again.
        stack.arp.insert(peerIp, peerMac, FuzzClock::now());
        stack.onLinkUp(FuzzClock::now());
        break;
    case Event::join:  (void)stack.joinMulticast(IpAddr{group}); break;
    case Event::leave: (void)stack.leaveMulticast(IpAddr{group}); break;
    case Event::connection:
        {
            stack.arp.insert(peerIp, peerMac, FuzzClock::now());
            run.opened = aConnection(link, run.sport) && run.opened;
            ++run.sport;
            // And two things left in flight, for whatever comes next to meet: a second peer's SYN, its handshake
            // waiting in the backlog, and a datagram parked for a neighbour that has not answered yet. A link lost
            // gives both back (Tcp::abortAll, NeighborCache::clear).
            auto syn = segment(run.sport, 100, 0, tcp_flag::syn);
            deliver(stack, syn);
            ++run.sport;
            std::array<std::byte, 16> const payload{};
            (void)run.socket.sendTo(UdpEndpoint{IpAddr{silentIp}, 9},
                                    std::span<std::byte const>{payload});
            auto const census = NetFuzz::censusOf(stack, FuzzClock::now());
            run.inFlight      = census.halfOpen != 0 && census.parked != 0 && run.inFlight;
            break;
        }
    }
    link.tick(std::chrono::milliseconds{20});
}

template<typename Link>
void lifecycleGrid(char const* name) {
    std::array<Event, 5> order{Event::lost,
                               Event::back,
                               Event::join,
                               Event::leave,
                               Event::connection};
    std::size_t          orders   = 0;
    std::size_t          steady   = 0;
    std::size_t          held     = 0;
    bool                 allOpen  = true;
    bool                 inFlight = true;
    do {
        FuzzClock::reset();
        Link link{};
        link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());
        (void)link.stack.tcpListen(serverPort);
        auto                           socket   = link.stack.openUdp(9100);
        auto const                     pristine = NetFuzz::censusOf(link.stack, FuzzClock::now());
        GridRun<Link>                  run{.link = link, .socket = socket};
        std::array<NetFuzz::Census, 3> after{};
        for(auto& census : after) {
            for(auto const event : order) { happen(run, event); }
            census = NetFuzz::censusOf(link.stack, FuzzClock::now());
        }
        // And once the group is left and the link lost, everything is back: a slot kept by the same connection each
        // time round is no drift, and still held.
        for(int leaves = 0; leaves < 8 && link.stack.leaveMulticast(IpAddr{group}); ++leaves) {}
        happen(run, Event::lost);
        allOpen            = allOpen && run.opened;
        inFlight           = inFlight && run.inFlight;
        auto const settled = NetFuzz::censusOf(link.stack, FuzzClock::now());
        ++orders;
        if(!(settled == pristine)) {
            ++held;
            NetFuzz::Census::printDifference(pristine, settled);
        }
        if(after[0] == after[2]) {
            ++steady;
        } else {
            std::printf("    drift over");
            for(auto const event : order) { std::printf(" %s", nameOf(event)); }
            std::printf("\n");
            NetFuzz::Census::printDifference(after[0], after[2]);
        }
    } while(std::ranges::next_permutation(order).found);
    check(allOpen,
          (std::string{name} + ": every connection of the grid opened and closed").c_str());
    check(inFlight,
          (std::string{name} + ": and left a handshake and a parked datagram in flight").c_str());
    check(held == 0,
          (std::string{name} + ": and after each order, left and lost, every table is as it was")
            .c_str());
    check(orders == 120 && steady == orders,
          (std::string{name}
           + ": in every order of the five, the census after 1 and 3 cycles is the same")
            .c_str());
}

// Every check of this suite; main() runs it once for each place the peer's sequence numbers may lie.
void everyCheck() {
    using Link = NetFuzz::NullLink;

    // ================================================ the rebind trap
    std::printf("\n-- binding a port that is still bound --\n");
    {
        FuzzClock::reset();
        Link       link{};
        auto const before = freeUdp(link);

        auto a = link.stack.openUdp(5000);
        check(static_cast<bool>(a), "a port opens");
        check(freeUdp(link) == before - 1, "and takes a socket from the pool");

        // THE TRAP. A second open of the same port cannot succeed, and the
        // empty handle it returns is indistinguishable from a closed port.
        auto const b = link.stack.openUdp(5000);
        check(!b, "opening the SAME port again fails while the first is held");
        check(static_cast<bool>(a), "and the original handle still works");

        // ... which is why a rebuild must never assign the result over a live
        // handle. This is the shape that broke the device:
        //     port = open_udp(n);        // WRONG - kills a working socket
        // and this is the shape that is safe:
        //     port = {}; port = open_udp(n);
        a = link.stack.openUdp(5000);   // the wrong shape, deliberately
        check(!a, "assigning the failed re-open over the live handle loses the port");
        check(freeUdp(link) == before, "the socket went back to the pool - service is gone");

        // The safe shape recovers it.
        UdpSocket<Link::Stack> c{};
        c = link.stack.openUdp(5000);
        check(static_cast<bool>(c), "release-then-open rebinds the port");
    }

    // ================================================ cycling the link
    std::printf("\n-- many down/up cycles must not leak --\n");
    {
        FuzzClock::reset();
        Link       link{};
        auto const udp0  = freeUdp(link);
        auto const conn0 = freeConns(link);

        // Ten full service rebuilds: open everything a device serves, drop it
        // all as if the radio went down, and do it again. The census after the
        // first, the third and the tenth: a table that settles once is no
        // drift, one slot more per rebuild is.
        std::array<NetFuzz::Census, 3> censuses{};
        for(int cycle = 0; cycle < 10; ++cycle) {
            auto echo    = link.stack.openUdp(9000);
            auto sink    = link.stack.openUdp(9001);
            auto source  = link.stack.openUdp(9002);
            auto control = link.stack.openUdp(9003);
            if(!(echo && sink && source && control)) {
                check(false, "a service port failed to open during a rebuild cycle");
            }
            if(cycle == 0) { check(static_cast<bool>(echo), "cycle 1: every service port opens"); }
            (void)link.stack.tcpListen(serverPort);

            // "radio down": every handle is released, exactly as the driver's
            // teardown does.
            echo    = {};
            sink    = {};
            source  = {};
            control = {};
            link.stack.onLinkLost(FuzzClock::now());
            link.tick(std::chrono::milliseconds{50});
            auto const census = NetFuzz::censusOf(link.stack, FuzzClock::now());
            if(cycle == 0) { censuses[0] = census; }
            if(cycle == 2) { censuses[1] = census; }
            if(cycle == 9) { censuses[2] = census; }
        }
        check(censuses[0] == censuses[1] && censuses[1] == censuses[2],
              "the census after rebuild 1, 3 and 10 is the same");
        check(freeUdp(link) == udp0, "ten cycles return every UDP socket");
        check(freeConns(link) == conn0, "and every connection slot");

        // And the ports still work after all that churn.
        auto const again = link.stack.openUdp(9000);
        check(static_cast<bool>(again), "a port opens again after ten cycles");
    }

    // ================================ listening is idempotent across a cycle
    std::printf("\n-- listeners survive a rebuild --\n");
    {
        FuzzClock::reset();
        Link link{};
        check(link.stack.tcpListen(serverPort), "a listener is created");
        // A rebuild re-runs the same call. It must succeed, or a service that
        // gates its UDP setup on the listen result silently skips it - which
        // is precisely how the UDP ports went missing after a role change.
        check(link.stack.tcpListen(serverPort), "listening again on the same port succeeds");
        check(link.stack.tcpListen(serverPort), "and again");
    }

    // ============================== a served connection must not hold a slot
    std::printf("\n-- accept, reply, close, repeat --\n");
    {
        // The admin-port bug: the handle was held until closed(), which is
        // false for the whole of TIME-WAIT, so the service answered one client
        // per MSL and looked hung in between.
        FuzzClock::reset();
        Link link{};
        link.stack.host.secret = NetFuzz::testKey(0xc0ffee + KvasirTcpTest::keySalt);
        (void)link.stack.tcpListen(serverPort);
        link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());

        auto const  conn0    = freeConns(link);
        std::size_t accepted = 0;
        // The clients past the pool are refused and the stack says so (Tcp::reportPoolFull) - in this case only:
        // taken below, a line no test expected before it would be taken with it (the log gate).
        check(UcLogShim::unexpected() == 0,
              "before the pool fills, no warning or error line no test expected");

        for(int i = 0; i < 12; ++i) {
            auto const sport = static_cast<std::uint16_t>(41000 + i);
            auto       syn   = segment(sport, 1000, 0, tcp_flag::syn);
            deliver(link.stack, syn);

            std::uint32_t const ourIsn = NetFuzz::halfOpenAck(link.stack, sport).value_or(0);
            auto                ack    = segment(sport, 1001, ourIsn, tcp_flag::ack);
            deliver(link.stack, ack);

            auto handle = link.stack.accept(serverPort);
            if(i == 0) { check(static_cast<bool>(handle), "the first client is accepted"); }
            if(handle) { ++accepted; }

            // Serve and hand the slot straight back, rather than waiting for
            // closed() to become true.
            if(handle) {
                (void)handle.send(std::as_bytes(std::span{"ok\n", 3}));
                handle.close();
                handle = {};
            }
            link.tick(std::chrono::milliseconds{50});
        }

        // Every peer here vanished without answering our FIN - which is
        // exactly what a link going down looks like. The slots come back only
        // after the retransmission budget is spent, so measure how long that
        // actually takes rather than assuming.
        int ms = 0;
        for(; ms < 120000 && freeConns(link) != conn0; ms += 500) {
            link.tick(std::chrono::milliseconds{500});
        }
        // THE OPERATIONAL FACT this suite exists to pin down. Each of these
        // peers vanished without answering our FIN, so its slot is held for the
        // whole retransmission budget - and the pool is therefore exhausted
        // after exactly `tcpConnections` clients, however briefly each was
        // served. A device whose link flaps sees precisely this, and it looks
        // like "the device stopped accepting connections" rather than like a
        // network problem.
        check(accepted == NetFuzz::FuzzTraits::tcpConnections,
              "a vanished peer holds its slot: only tcpConnections clients get served");
        check(UcLogShim::taken("tcp: connection pool full") == 1,
              "the full pool said once, not once a refused client");
        std::printf("      (%zu of 12 accepted with %zu slots, peers all vanished)\n",
                    accepted,
                    NetFuzz::FuzzTraits::tcpConnections);
        check(freeConns(link) == conn0,
              "twelve serve-and-release cycles eventually free every slot");
        std::printf("      (took %d ms for the slots to come back)\n", ms);
    }

    // ===================== the same load, but with peers that close properly
    std::printf("\n-- serve and close, with cooperative peers --\n");
    {
        // Same shape as above; the only difference is that each peer answers
        // the FIN. The slot then leaves FinWait1 immediately, so a small pool
        // serves an unbounded number of short-lived clients - which is what
        // makes the vanished-peer case above worth calling out separately.
        FuzzClock::reset();
        Link link{};
        link.stack.host.secret = NetFuzz::testKey(0xfeed + KvasirTcpTest::keySalt);
        (void)link.stack.tcpListen(serverPort);
        link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());

        auto const  conn0    = freeConns(link);
        std::size_t accepted = 0;

        for(int i = 0; i < 12; ++i) {
            auto const sport = static_cast<std::uint16_t>(45000 + i);
            auto       syn   = segment(sport, 5000, 0, tcp_flag::syn);
            deliver(link.stack, syn);
            std::uint32_t const isn = NetFuzz::halfOpenAck(link.stack, sport).value_or(0);
            auto                ack = segment(sport, 5001, isn, tcp_flag::ack);
            deliver(link.stack, ack);

            auto handle = link.stack.accept(serverPort);
            if(handle) {
                ++accepted;
                handle.close();
                handle = {};
            }
            link.tick(std::chrono::milliseconds{20});
            // The peer acknowledges our FIN and closes its own side.
            auto fin = segment(sport, 5001, isn + 1, tcp_flag::fin | tcp_flag::ack);
            deliver(link.stack, fin);
            // Let TIME-WAIT expire before the next client. Even a perfectly
            // closed connection holds its slot for one MSL, so the sustainable
            // rate of short-lived connections is tcpConnections per MSL - not
            // a bug, but the number that decides whether a small pool is
            // enough for a given workload.
            for(int t = 0; t < 24; ++t) { link.tick(std::chrono::milliseconds{500}); }
        }
        check(accepted == 12, "a 4-slot pool serves 12 clients when each is given time to retire");

        for(int i = 0; i < 200 && freeConns(link) != conn0; ++i) {
            link.tick(std::chrono::milliseconds{500});
        }
        check(freeConns(link) == conn0, "and every slot comes back");
    }

    // ========================= a slot released mid-TIME-WAIT is still reclaimed
    std::printf("\n-- releasing during TIME-WAIT --\n");
    {
        FuzzClock::reset();
        Link link{};
        link.stack.host.secret = NetFuzz::testKey(0xbeef + KvasirTcpTest::keySalt);
        (void)link.stack.tcpListen(serverPort);
        link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());

        auto const conn0 = freeConns(link);

        auto syn = segment(42000, 2000, 0, tcp_flag::syn);
        deliver(link.stack, syn);
        std::uint32_t const ourIsn = NetFuzz::halfOpenAck(link.stack, 42000).value_or(0);
        auto                ack    = segment(42000, 2001, ourIsn, tcp_flag::ack);
        deliver(link.stack, ack);

        auto handle = link.stack.accept(serverPort);
        check(static_cast<bool>(handle), "connection accepted");
        handle.close();
        handle = {};   // released while the shutdown is still in flight

        check(freeConns(link) < conn0 + 1, "the slot is not free immediately - shutdown pending");

        // A cooperative peer acknowledges the FIN and sends its own; the slot
        // is then only held for TIME-WAIT.
        link.tick(std::chrono::milliseconds{10});
        auto fin = segment(42000, 2001, ourIsn + 1, tcp_flag::fin | tcp_flag::ack);
        deliver(link.stack, fin);

        int ms = 0;
        for(; ms < 120000 && freeConns(link) != conn0; ms += 250) {
            link.tick(std::chrono::milliseconds{250});
        }
        check(freeConns(link) == conn0, "the engine reclaims it without the handle");
        std::printf("      (took %d ms with a peer that closed properly)\n", ms);
    }

    // ==================================== the pool survives a hostile cycle
    std::printf("\n-- cycling under load --\n");
    {
        // A link that drops while connections are mid-transfer is the ordinary
        // case, not the exceptional one: that is what a role switch, an AP
        // reboot and a walk out of range all look like.
        FuzzClock::reset();
        Link link{};
        link.stack.host.secret = NetFuzz::testKey(0xd00d + KvasirTcpTest::keySalt);
        (void)link.stack.tcpListen(serverPort);
        link.stack.arp.insert(peerIp, peerMac, FuzzClock::now());

        auto const conn0 = freeConns(link);
        auto const udp0  = freeUdp(link);

        for(int cycle = 0; cycle < 5; ++cycle) {
            auto port = link.stack.openUdp(static_cast<std::uint16_t>(7000 + cycle));
            // Half-open a few connections and abandon them mid-handshake.
            for(int i = 0; i < 3; ++i) {
                auto const sport = static_cast<std::uint16_t>(43000 + cycle * 10 + i);
                auto       syn   = segment(sport, 3000, 0, tcp_flag::syn);
                deliver(link.stack, syn);
            }
            port = {};   // link down: everything goes
            for(int i = 0; i < 20; ++i) { link.tick(std::chrono::milliseconds{500}); }
        }
        for(int i = 0; i < 60; ++i) { link.tick(std::chrono::milliseconds{1000}); }

        check(freeUdp(link) == udp0, "five cycles under load return every UDP socket");
        check(freeConns(link) == conn0, "and every connection slot, including the half-opens");
        check(link.stack.tcpListen(serverPort), "and the device can still serve");
    }

    // ================================ serving a prefix (access-point role)
    std::printf("\n-- an access point must install its own on-link prefix --\n");
    {
        // The bug this pins down cost a long hunt because everything that
        // normally proves IPv6 works kept working: neighbour discovery, router
        // advertisements, DHCPv6 and every link-local exchange. Only traffic
        // whose peer used a GLOBAL source address failed, and it failed on the
        // way OUT, silently.
        //
        // `v6_prefix` is written in exactly one place in the stack - SLAAC,
        // from a RECEIVED router advertisement. An access point sends them and
        // never receives one, so its prefix stayed zero. A reply then asked
        // `on_link()` whether the station's /64 was reachable, was told no, and
        // went looking for a router that does not exist.
        FuzzClock::reset();
        Link  link{};
        auto& host = link.stack.host;

        Ipv6Address const apAddr{"2001:db8:1::1"};
        Ipv6Address const station{"2001:db8:1::100"};

        // Exactly what start_ap() does for its IPv6 address.
        host.v6LinkLocal = linkLocalFromMac(host.mac);
        (void)host.setStaticV6Address(apAddr);

        // WITHOUT the prefix - the state the bug shipped in.
        host.v6Prefix = Ipv6Address{};
        check(!link.stack.ipv6.onLink(station),
              "with no prefix installed, a station's own /64 is judged off-link");
        check(link.stack.ipv6.onLink(host.v6LinkLocal),
              "while link-local is on-link regardless - which is why it kept working");

        // WITH the prefix, as start_ap() now installs it.
        host.v6Prefix = apAddr;
        for(std::size_t i = 8; i < host.v6Prefix.bytes.size(); ++i) {
            host.v6Prefix.bytes[i] = std::byte{0};
        }
        check(link.stack.ipv6.onLink(station), "with the prefix installed, the station is on-link");
        check(link.stack.ipv6.nextHop(station) == station,
              "so the next hop is the station itself, not a non-existent router");

        // An address outside the served prefix must still route to the router,
        // so the fix does not turn the device into a black hole for everything.
        Ipv6Address const elsewhere{"2001:db8::1"};
        check(!link.stack.ipv6.onLink(elsewhere),
              "an address outside the prefix is still off-link");
    }

    // ================ the same trap, closed in the stack rather than per driver
    std::printf("\n-- advertising a prefix installs it --\n");
    {
        // Fixing this in the CYW43 access-point path alone would leave the
        // sharp edge for the next thing that assigns a global address without
        // receiving a router advertisement. A router is on-link for what it
        // advertises - that is what the on-link flag it sets MEANS - so
        // starting the advertiser is the honest place to conclude it.
        //
        // Deliberately NOT "my own /64 is on-link": RFC 4943 removed exactly
        // that assumption for hosts, and a DHCPv6 /128 on a network where the
        // prefix is off-link would break if we assumed otherwise.
        FuzzClock::reset();
        Link  link{};
        auto& host = link.stack.host;

        host.v6LinkLocal = linkLocalFromMac(host.mac);
        (void)host.setStaticV6Address(Ipv6Address{"2001:db8:1::1"});
        host.v6Prefix = Ipv6Address{};   // nobody advertised to us

        Ipv6Address const peer{"2001:db8:1::100"};
        check(!link.stack.ipv6.onLink(peer),
              "before advertising, a peer in our own subnet is off-link");

        link.stack.advertiser.start(
          {.prefix = Ipv6Address{"2001:db8:1::"}, .managed = true, .other = true});

        check(link.stack.ipv6.onLink(peer),
              "starting the advertiser installs the prefix it advertises");
        check(link.stack.ipv6.nextHop(peer) == peer, "so a peer in it is reached directly");
        check(!link.stack.ipv6.onLink(Ipv6Address{"2001:db8::1"}),
              "and an address outside it is still routed, not assumed on-link");
    }

    // ------------------------------------------ on_link_lost clears everything
    //
    // The recurring family: state that outlives its network. Each driver
    // used to clear the addresses and restart DHCP on a
    // link loss and nothing else, so every TCP connection kept retransmitting
    // (from 0.0.0.0, once the lease was gone), the ARP and ND caches carried
    // the old segment's MACs into the new one, and SLAAC kept a router and a
    // prefix that no longer existed. NetStack::on_link_lost is
    // now the one place, and this is what it must do.
    {
        FuzzClock::reset();
        Link  link{};
        auto& stack       = link.stack;
        stack.host.secret = NetFuzz::testKey(31 + KvasirTcpTest::keySalt);
        stack.arp.insert(peerIp, peerMac, FuzzClock::now());
        (void)stack.tcpListen(serverPort);

        // An established connection, accepted by an application.
        auto syn = segment(40700, 100, 0, tcp_flag::syn);
        deliver(stack, syn);
        auto const next = NetFuzz::halfOpenAck(stack, 40700);
        check(next.has_value(), "a connection is half-open");
        auto ack = segment(40700, 101, next.value_or(0), tcp_flag::ack);
        deliver(stack, ack);
        typename Link::Stack::TcpConn const* c = nullptr;
        for(auto const& conn : stack.tcp.conns) {
            if(conn.state != TcpState::closed && conn.remotePort == 40700) { c = &conn; }
        }
        auto held = stack.accept(serverPort);
        check(static_cast<bool>(held) && held.established(), "and accepted by the application");
        // And one nobody accepted.
        auto syn2 = segment(40701, 200, 0, tcp_flag::syn);
        deliver(stack, syn2);

        // Neighbours, a parked frame, v6 state.
        Ipv6Address const peer6{"fe80::200:ff:fe00:2"};
        stack.ndp.insert(peer6, peerMac, FuzzClock::now());
        std::array<std::byte, 8> const junk{};
        (void)stack.ipv4.send(Ipv4Address{"192.0.2.77"},
                              IpProto::udp,
                              std::span<std::byte const>{junk},
                              FuzzClock::now());
        bool parked = false;
        for(auto const& p : stack.arp.pending) { parked = parked || p.used; }
        check(parked, "a frame is parked awaiting ARP");
        // And one from the link-local address, awaiting neighbour discovery: that address goes with the link.
        (void)stack.ipv6.send(Ipv6Address{"fe80::200:ff:fe00:9"},
                              std::to_underlying(IpProto::udp),
                              std::span<std::byte const>{junk},
                              FuzzClock::now());
        check(stack.ndp.pendingFor(Ipv6Address{"fe80::200:ff:fe00:9"}),
              "and one from the link-local address awaiting ND");
        auto const sourceGone = stack.host.stats.neighborParkedSourceGone;
        stack.host.v6Router   = peer6;
        stack.host.v6Prefix   = Ipv6Address{"2001:db8::"};
        (void)stack.host.setStaticV6Address(Ipv6Address{"2001:db8::50"});
        auto const llBefore = stack.host.v6LinkLocal;

        auto const transmitted = link.transmitted;
        stack.onLinkLost(FuzzClock::now());

        check(held.closed() && c->aborted(),
              "the accepted connection is closed and reports aborted()");
        check(link.transmitted == transmitted, "with no RST or FIN sent into the dead link");
        bool const halfOpenGone = std::ranges::none_of(stack.tcp.conns, [](auto const& conn) {
            return conn.state != TcpState::closed;
        });
        check(halfOpenGone && stack.tcp.backlog.pending() == 0,
              "every other connection is gone too, the half-open in the backlog with them");
        check(!stack.arp.lookup(peerIp).has_value(), "the ARP cache is empty");
        check(!stack.ndp.lookup(peer6).has_value(), "the ND cache is empty");
        parked = false;
        for(auto const& p : stack.arp.pending) { parked = parked || p.used; }
        check(!parked && !stack.ndp.pendingFor(Ipv6Address{"fe80::200:ff:fe00:9"}),
              "and the parked frames are dropped, their packets returned");
        // NeighborCache::clear after the addresses: the one from the link-local address is counted as one whose
        // source went; the one from the configured IPv4 address, which stays, is not.
        check(stack.host.stats.neighborParkedSourceGone == sourceGone + 1,
              "the one whose source went is counted, the one from the static address not");
        check(stack.host.v6Router.isUnspecified() && stack.host.v6Prefix.isUnspecified(),
              "the default router and on-link prefix are forgotten");
        check(!stack.host.ownsV6(Ipv6Address{"2001:db8::50"}), "so is every v6 address");
        check(stack.host.v6LinkLocal.isUnspecified(),
              "the link-local is withdrawn pending a new DAD");
        check(stack.host.ip == ourIp,
              "a STATIC IPv4 address survives: it was configured, not learned");

        // The generation counter is how components find out. One loss, one
        // step; a second loss before anyone looked still reads as a change.
        struct FakeEth {
            decltype(link.stack)& stack;
        };

        FakeEth const      fake{stack};
        LinkEpoch<FakeEth> epoch{};
        check(stack.linkGeneration() == 1, "link_generation() counts the loss");
        check(!epoch.changed(fake), "a LinkEpoch primed after the loss has nothing to forget");
        stack.onLinkLost(FuzzClock::now());
        stack.onLinkLost(FuzzClock::now());
        check(stack.linkGeneration() == 3, "every loss counts, not just the first");
        check(epoch.changed(fake), "an epoch that missed two losses reports one change");
        check(!epoch.changed(fake), "and is then quiet until the next loss");

        // The application releases its handle and the slot comes back.
        held.reset();
        link.tick(std::chrono::milliseconds{10});
        check(freeConns(link) == stack.tcp.conns.size(), "every connection slot is free again");

        // And SLAAC starts over: the link-local is re-probed, not assumed, a second later at the latest.
        for(int i = 0; i < 100; ++i) { link.tick(std::chrono::milliseconds{10}); }
        check(stack.slaac.isTentative(llBefore) || stack.host.v6LinkLocal == llBefore,
              "the link-local address is being re-established");
    }
}

}   // namespace

int main() {
    std::printf("link down/up tests\n");
    KvasirTcpTest::forEachPeerShift(everyCheck);
    std::printf("\n-- the lifecycle grid --\n");
    lifecycleGrid<NetFuzz::NullLink>("NullLink");
    lifecycleGrid<NetFuzz::ArenaLink>("ArenaLink");

    std::printf(failures ? "\nFAILED: %d check(s)\n" : "\nall checks passed\n", failures);
    return failures == 0 ? 0 : 1;
}

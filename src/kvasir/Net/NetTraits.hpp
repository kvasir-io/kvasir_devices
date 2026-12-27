#pragma once
// Compile-time configuration of the software TCP/IP stack.
//
// Knobs that ALLOCATE MEMORY are grouped into small aggregates (TcpSizing,
// PacketSizing, ...) and configured with designated initialisers. Knobs that
// only affect timing or policy stay as loose constants, because they cost
// nothing and grouping them would be noise.
//
//   struct MyTraits : Kvasir::Net::BaseNetTraits {
//       static constexpr TcpSizing    tcp{ .connections = 4, .rxBytes = 16384 };
//       static constexpr PacketSizing packets{ .count = 16 };
//       static constexpr std::chrono::milliseconds tcpKeepaliveIdle{0};   // policy: still flat
//   };
//   struct NetCfg { using Traits = MyTraits; ... };
//
// or start from a profile, which is the same thing with the aggregates already
// filled in for a common shape:
//
//   struct MyTraits : Kvasir::Net::Profile::Streaming {};
//
// Components never see the aggregates. `net_traits_of_t` wraps whatever the
// application supplies in ResolvedTraits, which flattens the groups into the
// individual constants (tcpRxBytes, packetPoolSize, ...) that every component
// reads, and derives the ones that should not be typed by hand.
//
// Two things this buys beyond tidiness:
//
//   * `footprint<Traits>()` reports what a configuration will cost, at compile
//     time, broken down by component. Put it in a static_assert against your
//     budget and log it at boot.
//   * `validateTraits<Traits>()` turns inconsistent combinations into compile
//     errors. Every check in it corresponds to a bug that was once shipped and
//     failed silently.
//
// There is no dynamic allocation anywhere: all buffers are statically sized
// from these constants.

#include "kvasir/Net/AssertMessage.hpp"
#include "kvasir/Net/Durations.hpp"

#include <algorithm>
#include <chrono>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <string_view>
#include <type_traits>

namespace Kvasir::Net {

// ---------------------------------------------------------------------------
// Sizing aggregates - the knobs that cost RAM.
//
// Every field here multiplies into a buffer somewhere. `footprint<T>()` below
// turns them into a byte count, so a configuration can be checked against a
// budget before it is built.
// ---------------------------------------------------------------------------

struct TcpSizing {
    // Over a shared arena with a floor (arenaFloorBlocks) the last free one is kept for the clients of the service class
    // (PortClass) once one of its ports listens: no other client gets it, and no open of the application's own.
    std::size_t connections = 8;
    std::size_t listeners   = 4;

    // Inbound handshakes waiting for their third leg, shared by every
    // listener and kept apart from the connections (TcpBacklog.hpp): a SYN
    // takes one of these, a connection slot only once the handshake is done.
    // When it is full the oldest half-open gives way to the new SYN. Each
    // costs ~88 bytes; size it for the handshakes that arrive together (a
    // browser opens six, `iperf -P n` n), not for a flood.
    std::size_t backlog = 8;

    // Per-connection ring sizes. With a shared arena (`arenaBlocks` below)
    // these become the *maximum* a connection may grow to rather than what it
    // permanently owns.
    std::size_t rxBytes = 4096;
    std::size_t txBytes = 4096;

    // Hybrid receive queue. A segment of at least `rxKeepPacketBytes` is
    // kept in the packet it arrived in rather than copied into the queue -
    // zero copy for bulk transfer. Smaller segments are copied, because a
    // packet slot per tiny payload costs far more memory than the copy saves.
    // Zero disables the hybrid and leaves a plain ring.
    //
    // `rxChunks` bounds how many runs the queue tracks, and so how many
    // packets one connection can hold at once.
    std::size_t rxKeepPacketBytes = 512;
    std::size_t rxChunks          = 4;

    // Out-of-order receive blocks, shared by all connections. A single lost
    // segment on a path with several in flight leaves everything behind it out
    // of order; without somewhere to put it, all of that has to be sent again.
    // Pooled rather than per-connection because only the connections actively
    // transferring need one, and per-connection buffers would dwarf everything
    // else in the stack.
    std::size_t oooBlocks = 8;

    // Shared ring arena. Zero keeps the classic behaviour: every connection
    // owns rxBytes + txBytes for its whole life, so the cost is
    // connections x (rx + tx) whether they are used or not.
    //
    // Non-zero switches the rings to a shared slab of `arenaBlockBytes`
    // blocks that connections take and return as their queues grow and
    // shrink. Twenty idle connections then cost almost nothing, and one bulk
    // transfer can hold far more than an even split would allow. Exhaustion is
    // reported as a smaller advertised window, never as a failure.
    std::size_t arenaBlocks     = 0;
    std::size_t arenaBlockBytes = 512;

    // Guaranteed to each established connection, so one can always make
    // progress even when the arena is otherwise empty. Only meaningful when
    // arenaBlocks != 0.
    std::size_t arenaReservedBlocksPerConn = 1;

    // The same for its receive ring alone, where that is to be guaranteed more: a block smaller than a segment backs
    // a window no peer fills, and an upload that finds only the one it was promised moves one block a probe of its
    // sender's. The blocks of a whole segment let it go on beside connections that hold all the others. Each costs
    // the arena one block a reserving connection: added to `arenaBlocks` as well, what connections can borrow stays.
    std::size_t arenaReservedRxBlocksPerConn = arenaReservedBlocksPerConn;

    // How many connections may hold that reservation AT ONCE.
    //
    // This is what lets the arena be smaller than `connections`. The
    // reservation is per connection and per ring, so twenty connections at one
    // block each is forty blocks - on the shipped wired configuration that was
    // 83 % of the arena, held by connections that are mostly idle, leaving
    // eight blocks for everything actually moving.
    //
    // Capping it bounds the arena at `reserving` pairs of rings' reservations
    // instead of `connections`. A connection beyond the cap - and every
    // `PortClass::service` connection but one, whatever the count - runs
    // unreserved: it takes a first block a ring where one is spare that nobody
    // was promised, and waits where none is. That wait ends when a connection
    // reads, sends or closes - not by itself: connections whose application
    // reads nothing keep what they hold. With a floor (below), one for which
    // there is nothing as it comes is refused (Tcp::arenaTakesOneMore).
    //
    // What is reserved and not taken yet, no ring grows into (with a floor,
    // below): up to `reserving` connections find their blocks however many
    // before them hold all they may (BufferArena::owed). What connections can
    // borrow is the rest, `arenaBlocks` less the floor and less those
    // reservations (ResolvedTraits::tcpArenaPromised): size the arena for that.
    //
    // Zero means "no cap": every connection reserves, which is what a
    // configuration written before this existed gets.
    std::size_t arenaReservingConnections = 0;

    // Blocks no queue may take while it already holds one, so that a queue
    // holding none can always get its first.
    //
    // The reservation above is claimed once, at establishment, and only while
    // the cap allows. A connection that arrives when the slab is empty holds
    // nothing and nothing ever asked again - so one peer that stops reading,
    // whose rings therefore grow to their whole window, could own every block
    // and leave every connection after it unable to queue a single byte. That
    // is not flow control on the greedy connection, it is a stall of all the
    // others: it is what made the device accept a download and source not one
    // byte, and the admin port stop answering at the same time (reproduced
    // with four unread echo connections; see ArenaRing::StarvationFloor).
    //
    // Two blocks is one connection's pair of rings. Zero keeps the old
    // first-come behaviour. Where a block is smaller than a segment, a receive
    // ring holding less than one may take the rest of it from the floor's
    // blocks above those two (ResolvedTraits::tcpArenaRxFirst), and one holding
    // two segments' blocks or more leaves that rest above the floor
    // (ArenaRing::grownFloor).
    std::size_t arenaFloorBlocks = 0;

    // What the link's receive ring takes of segments, all connections together. A link chip keeps what has arrived in
    // a ring of a few full frames until the driver reads it, and drops what does not fit, telling nobody: `rxBytes`
    // offered to each of several connections invites that many rings at once, and what is lost there the peers repair
    // at their retransmission timers (a segment lost five times in a row: seconds). With this set, the connections
    // that receive are offered equal parts of it - whole segments, one at least (Tcp::offeredWindow). Count it in
    // whole frames, as the ring does: ring octets / octets of a full frame there * its payload.
    //
    // Zero: the link keeps no such ring, every connection is offered what its own queue takes.
    std::size_t linkRxBytes = 0;

    // As many connections receive as that ring has frames. On: they take turns, and two frames stay free for a new
    // client's first flight and the first segment after a pause (Tcp::turnsAreTaken). Off: each keeps a frame, so that
    // an answer carries its window with it, and a connection that was silent may find no room before its sender's timer
    // runs again. More receivers than frames take turns always, fewer never, and no effect on a ring of two frames.
    bool linkRxTurnsWhenFull = true;

    // How long the line takes to fill that ring: its octets at the line's rate. A ring of two frames asks for it: read
    // less often than that, it is full before each look, and one frame of it is kept free for those that send now and
    // then (Tcp::noteLook).
    std::chrono::microseconds linkRxFills{};
};

// ---------------------------------------------------------------------------
// Feature aggregate - protocol options that can be compiled out entirely.
//
// Separate from the sizing aggregates on purpose. A sizing knob always costs
// what it says; a feature knob costs nothing at all when it is off, because the
// state it needs is `[[no_unique_address]]`-elided and the code that touches it
// is behind `if constexpr`. Turning one off is not a smaller buffer, it is an
// absent one - which is what makes this the right place to trade capability for
// bytes on a part that has 520 KiB in total.
//
// Every option here is negotiated in the handshake, so switching one off never
// breaks interoperability: it just means the stack does not offer it, and a
// peer that wanted it falls back. The reverse is also true - a peer that does
// not offer an option gets a connection that does not use it, whatever this
// says.
// ---------------------------------------------------------------------------

struct TcpFeatures {
    // RFC 7323 section 2. Costs nothing until the buffers exceed 64 KiB, which
    // is exactly when it starts to matter.
    bool windowScaling = true;

    // RFC 7323 section 3. Twelve bytes on every segment, in both directions,
    // and the effective send MSS drops by the same amount. What it buys is a
    // round-trip sample from *every* acknowledgement instead of one per RTT,
    // and - because TSecr identifies which transmission was acknowledged -
    // sampling that keeps working across a retransmission, where Karn's
    // algorithm otherwise blinds the estimator for the whole of loss recovery.
    bool timestamps = true;

    // RFC 7323 section 5. Rejects segments whose timestamp went backwards,
    // which protects against sequence-space wrap. Only meaningful above roughly
    // 286 Mbit/s (4 GiB inside a 2-minute MSL); below that it is a drop path
    // defending against something the link cannot do. Left on because it is
    // what every peer expects, but it is free to turn off on a slow link.
    bool paws = true;

    // RFC 2018 / RFC 6675. The receiver reports which blocks arrived, so the
    // sender repairs every hole in one round trip instead of one per round
    // trip. The gain is proportional to segments in flight: at an 8 KiB window
    // (about five segments) it saves an RTT or two, at 64 KiB it is the
    // difference between a usable and a useless transfer over a lossy path.
    bool sack = true;

    // Scoreboard entries per connection, 8 bytes each. Four is what fits in a
    // TCP option alongside timestamps plus a little slack; more only helps a
    // path that loses many separate ranges within one window.
    std::size_t sackBlocks = 4;

    // RFC 8985 section 7, the tail loss probe. When the last segments of a flight are lost nothing comes back to
    // say so, and the retransmission timer - tcpRtoMin at least - is all that is left; with two or three
    // segments in flight (a small window) that is every loss, because so few never draw three duplicate
    // acknowledgements. The probe sends the last segment again after about two round trips, without collapsing
    // the window. With it comes that RFC's loss detection by time (section 6, as far as it goes without a send
    // time for every segment): data below what the peer reports holding is taken as lost a reordering window
    // after the report - no three duplicates are waited for, which a short flight never draws - and once
    // reordering was seen, three duplicates alone no longer start a recovery. Fifty-six bytes per connection.
    // Needs `sack` (RFC 8985 section 4), and reads as off without it.
    bool lossProbe = false;

    // Three parts of loss recovery that act on a connection's window (docs/Net/Tcp.md). Each needs `sack` and reads
    // as off without it; with any of them a connection carries TcpRecoveryState.
    //
    // RFC 9937, proportional rate reduction: in a SACK recovery the window comes down over the round trip, in step
    // with what is delivered, instead of falling to ssthresh at once - half a window of silence, then a burst.
    bool proportionalRate = false;
    // RFC 5682 section 3, F-RTO, with the response of RFC 4015: a retransmission timeout that a delay caused, not a
    // loss, is recognised by what is acknowledged after it, and the window it cost is given back.
    bool forwardRto = false;
    // RFC 2883: a segment that arrives twice is reported to the peer. And from the peer's reports (RFC 3708): a
    // recovery all of whose retransmissions arrived twice was none, and the window it cost is given back.
    bool duplicateSack = false;
};

struct PacketSizing {
    // Ordinary slots, sized for one Ethernet frame.
    std::size_t count      = 24;
    std::size_t frameBytes = 1536;

    // Tiny slots, sized for a frame that carries little or nothing.
    //
    // The other end of the same argument that produced `largeSlots`. Most
    // frames this stack handles are nowhere near an MTU: a pure TCP
    // acknowledgement is 54-74 bytes and is the single highest-rate frame on
    // the link during any bulk transfer, and ARP, ICMP, DNS, SNTP and PTP all
    // sit under 128. Serving those from a 1536-byte slot wastes about 1400
    // bytes for as long as the frame is held.
    //
    // Off by default (`tinySlots = 0`) because it only pays where the traffic
    // mix is known. `allocate` picks the smallest class that fits and escalates
    // when a class is empty, so turning it on can only change which slot a
    // packet comes from, never whether it gets one.
    //
    // A caveat that decides whether this is worth enabling at all: it works on
    // the RECEIVE path only for a driver that knows the frame length before it
    // asks for a slot. W5500 does (it reads the length from the chip first);
    // TC6 does not, because a frame arrives in 64-byte chunks and its end is
    // only known from the footer of the last one, so that driver must reserve
    // a full-MTU slot up front. Both drivers benefit on transmit either way.
    std::size_t tinySlots = 0;
    std::size_t tinyBytes = 256;

    // Large slots, sized for a reassembled datagram. These exist because a
    // reassembled datagram is delivered in a pool packet; sizing *every* slot
    // for that case wastes (reassemblyBytes - frameBytes) on each one, which
    // for the old defaults was 32 KiB of a 520 KiB chip.
    std::size_t largeSlots      = 2;
    std::size_t reassemblyBytes = 2560;

    // Datagrams that may be reassembling at the same time, per address family.
    // One is not enough: with a single context a fragment from any other
    // datagram resets the buffer, so two peers fragmenting concurrently destroy
    // each other's traffic (measured at exactly the predicted 50 % on a link
    // that genuinely interleaves). Costs `reassemblyBytes` each, so this is
    // the knob to turn down on a part that never sees fragments.
    std::size_t reassemblyContexts = 4;

    // The largest IP datagram the link will carry. This is a property of the
    // link, not of the buffer: `frameBytes` deliberately carries slack above
    // the standard 1500, and deriving the MTU from it produces datagrams the
    // network quietly drops. (It did: fragmented UDP stopped working, while
    // TCP survived only because MSS negotiation clamped it back down.)
    std::size_t ipMtu = 1500;

    // Bytes reserved in front of a packet's payload for headers written on the
    // way out. Zero means "derive it" - see ResolvedTraits::packetHeadroom.
    std::size_t headroom = 0;
};

struct NeighborSizing {
    std::size_t arpCacheEntries = 8;
    std::size_t ndpCacheEntries = 8;
    // Frames parked while an address is resolved. These are pool packets, not
    // copies, so the cost here is a handful of bytes per entry.
    std::size_t arpPending = 4;
    std::size_t ndpPending = 4;

    // Autoconfigured IPv6 addresses held at once, 56 bytes each.
    //
    // Two is the minimum that is CORRECT rather than merely working: RFC 4862
    // renumbering deliberately overlaps, so the deprecated address from the old
    // prefix and the preferred one from the new prefix exist together until the
    // old one's valid lifetime runs out. One slot means a renumbering cannot be
    // followed without dropping live connections. Three leaves room for a link
    // that carries a second prefix.
    //
    // A device with a static address, or one that only ever speaks IPv4, can
    // take this to 1 - see Profile::Minimal.
    std::size_t slaacAddresses = 3;
};

// What a port is FOR, which is what decides how much memory it gets.
//
// `bulk` moves data: the receive queue has to absorb whatever arrives between
// two poll passes. `service` answers requests: mDNS, PTP, SNTP, DNS, DHCP,
// discovery - one small message at a time, and a queue sized for a burst is
// fifteen slots that are never used.
//
// It is a property of the port, not of the port NUMBER. Nothing infers it.
enum class PortClass : std::uint8_t { bulk, service };

// When a service runs relative to link readiness - declared BY the service
// (`static constexpr auto pump = Pump::always;`) and honoured by
// ServiceGroup. `when_ready` is the default and right for anything that
// talks to the network; `always` is for recovery machinery whose whole job
// is to run while the network is gone (reboot, provisioning fallback, the
// PLCA apply). Defined here beside the other one-line vocabulary types so a
// service can declare it without pulling the group machinery in.
enum class Pump : std::uint8_t { whenReady, always };

// Why a port could not be opened. An empty handle used to be the whole
// answer, and "port in use" (a service that forgot to give it back), "out of
// sockets" (DNS and SNTP briefly holding one each at start-up) and "no
// listener slot" look identical from outside - a port that never answers,
// i.e. a firewall. The reason rides in the empty handle (UdpSocket::failure)
// and on the pool port (TcpConnectionPool::Port::failure).
enum class BindFailure : std::uint8_t {
    none,
    portInUse,    // another socket already holds this port
    noSocket,     // every socket slot, in both classes, is taken
    noListener,   // every TCP listener slot is taken
    notReady,     // the link driver is not up yet; a TCP listener registers once it is
};

[[nodiscard]] constexpr std::string_view describe(BindFailure failure) {
    switch(failure) {
    case BindFailure::none:       return "ok";
    case BindFailure::portInUse:  return "port already bound";
    case BindFailure::noSocket:   return "out of UDP sockets";
    case BindFailure::noListener: return "out of TCP listener slots";
    case BindFailure::notReady:   return "driver not ready";
    }
    return "?";
}

// Why a client (TcpClient, UdpClient) did not get what it asked for. It
// answers ONE question - "was there ever a connection / a ready socket?" -
// and nothing that TcpCloseReason already answers: `connection` says "there
// was one and it ended abnormally", and reason() says how. Before this the
// two enums shared refused / connect_timeout / link_lost and a caller had to
// know which of them to ask.
enum class ClientFailure : std::uint8_t {
    none,
    notResolved,   // the name has no address, cannot be a name, or the resolver gave up
    resolverBusy,   // the lookup could not start: every query the resolver runs at once is running, or it has
                    // no socket - unlike notResolved, worth trying again in a moment
    noSlot,       // every TCP connection the stack has is in use
    noAddress,    // TCP: no address of ours to open from yet (no IPv4 lease, link-local under test)
    noSocket,     // no ephemeral UDP socket could be opened
    linkLost,     // the link went away before anything was established
    connection,   // TCP: established, then ended abnormally - see reason()
};

[[nodiscard]] constexpr std::string_view describe(ClientFailure failure) {
    switch(failure) {
    case ClientFailure::none:         return "ok";
    case ClientFailure::notResolved:  return "name not resolved";
    case ClientFailure::resolverBusy: return "resolver busy";
    case ClientFailure::noSlot:       return "out of TCP connections";
    case ClientFailure::noAddress:    return "no address to connect from";
    case ClientFailure::noSocket:     return "out of UDP sockets";
    case ClientFailure::linkLost:     return "link lost";
    case ClientFailure::connection:   return "connection failed";
    }
    return "?";
}

// Options for a connect/open BY NAME. A struct rather than a trailing bool so
// the call site reads `{.want_v6 = true}` and the two clients cannot drift
// apart again (UdpClient had the flag, TcpClient did not).
struct NameOptions {
    bool wantV6{false};
};

// The two state changes a port has that are worth a log line: it came back
// after being lost, or it just started failing. Reported through a hook
// rather than logged where it happens, so the line is the application's
// (Node supplies one) and the port machinery stays free of the logger - and
// so that a service never has to carry the "say it once, not once per poll"
// logic itself. Shared by UdpPort AND TcpConnectionPool::Port: a TCP
// listener that cannot register fails exactly as silently as an unbound UDP
// port (a full listener table used to be visible only as an unexplained
// connection refused - see the listener-count note in WifiNetTraits).
struct BindEvent {
    enum class Kind : std::uint8_t { recovered, failed };

    // Which kind of port is talking. One reporter serves both, and
    // "port 8080" alone does not say whether a TCP listener or a UDP
    // binding is the one that came back.
    enum class Proto : std::uint8_t { udp, tcp };

    std::uint16_t port{};
    Kind          kind{};
    BindFailure   failure{BindFailure::none};   // set for `failed`
    Proto         proto{Proto::udp};
};

using BindReporter = void (*)(BindEvent const&);

struct UdpSizing {
    // Ports that carry bulk traffic. The queue has to absorb whatever arrives
    // between two poll passes, so its depth is set by the burst, not by the
    // protocol.
    std::size_t sockets     = 8;
    std::size_t rxDatagrams = 16;

    // Service ports: request/response protocols that hold one small message at
    // a time - mDNS, PTP, SNTP, DNS, DHCP, discovery. Sizing THEM for a bulk
    // burst is what this split exists to stop, and it is the same argument
    // PacketSizing already makes for the packet pool: a slot costs 48 bytes,
    // and eight ports at a depth of sixteen that never exceeds two is 5.4 KiB
    // of a 520 KiB part.
    //
    // Zero service sockets means the split is off and every port comes from
    // the bulk pool, which is what an existing configuration gets by default.
    std::size_t serviceSockets   = 0;
    std::size_t serviceDatagrams = 2;
};

struct ServiceSizing {
    std::size_t dnsQueries      = 2;
    std::size_t dnsCacheEntries = 4;
    // The longest reply the resolver takes over UDP, announced to the server in every question (EDNS(0), RFC 6891
    // section 6.2.3). 1232: what fits an IPv6 packet of the minimum MTU, so it arrives unfragmented on any path.
    // 512 or less: nothing is announced, and a server keeps to the classic 512. No buffer of this size exists -
    // a reply is read in the packet it came in.
    std::size_t dnsResponseBytes = 1232;
    // A question whose reply came truncated is asked again over TCP (RFC 7766 section 5: a stub resolver "MUST
    // support TCP"). It takes a connection and a packet of the pool for the second or two the exchange lasts,
    // and the code for it; without it such a lookup ends as `truncated` at once.
    bool dnsOverTcp = true;
    // The mDNS responder asks whether its name is free before it uses it, and takes another when it is not
    // (RFC 6762 section 8: three probes, 250 ms apart). Without it the name is announced at once, as it used
    // to be, and a conflict is a flag for the application.
    bool mdnsProbe = true;
    // Lookups the mDNS querier (Mdns.hpp, MdnsQuerier: `printer.local` to an address, RFC 6762 section 5.1) runs at
    // once, each a slot of about 300 octets (most of it the name). Zero: no querier is built - HostServices holds an
    // empty stand-in, and the image has none of its code.
    std::size_t mdnsQueries     = 0;
    std::size_t txStagingFrames = 16;
    // Frames of that ring TCP's new data leaves free (0: none, new data takes it to the last frame, unless a question
    // of the stack's own waits for one: HostContext::questionWaits): a segment of new
    // data waits in its send queue - not built, not refused - while no more than these are free, and what cannot wait
    // - an acknowledgement, a window update, a retransmission, another layer's frame - still finds room. Where the
    // ring drains slower than TCP fills it (a radio's bus credit: test_sim_ring_radio theRadiosStagingRing), every
    // pass otherwise built a segment the full ring refused (`tcp_segments_refused`, the driver's `tx_drops`), and the
    // acknowledgements behind it waited with it. A datagram of a bulk UDP port leaves them free as well: it is refused
    // (`udp_send_refused`) while no more than these are. Not 0, a connection's plain acknowledgement also takes the
    // place of its older one still in the ring (Tcp::takeOlderAcksPlace).
    std::size_t txStagingReserve = 0;

    // Leases each DHCP server can hold, when one is built at all (an access
    // point, or `Traits::dhcpServerControl`). 16 bytes per lease per family.
    //
    // These were a template parameter defaulting to 8, so the table was sized
    // by the component rather than by the configuration: a device serving a
    // pool of two still allocated eight, and `footprint<T>()` could not see
    // either number. The pool size is a RUNTIME argument to start(), so this is
    // the ceiling it is clamped to.
    std::size_t dhcpLeases = 8;
};

// The base every configuration starts from: sizing in aggregates, timing and
// policy as loose constants.
struct BaseNetTraits {
    static constexpr TcpSizing      tcp{};
    static constexpr TcpFeatures    features{};
    static constexpr PacketSizing   packets{};
    static constexpr NeighborSizing neighbors{};
    static constexpr UdpSizing      udp{};
    static constexpr ServiceSizing  services{};

    // How long a partial reassembly may sit before it is abandoned.
    static constexpr std::chrono::milliseconds ipReassembly{2000};

    // How long a learned ARP entry stays valid.
    static constexpr std::chrono::milliseconds arpEntryTtl{60 * 1000};
    // Retransmit interval and attempt cap for an outstanding ARP request. The interval is also the shortest gap
    // between two requests for one address, however many sends wait on it (NeighborCache::Solicitation):
    // RFC 1122 section 2.3.2.1, "The recommended maximum rate is 1 per second per destination".
    static constexpr std::chrono::milliseconds arpRequestRetry{1000};
    static constexpr std::uint8_t              arpRequestRetries = 4;

    // Neighbour unreachability detection - RFC 4861 section 7.3 for IPv6, and for ARP the "unicast poll" of
    // RFC 1122 section 2.3.2.1 - in the cache both share (NeighborCache.hpp). On: a neighbour in use is not aged
    // out and asked for again by broadcast every arpEntryTtl; it is asked itself, by a unicast probe, when
    // nothing has confirmed it for neighborReachableTime and a frame is sent to it - neighborDelayFirstProbe
    // after that frame, so that an acknowledgement from above (TCP) can make the probe unnecessary - and
    // dropped after neighborMaxProbes probes, a retry interval apart, went unanswered. The values are RFC 4861
    // section 10's REACHABLE_TIME, DELAY_FIRST_PROBE_TIME and MAX_UNICAST_SOLICIT. On by default: RFC 4861
    // section 7.3 is a MUST for IPv6, and without it ARP is no better off - an entry whose hardware address is
    // wrong (a reply corrupted on the wire, a neighbour that moved) holds for its whole TTL however busy, and a
    // right one is asked for again by broadcast every TTL with the frames of that moment parked. Off: every entry
    // lives for its TTL and is then resolved again (a few bytes of RAM less per entry).
    static constexpr bool                      neighborReachability = true;
    static constexpr std::chrono::milliseconds neighborReachableTime{30 * 1000};
    static constexpr std::chrono::milliseconds neighborDelayFirstProbe{5 * 1000};
    static constexpr std::uint8_t              neighborMaxProbes = 3;

    // IPv6 Neighbor Discovery (NDP) - the v6 analogue of the ARP knobs above. ndpRetry is RFC 4861's
    // RetransTimer, and the same per-address gap (section 7.2.2).
    static constexpr std::chrono::milliseconds ndpEntryTtl{60 * 1000};
    static constexpr std::chrono::milliseconds ndpRetry{1000};
    static constexpr std::uint8_t              ndpRetries   = 3;
    static constexpr std::uint8_t              ipv6HopLimit = 64;
    // How long frames may go out with nothing coming in before the stack asks the neighbour it heard from last
    // (ARP and NS, ndpRetries x ndpRetry) and, unanswered, has the driver restart its chip (LinkSilence.hpp). RFC
    // 4861's REACHABLE_TIME (section 10). 0 switches the watch off.
    static constexpr std::chrono::milliseconds linkSilence{30 * 1000};
    // How long the DHCP client may ask for an address with no reply before it says so (DhcpClient::silence): a
    // link driver whose attachment can be made anew then makes it anew - a wireless station joins its network
    // again. Doubled per verdict in a row, to 8 x. 0 switches the watch off.
    static constexpr std::chrono::milliseconds dhcpSilence{30 * 1000};
    // The v4 counterpart, which was hard-coded in Ipv4.hpp while the v6 one
    // above was a knob - the same v4/v6 asymmetry that has produced three bugs
    // in this stack. Lowering it bounds how far a packet from this device can
    // travel, which on a device that should never leave its own segment is a
    // containment measure rather than a tuning one.
    static constexpr std::uint8_t ipv4DefaultTtl = 64;
    // SLAAC Router Solicitation retransmit.
    static constexpr std::chrono::milliseconds slaacRsRetry{4000};
    static constexpr std::uint8_t              slaacRsRetries = 3;

    // Duplicate address detection of IPv6: RFC 4861's RetransTimer - between two probes (dadTransmits), and from the
    // last one until the address is used, listening for a defending NA or a competing probe.
    static constexpr std::chrono::milliseconds dadWait{1000};

    // After another node was found to have our link-local address: IPv6 is off, and the address is tested again this
    // long after - once to twice as long, at random, so that two nodes that found each other do not meet again.
    static constexpr std::chrono::milliseconds dadRetry{30 * 1000};

    // The same for an address a DHCP server leased (RFC 5227), as a whole and at its longest: three ARP probes, one to
    // two sixths of it apart, and the two sixths after the last. 6 s is the RFC's own schedule, drawn up for links
    // that take seconds to forward: the address is there 4 to 6 s after the server's answer, with 1 s after 0.7
    // to 1 s. Hosts with other times on one link do "not cause any problems" (section 2.2).
    static constexpr std::chrono::milliseconds arpProbeTime{1000};

    // RFC 4862 section 5.1 DupAddrDetectTransmits. The default there is 1,
    // which is what this stack has always sent - so this is not a conformance
    // fix, it is the knob that lets a link where one probe can be lost ask for
    // more. Zero disables DAD entirely, which the RFC also permits.
    static constexpr std::uint8_t dadTransmits = 1;

    // Stack metrics (see Counters.hpp). The one policy knob that also frees
    // memory: false swaps every counter for a shared no-op sink, so the
    // increments scattered through the stack generate no code and the counter
    // block costs one byte per host instead of ~180. Nothing else changes -
    // call sites are unguarded either way, and a metrics dump simply reports
    // nothing.
    //
    // Leave it on unless the image is genuinely tight. A device that cannot say
    // why it is behaving badly is a device someone has to reproduce the problem
    // on, and these numbers are the whole difference between "it is slow" and
    // "it retransmitted 141 times in ten seconds".
    static constexpr bool metrics = true;

    // Attribute arena occupancy to port classes (`arena.bulk_peak`,
    // `arena.service_peak`). A DIAGNOSTIC, and off by default because it is
    // not free: the only place a block can be attributed to a class is the
    // connection holding it, so the high-water mark has to be taken by walking
    // every connection on every poll pass. MEASURED at 20.6/15.8 Mbit/s
    // against 21.0/17.0 with it off - about 7 % of download, which is far too
    // much to pay for a number nothing reads in normal operation.
    //
    // Turn it on when sizing the arena, read `arena.service_peak` over the
    // admin port, and turn it off again. `arena.peak` is unaffected either way:
    // that one is maintained inside BufferArena::acquire and costs nothing.
    static constexpr bool tcpArenaClassAccounting = false;

    // Capture, per queued datagram, when the frame carrying it arrived.
    //
    // Exactly one thing reads it: PTP, which needs a timestamp taken on the
    // way in rather than whenever the application happens to drain the queue.
    // Everything else pays 8 bytes in every slot of every UDP receive queue
    // for a field it never looks at - 1.5 KiB on the shipped wired
    // configuration. Off, the field occupies no space at all
    // ([[no_unique_address]]) and `arrival` reads as the timeline's epoch.
    //
    // Leave it on if PTP is in the build. It is the one feature here whose
    // absence is silent: PTP still runs, and its offsets are simply wrong.
    static constexpr bool udpRxTimestamps = true;

    // Deliberate fault injection for testing recovery paths (see
    // FaultInjection.hpp). OFF by default and meant to stay off in anything
    // shipped: the admin port's token is optional and its source bound is an
    // address check, so a device that can be asked to wedge its own SPI bus
    // must not be reachable by strangers.
    // Turning it on costs a handful of bytes and one predictable branch at
    // each injection point; turning it off removes them entirely.
    static constexpr bool faultInjection = false;

    // Let the admin port start and stop the DHCPv4/DHCPv6 servers on whatever
    // link the device is on, rather than only as a consequence of becoming an
    // access point.
    //
    // This exists because those two servers had never run on hardware. They
    // ship only in the AP path, so the only way to exercise them was with a
    // radio, a second board and a station that joins - and in the meantime they
    // accumulated the worst bug history in the stack: a server that had never
    // handed out a lease at all, a v6 pool that wrapped onto the subnet-router
    // anycast address, an unauthenticated RELEASE, and an over-long DUID that
    // burned a lease permanently. Every one of those was found by reading, not
    // by running.
    //
    // OFF by default, and it must stay off in anything deployed - MORE firmly
    // than FaultInjection above. Fault injection breaks the device that was
    // asked to break; a DHCP server started by a stranger on the admin port
    // hands out addresses, routers and DNS servers to every other host on the
    // link.
    static constexpr bool dhcpServerControl = false;

    // The admin port (LineCommandServer.hpp): OFF by default, and a
    // LineCommandServer does not compile without it. A device that answers
    // questions over TCP says so here, and then gives the server its source
    // bound and token at construction (LineCommandConfig): every session from
    // a source outside fe80::/10, 169.254/16 and the configured prefixes is
    // reset unread.
    static constexpr bool adminServer = false;
    // Admin sessions accepted from admitted sources, `count` every second; one
    // over the budget is reset unread (`admin_sessions_rate_limited`). It
    // bounds token guessing as much as a command flood: with one command per
    // session it is the command rate too. A refused source draws nothing from
    // it, so a flood from outside the bound cannot lock the operator out.
    static constexpr Rate<std::chrono::seconds> adminSessionRate{.count = 10};

    // Retransmission timeout. tcpRtoStart is only the *initial* value: once
    // a round trip has been measured the RTO is derived from it (RFC 6298).
    // tcpRtoMin is the least of it, and the least that is added to the
    // smoothed round trip, as Linux adds it (Congestion::rtoFromEstimate): a
    // long path leaves a delayed acknowledgement the same room as a short
    // one. RFC 6298 recommends 1000 ms, which exists to protect the shared
    // Internet from spurious retransmissions; on a local link with a 2 ms
    // round trip it would mean waiting 500x the RTT to recover a lost
    // segment, so the default here is deliberately lower.
    // Raise it towards 1000 ms for devices that talk over the open Internet.
    //
    // 200 ms, matching Linux's TCP_RTO_MIN, and NOT lower. The floor used to be
    // 60 ms, which is below what this device's own send path can stall for: the
    // driver's poll spends a 2 ms budget per chip-servicing pass, a MACRAW frame
    // blocks on SEND_OK, and the application service pass runs between them.
    // Under load - specifically TCP echo, the one test that saturates both
    // directions at once - segments were routinely delayed past 60 ms with
    // nothing lost at all, so the timer fired on data that was merely late. The
    // peer then saw duplicates and dup-ACKed, that triggered fast retransmit,
    // and the retransmits produced more duplicates: a self-sustaining storm
    // with the peer's cwnd pinned at 1.
    //
    // Measured while it was happening: 46 RTOs and 62 fast retransmits in 17
    // seconds, 318 dup ACKs received, and EVERY drop counter in both the driver
    // and the stack reading zero - no ring overflow, no backpressure, no
    // exhausted pool. Nothing was ever lost; the timer was simply faster than
    // the device's own worst-case latency. An RTO floor has to clear that, not
    // merely the round-trip time.
    static constexpr std::chrono::milliseconds tcpRtoStart{1000};
    static constexpr std::chrono::milliseconds tcpRtoMin{200};
    // The ceiling of the backed-off RTO, and of a timestamp round trip that is
    // believed. RFC 6298 section 2.5: "A maximum value MAY be placed on RTO
    // provided it is at least 60 seconds." It was 8 s, which gave up on a
    // path that is merely slow for a minute (seven timeouts in 39 s instead of
    // 123 s, at the six retries of then) and probed a shut window every 8 s for ever.
    // A firmware that wants a shorter one sets it in its traits, with its
    // reason.
    static constexpr std::chrono::milliseconds tcpRtoMax{60 * 1000};
    // Duplicate ACKs that must arrive before the oldest unacknowledged
    // segment is resent without waiting for the timeout (RFC 5681 fast
    // retransmit). Three is the standard value: fewer reacts to reordering,
    // more delays recovery.
    static constexpr std::uint8_t tcpDupAckThreshold = 3;
    // The tail loss probe's timeout (features.lossProbe; RFC 8985 section 7.2): two smoothed round trips - but
    // not under tcpLossProbeMin, the estimate being in milliseconds and a link's round trip often below one -
    // and tcpLossProbeAckDelay more while a single segment is in flight, the time a peer may hold the
    // acknowledgement of a lone segment back ("TLP.max_ack_delay ... is implementation specific"; RFC 1122
    // section 4.2.3.2 allows a peer half a second, most take 40 to 200 ms). Never later than the retransmission
    // timer.
    static constexpr std::chrono::milliseconds tcpLossProbeMin{10};
    static constexpr std::chrono::milliseconds tcpLossProbeAckDelay{200};

    // Delayed acknowledgement (RFC 1122 section 4.2.3.2). 0 disables it.
    //
    // Every in-order segment used to be acknowledged the instant it arrived,
    // which on this part is not free: an ACK is a frame built, a packet taken
    // from the pool, and a burst of SPI transactions to a chip that is already
    // the bottleneck. Holding it briefly lets it either ride along with data we
    // were about to send anyway, or cover two segments instead of one.
    //
    // The specification caps the delay at 500 ms and requires an ACK at least
    // every second full-sized segment. 40 ms is the value Linux and BSD use for
    // the same reason - long enough to coalesce a back-to-back pair, short
    // enough that a sender waiting on the ACK does not notice.
    //
    // What must NEVER be delayed is handled at the call site: out-of-order data
    // (the duplicate ACK is what drives the peer's fast retransmit), a FIN, and
    // every second full-sized segment. Delaying those is the classic way to
    // turn this optimisation into a 200 ms stall.
    static constexpr std::chrono::milliseconds tcpDelayedAck{40};
    // Where the connections share the link's receive ring (TcpSizing::linkRxBytes): how long after its last octets, or
    // after it was opened, a connection still has a part of it. Above a round trip of the paths in use, or a
    // connection's part comes and goes between its flights; and not below tcpDelayedAck: the two bound the round
    // trip's timeout that room offered again counts for (Tcp::offeredAgain; validateTraits refuses it). No upper bound
    // is checked. What sets one is the others' share: a connection that has stopped still takes its part from theirs
    // for all of this, and one that sends a little more often than this never gives its part back - so no longer than
    // the round trips ask for, and shorter than the pauses of connections that only send now and then.
    static constexpr std::chrono::milliseconds tcpReceivingFor{250};
    // R2, RFC 9293 section 3.8.3 (RFC 1122 section 4.2.3.5): a connection is given up at the timeout after its
    // tcpMaxRetries-th retransmission in a row. Eight: data is given up 2^9 - 1 = 511 first timeouts after it left -
    // 102.7 s at a round trip of a millisecond and less (SRTT + tcpRtoMin = 201 ms), "R2 SHOULD correspond to at
    // least 100 seconds" (SHLD-11) - and by tcpUserTimeout (120 s) where the round trip is longer than 34 ms; an
    // unanswered SYN (tcpRtoStart 1 s, tcpRtoMax 60 s) is sent again up to 183 s and given up after 243 s -
    // "retransmission of the segment for at least 3 minutes" (MUST-23), which the user timeout does not cut: it
    // counts only data owed (Tcp::withinUserTimeout). A SYN|ACK in the backlog the same. At six it was 25.4 s and
    // 123 s: a receiver that could not honour the window it had offered - its arena's blocks taken by other rings
    // since - held the data back longer than that under load, and the sender gave up on a peer that was answering
    // every retransmission.
    static constexpr std::uint8_t tcpMaxRetries = 8;
    // 2*MSL: how long an actively closed connection lingers in TIME-WAIT,
    // absorbing the peer's retransmitted FIN and segments of the old
    // incarnation. RFC 9293 section 3.6.1 (MUST-13) asks for 2xMSL with "the
    // MSL ... taken to be 2 minutes" (section 3.4.2) - four minutes. A
    // DELIBERATE DEVIATION: here every TIME-WAIT holds a whole connection slot
    // of a pool of a handful, and a server that closes first (HTTP, the admin
    // port) would run out of slots after a few connections a minute. 10 s
    // covers a retransmitted FIN on any path this device talks to; what it
    // gives up is protection against an old duplicate that lives longer.
    // Two things soften that: a new SYN reopens TIME-WAIT only when it is
    // provably newer (RFC 6191, Tcp::mayReopen), and a RST cannot end it early
    // (RFC 1337).
    static constexpr std::chrono::milliseconds tcpTimeWait{10 * 1000};
    // With no connection free, the one that has lingered longest in TIME-WAIT and that no application holds
    // gives its slot to the new connection (Tcp::alloc; counted, tcp_time_wait_recycled). RFC 9293 section 3.6.1
    // asks for the whole linger (MUST-13), so this is a deviation, taken only where the alternative is to refuse
    // a connection: without it a client that closes first gets `connections / tcpTimeWait` new connections a
    // second, and a server polled faster than that refuses. Its cost: that peer's FIN, sent again, draws a reset.
    // False: the linger is always served out, and a connection that finds no slot is refused.
    static constexpr bool tcpTimeWaitGivesWay = true;
    // How long FIN_WAIT_2 waits for the peer's next segment - its FIN, or more
    // data of a half-close, each of which starts the wait again while a handle
    // holds the connection - before the slot is reclaimed. Linux calls this tcp_fin_timeout and defaults to the same.
    // Without it a peer that acknowledges our FIN and then vanishes owns a
    // connection slot, its arena blocks and its out-of-order blocks for ever.
    static constexpr std::chrono::milliseconds tcpFinWait2{60 * 1000};
    // After timeouts halved a connection's segment size with no word from the
    // path (black-hole detection, the idea of RFC 4821), how long until one
    // full-size segment is tried again: acknowledged, the full size is back;
    // lost, the smaller one stays for another interval. Without it one outage
    // of three timeouts - a radio roam - halved a long connection's segments
    // for good. Linux probes after tcp_probe_interval, 600 s by default.
    // 0 never tries.
    static constexpr std::chrono::milliseconds tcpMssProbeInterval{600 * 1000};
    // Congestion control (RFC 5681). The initial window in segments; RFC 5681
    // section 3.1 allows 4 up to an MSS of 1095 octets, 3 up to 2190 and 2
    // above, RFC 6928 up to 10 (docs/Net/Conformance.md). Larger starts
    // faster on a good path and causes a burst of loss on a bad one, which on
    // a shared radio link is the more common case.
    static constexpr std::uint32_t tcpInitialCwndSegments = 4;
    // DNS stub resolver. Queries in flight at once, and how long each waits.
    // The cache exists mostly to keep a device from asking for the same name
    // every time it reconnects; TTLs are clamped so a broken or hostile server
    // cannot pin an answer indefinitely.
    static constexpr std::uint8_t              dnsRetries = 3;
    static constexpr std::chrono::milliseconds dnsTimeout{2000};
    static constexpr std::uint16_t             dnsServerPort = 53;
    static constexpr std::chrono::seconds      dnsMaxTtl{3600};
    // The cap on a cached NXDOMAIN / NODATA (RFC 2308 section 5: no greater
    // than the positive cap, and tunable). The server's own figure is the
    // smaller of the SOA's TTL and its MINIMUM field (RFC 2308 section 3).
    // Five minutes, not the RFC's one to three hours: a name that comes into
    // existence - a server registering after the device booted - is then used
    // within minutes, and a negative answer only saves a query.
    static constexpr Seconds32 dnsMaxNegativeTtl{300};
    // SNTP. How often to ask the time server; RFC 4330 requires clients not to
    // poll a public server more often than every 15 seconds, and asks for
    // considerably more restraint than that in practice.
    static constexpr std::chrono::milliseconds sntpPoll{64 * 1000};
    // How long an unanswered request is waited for before the exchange is
    // abandoned. This exists to bound the SOCKET, not the measurement: the
    // client holds an ephemeral UDP port only around an exchange, and without a
    // deadline a time server that never answers held one for the life of the
    // device - out of a table of a handful, shared with the resolver. Generous
    // against a WAN server, and far inside the poll interval so a timeout never
    // collides with the next request.
    static constexpr std::chrono::milliseconds sntpTimeout{5 * 1000};
    // How soon to ask again after a query that was NOT answered, doubling on
    // each further miss until it reaches sntpPoll. RFC 4330 section 10's floor
    // is 15 s. This is not the same knob as sntpPoll: a device that has no
    // time yet and just lost one reply from a public pool server - the
    // ordinary case - used to sit clockless for a full poll interval.
    static constexpr std::chrono::milliseconds sntpRetry{15 * 1000};
    // PTP. How often to measure the reverse path, and how long a measurement
    // is believed after the last complete exchange.
    static constexpr std::chrono::milliseconds ptpDelayReqInterval{4000};
    static constexpr std::chrono::milliseconds ptpTimeout{30 * 1000};
    // How often to re-announce every joined multicast group unsolicited
    // (IGMP report + MLD report). A snooping switch or access point forwards
    // a group only to ports that keep confirming membership, and its state
    // can vanish without any signal to us - an AP forgets the station on
    // every re-association, a switch on reboot. The event-driven re-announce
    // on link return covers the cases the driver can SEE; this interval is
    // the safety net for the ones it cannot. Well under the common 260 s
    // snooping timeout, cheap (one small frame per group), and 0 disables.
    static constexpr std::chrono::milliseconds multicastRereport{60 * 1000};
    // Keepalive. A peer that completes a handshake and then goes silent -
    // because it crashed, because the radio dropped, or because it is
    // deliberately holding slots hostage - would otherwise own its connection
    // until the device reboots. After tcpKeepaliveIdle of silence the stack
    // probes; after tcpKeepaliveProbes unanswered probes it gives up and
    // reclaims the slot. Set tcpKeepaliveIdle to 0 ms to disable.
    static constexpr std::chrono::milliseconds tcpKeepaliveIdle{30 * 1000};
    static constexpr std::chrono::milliseconds tcpKeepaliveInterval{5 * 1000};
    static constexpr std::uint8_t              tcpKeepaliveProbes = 4;
    // User timeout (RFC 9293 section 3.8.3, RFC 1122 section 4.2.3.5 R2):
    // how long a connection with data to deliver may go without making
    // PROGRESS - an ACK that advances, new data arriving (while a handle holds
    // the connection), a shut window reopening - before it is aborted. Keepalive cannot cover this: a peer
    // that holds its window at zero and answers every probe is "alive" and
    // held a slot for ever while our send queue sat full; and the persist
    // path deliberately does not count against tcpMaxRetries. Two minutes:
    // longer than any honest stall on this link, far shorter than the
    // device's uptime. 0 disables.
    static constexpr std::chrono::milliseconds tcpUserTimeout{120 * 1000};
    // The answers a connection gives to what a sender off the path can forge: an acknowledgement for a segment
    // that is not acceptable and carries nothing or a SYN (outside the window, or refused by PAWS), and RFC 5961's
    // challenge ACK (a reset in the window, a SYN, an acknowledgement of what was never sent). One each this long a
    // connection - and a handshake in the backlog - as Linux's tcp_invalid_ratelimit (500 ms by default,
    // tcp_ipv4.c); RFC 5961 section 7 asks that the throttle be tunable. Never a budget for the whole stack: what
    // one connection was answered then tells another's sender whether a guess hit (CVE-2016-5696; Tcp's
    // sendChallengeAck). 0: every one answered.
    static constexpr std::chrono::milliseconds tcpOutOfWindowAckInterval{500};
    // Stateless resets - the RST for a segment that matched no connection
    // (RFC 9293 section 3.10.7.1), and the one for an unacceptable ACK in
    // SYN-SENT (section 3.10.7.3). One in, one out, so not an amplifier, but
    // a reply to anything anyone sends with any source address; Linux caps
    // these too (tcp_invalid_ratelimit). High enough that a port scan is
    // still answered honestly at a sane rate. A count of 0 disables the cap.
    static constexpr Rate<std::chrono::seconds> tcpResetRate{.count = 50};
    // ICMP echo replies (RFC 4443 section 2.4(f)). Ping is a
    // one-in-one-out amplifier with an attacker-chosen victim if the source
    // address is spoofed, so the reply rate is capped.
    static constexpr Rate<std::chrono::seconds> icmpReplyRate{.count = 50};
    // ICMP/ICMPv6 ERROR messages - Destination Unreachable and
    // whatever error the stack learns to generate next. Same RFC 4443 section
    // 2.4(f) reasoning, and a budget of its own on purpose: an error is a
    // reply to a datagram the attacker chose, so an attacker who could drain
    // the echo budget by flooding a closed port (or the reverse) would have
    // turned one protection into a denial of service of another. Lower than
    // the echo budget because errors are rarer in legitimate traffic and
    // each one quotes the offending packet. Port Unreachable once drew on
    // no budget at all.
    static constexpr Rate<std::chrono::seconds> icmpErrorRate{.count = 20};
    // Whether an unsolicited neighbour advertisement (a gratuitous ARP reply,
    // or an NDP NA nobody asked for) may *create* a cache entry. RFC 4861
    // section 7.2.5 says it must not: allowing it lets any host on the link
    // flood the cache with entries for addresses that were never in use and
    // evict the ones that were. Existing entries are still refreshed.
    static constexpr bool neighborUnsolicitedMayCreate = false;

    // (Outbound frame staging depth lives in ServiceSizing.)
};

// ---------------------------------------------------------------------------
// ResolvedTraits - flatten the aggregates, derive what should not be typed.
//
// Components read individual constants (tcpRxBytes, packetPoolSize, ...) and
// know nothing about the aggregates. `net_traits_of_t` wraps the application's
// traits in this, so the two views never drift: there is exactly one place a
// value is written and exactly one place it is read from.
// ---------------------------------------------------------------------------

template<typename Traits_>
struct ResolvedTraits : Traits_ {
    // Marks this type as already flattened, so resolving twice is a no-op
    // rather than a second, incompatible type. Applications that derive from
    // an already-resolved traits type (DefaultNetTraits, or a Profile someone
    // resolved) would otherwise get a distinct type from the one the driver
    // instantiates, and every Packet/PacketSink signature would stop matching.
    using resolved_traits_marker = void;

    // ---- link and IP
    static constexpr std::size_t ethMtu                  = Traits_::packets.frameBytes;
    static constexpr std::size_t ipMtu                   = Traits_::packets.ipMtu;
    static constexpr bool        metrics                 = Traits_::metrics;
    static constexpr bool        tcpArenaClassAccounting = Traits_::tcpArenaClassAccounting;
    static constexpr bool        udpRxTimestamps         = Traits_::udpRxTimestamps;
    static constexpr bool        faultInjection          = Traits_::faultInjection;
    static constexpr bool        dhcpServerControl       = Traits_::dhcpServerControl;
    static constexpr std::size_t ipReassemblyBytes       = Traits_::packets.reassemblyBytes;
    static constexpr std::size_t ipReassemblyContexts    = Traits_::packets.reassemblyContexts;

    // ---- packet pool
    static constexpr std::size_t packetPoolSize   = Traits_::packets.count;
    static constexpr std::size_t packetLargeSlots = Traits_::packets.largeSlots;
    static constexpr std::size_t packetTinySlots  = Traits_::packets.tinySlots;
    static constexpr std::size_t packetTinyBytes  = Traits_::packets.tinyBytes;
    // Headroom: enough for the largest header stack we prepend on the way out
    // (Ethernet 14 + IPv6 40 + TCP 20 = 74) plus whatever framing the link
    // driver needs in front of that. Drivers static_assert their own
    // requirement against this; zero in the aggregate means "use the default".
    static constexpr std::size_t derivedHeadroom = 96;
    static constexpr std::size_t packetHeadroom
      = (Traits_::packets.headroom != 0) ? Traits_::packets.headroom : derivedHeadroom;

    // ---- neighbours
    static constexpr std::size_t arpCacheEntries = Traits_::neighbors.arpCacheEntries;
    static constexpr std::size_t arpPending      = Traits_::neighbors.arpPending;
    static constexpr std::size_t ndpCacheEntries = Traits_::neighbors.ndpCacheEntries;
    static constexpr std::size_t ndpPending      = Traits_::neighbors.ndpPending;
    // HostContext sizes its address table from this, so it has to survive the
    // resolve step rather than only exist on the base traits.
    static constexpr std::size_t slaacAddresses = Traits_::neighbors.slaacAddresses;
    static constexpr std::size_t dhcpLeases     = Traits_::services.dhcpLeases;

    // ---- UDP
    static constexpr std::size_t udpSockets          = Traits_::udp.sockets;
    static constexpr std::size_t udpRxDatagrams      = Traits_::udp.rxDatagrams;
    static constexpr std::size_t udpServiceSockets   = Traits_::udp.serviceSockets;
    static constexpr std::size_t udpServiceDatagrams = Traits_::udp.serviceDatagrams;

    // ---- TCP
    static constexpr std::size_t tcpConnections         = Traits_::tcp.connections;
    static constexpr std::size_t tcpListeners           = Traits_::tcp.listeners;
    static constexpr std::size_t tcpBacklog             = Traits_::tcp.backlog;
    static constexpr std::size_t tcpRxBytes             = Traits_::tcp.rxBytes;
    static constexpr std::size_t tcpLinkRxBytes         = Traits_::tcp.linkRxBytes;
    static constexpr bool        tcpLinkRxTurnsWhenFull = Traits_::tcp.linkRxTurnsWhenFull;
    static constexpr std::size_t tcpTxBytes             = Traits_::tcp.txBytes;
    static constexpr std::size_t tcpOooBlocks           = Traits_::tcp.oooBlocks;
    static constexpr std::size_t tcpRxKeepPacketBytes   = Traits_::tcp.rxKeepPacketBytes;
    static constexpr std::size_t tcpRxChunks            = Traits_::tcp.rxChunks;

    static constexpr std::chrono::microseconds tcpLinkRxFills = Traits_::tcp.linkRxFills;

    // The maximum segment we will send: one IP datagram less the IPv4 and TCP
    // headers. Derived from the *link* MTU, not from the buffer size - an MSS
    // above the MTU produces segments that are fragmented or dropped.
    static constexpr std::uint16_t tcpMss
      = static_cast<std::uint16_t>(Traits_::packets.ipMtu - 20 - 20);

    // ---- TCP features (see TcpFeatures)
    //
    // PAWS and the SACK scoreboard are folded through their parent switch here
    // rather than at every use site, so a configuration that sets `paws = true`
    // and `timestamps = false` gets the only sensible reading of that - PAWS
    // has no timestamps to compare - instead of a build error or, worse, a
    // half-enabled path.
    static constexpr bool tcpWindowScaling = Traits_::features.windowScaling;
    static constexpr bool tcpTimestamps    = Traits_::features.timestamps;
    static constexpr bool tcpPaws          = Traits_::features.timestamps && Traits_::features.paws;
    static constexpr bool tcpSack          = Traits_::features.sack;
    static constexpr bool tcpLossProbe     = Traits_::features.sack && Traits_::features.lossProbe;
    static constexpr bool tcpProportionalRate
      = Traits_::features.sack && Traits_::features.proportionalRate;
    static constexpr bool tcpForwardRto = Traits_::features.sack && Traits_::features.forwardRto;
    static constexpr bool tcpDuplicateSack
      = Traits_::features.sack && Traits_::features.duplicateSack;
    // Any of them: the connection carries TcpRecoveryState.
    static constexpr bool tcpRecoveryExtras
      = tcpProportionalRate || tcpForwardRto || tcpDuplicateSack;
    static constexpr std::size_t tcpSackBlocks
      = Traits_::features.sack ? Traits_::features.sackBlocks : 0;

    // Option bytes carried by an ordinary data segment once everything is
    // negotiated: NOP, NOP, timestamp (10). RFC 6691 is explicit that the MSS
    // *option* still advertises MTU minus the fixed 40, and that options are
    // subtracted when deciding how much payload a segment may carry - so this
    // reduces the effective send MSS, not `tcpMss`.
    static constexpr std::size_t tcpDataOptionBytes = tcpTimestamps ? 12U : 0U;

    // ---- shared ring arena (zero blocks = classic per-connection rings)
    static constexpr std::size_t tcpArenaBlocks     = Traits_::tcp.arenaBlocks;
    static constexpr std::size_t tcpArenaBlockBytes = Traits_::tcp.arenaBlockBytes;
    static constexpr std::size_t tcpArenaReserved   = Traits_::tcp.arenaReservedBlocksPerConn;
    static constexpr std::size_t tcpArenaReservedRx = Traits_::tcp.arenaReservedRxBlocksPerConn;
    // Zero in the aggregate means "all of them"; resolve it here so nothing
    // downstream has to know about the sentinel.
    static constexpr std::size_t tcpArenaReservingConnections
      = Traits_::tcp.arenaReservingConnections == 0 ? Traits_::tcp.connections
                                                    : Traits_::tcp.arenaReservingConnections;
    static constexpr std::size_t tcpArenaReservations
      = tcpArenaReservingConnections * (tcpArenaReserved + tcpArenaReservedRx);
    static constexpr std::size_t tcpArenaFloor = Traits_::tcp.arenaFloorBlocks;
    // The blocks the reservations add up to with every place taken; a ring growing past its own leaves those of them
    // nobody holds yet (BufferArena::owed). None without a floor: that is first come, first served.
    static constexpr std::size_t tcpArenaPromised = tcpArenaFloor == 0 ? 0 : tcpArenaReservations;
    static constexpr bool        tcpSharedArena   = Traits_::tcp.arenaBlocks != 0;
    // What a receive ring holding fewer blocks may take from the floor (ArenaRing's FirstBlocks): one full segment,
    // tcpMss rounded up to whole blocks - at most what the ring may hold, its window or the whole slab - as far as the
    // floor's last two blocks stay for rings holding nothing. One where a block holds a segment. One block of 1 KiB
    // backs no segment of 1448 octets: three connections whose application reads nothing grew their rings down to the
    // floor, the upload beside them was left its reservation of one block, and with a window of 1024 octets a round
    // trip it moved 3.99 Mbit/s against 8.34 alone (test_sim_arena_close).
    // Linux guarantees a socket tcp_rmem[0] under memory pressure whatever its use (net/core/sock.c,
    // __sk_mem_raise_allocated). The reservation stays as configured: rounded up as well, eight reserving connections
    // of the 10BASE-T1S sizing took eight blocks more from the pool the send rings grow into, and beside each other
    // eight downloads moved 7.01 Mbit/s against 9.00 and eight echoes 3.32 against 4.42.
    static constexpr std::size_t tcpArenaRxFirst
      = !tcpSharedArena
        ? 1
        : std::min({(std::size_t{tcpMss} + tcpArenaBlockBytes - 1) / tcpArenaBlockBytes,
                    (tcpRxBytes + tcpArenaBlockBytes - 1) / tcpArenaBlockBytes,
                    tcpArenaBlocks});

    // ---- services
    static constexpr std::size_t dnsQueries       = Traits_::services.dnsQueries;
    static constexpr std::size_t dnsCacheEntries  = Traits_::services.dnsCacheEntries;
    static constexpr std::size_t dnsResponseBytes = Traits_::services.dnsResponseBytes;
    static constexpr bool        dnsOverTcp       = Traits_::services.dnsOverTcp;
    static constexpr bool        mdnsProbe        = Traits_::services.mdnsProbe;
    static constexpr std::size_t mdnsQueries      = Traits_::services.mdnsQueries;
    static constexpr std::size_t txStagingFrames  = Traits_::services.txStagingFrames;
    static constexpr std::size_t txStagingReserve = Traits_::services.txStagingReserve;
};

// ---------------------------------------------------------------------------
// Footprint - what a configuration costs, at compile time.
// ---------------------------------------------------------------------------

struct Footprint {
    std::size_t tcpRings{};
    std::size_t tcpState{};
    std::size_t packetPool{};
    std::size_t outOfOrder{};
    std::size_t neighbours{};
    std::size_t slaacAddresses{};
    std::size_t dhcpLeases{};
    std::size_t reassembly{};
    std::size_t udp{};
    std::size_t total{};
};

// Approximate but honest: within a few percent of what the linker reports,
// which is close enough to catch a configuration that will not fit long before
// the link step does.
template<typename Traits_>
[[nodiscard]] consteval Footprint footprint() {
    Footprint bytes{};

    bytes.tcpRings = Traits_::tcpSharedArena
                     ? Traits_::tcpArenaBlocks * Traits_::tcpArenaBlockBytes
                     : Traits_::tcpConnections * (Traits_::tcpRxBytes + Traits_::tcpTxBytes);

    // An arena-backed ring keeps a static array of the block indices it owns -
    // two bytes per block it could hold, which is the window rounded up to a
    // block, but never more blocks than the whole slab has. Small at the usual
    // sizes and easy to forget, but it scales with the window, so a
    // configuration that raises the caps for window scaling should see the
    // cost here rather than discovering it at the link step.
    auto const indexBlocks = [](std::size_t window) -> std::size_t {
        if(!Traits_::tcpSharedArena) { return 0; }
        return std::min((window + Traits_::tcpArenaBlockBytes - 1) / Traits_::tcpArenaBlockBytes,
                        Traits_::tcpArenaBlocks);
    };
    std::size_t const ringIndex
      = 2 * (indexBlocks(Traits_::tcpRxBytes) + indexBlocks(Traits_::tcpTxBytes));

    // Optional per-connection protocol state. Both are elided entirely when the
    // feature is off, which is the point of putting them in Features rather
    // than in a sizing aggregate. The loss probe's is sizeof(TcpLossProbeState)
    // with an 8-byte time point, measured (test_tcp_loss_probe asserts it).
    std::size_t const tsState    = Traits_::tcpTimestamps ? 12U : 0U;
    std::size_t const sackState  = Traits_::tcpSack ? (Traits_::tcpSackBlocks * 8U + 12U) : 0U;
    std::size_t const probeState = Traits_::tcpLossProbe ? 64U : 0U;

    // The listen backlog's half-opens (TcpBacklog.hpp): 88 bytes each, its
    // sizeof with 8-byte time_points - measured, as the 64 below was. A
    // connection: 160 measured before it kept its own address, and the 16
    // octets of that, and 8 for a hold-back of its acknowledgement and since
    // when the peer knows (rxHeldBack, rxHeldBackTold; measured), and 8 for when
    // a segment outside the window was last answered (outOfWindowAckAt; measured).
    bytes.tcpState = Traits_::tcpConnections * (192 + ringIndex + tsState + sackState + probeState)
                   + Traits_::tcpBacklog * 88;

    std::size_t const tinySlot  = Traits_::packetHeadroom + Traits_::packetTinyBytes;
    std::size_t const smallSlot = Traits_::packetHeadroom + Traits_::ethMtu;
    std::size_t const largeSlot = Traits_::packetHeadroom + Traits_::ipReassemblyBytes;
    bytes.packetPool = Traits_::packetTinySlots * tinySlot + Traits_::packetPoolSize * smallSlot
                     + Traits_::packetLargeSlots * largeSlot;

    // Out-of-order segments live in pool packets now; only the bookkeeping
    // is dedicated.
    bytes.outOfOrder = Traits_::tcpOooBlocks * 24;
    // 56 bytes per autoconfigured address (two Ipv6Addresses, two deadlines and
    // the state flags), measured rather than guessed. It was missing entirely:
    // an allocating knob the budget tool cannot see is one that overspends
    // without anyone noticing.
    bytes.slaacAddresses = Traits_::slaacAddresses * 56;
    // Only built when a DHCP server is (an access point, or dhcpServerControl),
    // but sized here so a configuration that WILL build one can see the cost:
    // 16 bytes per lease per family.
    bytes.dhcpLeases = 2 * Traits_::dhcpLeases * 16;
    // ... plus, per parking slot, the record of when an address was last asked for (NeighborCache::Solicitation:
    // a 64-bit time_point and the address, sizeof 16 for IPv4 and 32 for IPv6).
    bytes.neighbours = (Traits_::arpCacheEntries + Traits_::ndpCacheEntries) * 32
                     + (Traits_::arpPending + Traits_::ndpPending) * 32 + Traits_::arpPending * 16
                     + Traits_::ndpPending * 32;
    bytes.reassembly = 2 * Traits_::ipReassemblyContexts * Traits_::ipReassemblyBytes;
    // 48 bytes per queued datagram, 40 fixed - MEASURED with sizeof, not
    // estimated. This line used to say `* 12 + 64`, which under-reported the
    // shipped wired configuration by 6.6 KiB: a queued Datagram is a Packet
    // handle (16) plus a UdpEndpoint (20) plus the arrival timestamp (8) plus
    // padding, not twelve bytes. An estimate whose whole job is to catch a
    // configuration that will not fit has to err high, not low.
    std::size_t const datagramSlot = Traits_::udpRxTimestamps ? 48U : 40U;
    bytes.udp = Traits_::udpSockets * (Traits_::udpRxDatagrams * datagramSlot + 56)
              + Traits_::udpServiceSockets * (Traits_::udpServiceDatagrams * datagramSlot + 56)
              // The dispatch table: one entry per bindable socket, whichever
              // pool it came from.
              + (Traits_::udpSockets + Traits_::udpServiceSockets) * 32;

    bytes.total = bytes.tcpRings + bytes.tcpState + bytes.packetPool + bytes.outOfOrder
                + bytes.neighbours + bytes.slaacAddresses + bytes.dhcpLeases + bytes.reassembly
                + bytes.udp;
    return bytes;
}

// ---------------------------------------------------------------------------
// Validation - every check here corresponds to a bug that shipped once and
// failed silently.
// ---------------------------------------------------------------------------

template<typename T>
constexpr bool validateTraits() {
    static_assert(T::txStagingReserve < T::txStagingFrames,
                  assertMessage("services.txStagingReserve is ",
                                T::txStagingReserve,
                                " of a staging ring of ",
                                T::txStagingFrames,
                                " frames: TCP's new data would never find a frame of it free."));
    static_assert(T::packetLargeSlots > 0 || T::ipReassemblyBytes <= T::ethMtu,
                  assertMessage("Reassembly is enabled (ipReassemblyBytes is ",
                                T::ipReassemblyBytes,
                                ", larger than the ",
                                T::ethMtu,
                                "-byte frame size) but the pool has no large slots to deliver a "
                                "reassembled datagram in - every multi-fragment datagram would be "
                                "silently dropped. Set packets.largeSlots >= 1."));
    // Deliberately NOT `>= tcpMss`. A window below the link MSS is a
    // legitimate trade - Profile::Minimal runs 1 KiB rings against a 1460-byte
    // MSS on purpose, buying footprint with throughput, and the peer simply
    // sends window-sized segments. This check ran only against the defaults
    // for a long time, and comparing against tcpMss would have rejected that
    // profile the day every configuration started being validated. The floor
    // that no configuration can mean is 536, the payload of the 576-byte
    // datagram every IPv4 host must accept (RFC 9293 section 3.7.1): below
    // that even a peer's most conservative default segment cannot fit whole.
    static_assert(
      T::tcpDelayedAck < std::chrono::milliseconds{500},
      assertMessage("tcpDelayedAck is ",
                    T::tcpDelayedAck.count(),
                    " ms: RFC 9293 section 3.8.6.3 (MUST-40) wants an acknowledgement in "
                    "less than 500 ms."));
    static_assert(
      T::tcpReceivingFor >= T::tcpDelayedAck,
      assertMessage("tcpReceivingFor is ",
                    T::tcpReceivingFor.count(),
                    " ms, below tcpDelayedAck's ",
                    T::tcpDelayedAck.count(),
                    ": they are the upper and the lower bound of the time that room offered "
                    "to a connection again counts for."));
    // A connection's and a half-open's retransmissions are counted in eight bits and give up once the count is
    // past tcpMaxRetries: at 255 it never is - the count wraps to 0 - and a dead peer is retried for ever.
    static_assert(
      T::tcpMaxRetries < 255,
      assertMessage("tcpMaxRetries is ",
                    T::tcpMaxRetries,
                    ": the retransmission count is eight bits and can never exceed 255, so "
                    "the connection would never give up. 254 at most."));
    static_assert(T::tcpRxBytes >= 536 || T::tcpSharedArena,
                  assertMessage("tcpRxBytes is ",
                                T::tcpRxBytes,
                                ", below the 536-byte default segment every peer may send: the "
                                "advertised window could never admit one whole and the connection "
                                "crawls at its RTO floor. Raise tcp.rxBytes to at least 536."));
    static_assert(
      T::tcpLinkRxBytes == 0 || T::tcpLinkRxBytes >= 2 * 536,
      assertMessage("tcp.linkRxBytes is ",
                    T::tcpLinkRxBytes,
                    ", less than two default segments: no two connections could have a "
                    "segment under way. Give what the link's receive ring holds, or zero "
                    "where it keeps none."));
    static_assert(
      !T::tcpSharedArena || T::tcpArenaBlocks >= T::tcpArenaReservations,
      assertMessage("The ring arena cannot honour its own per-connection reservation: it "
                    "has ",
                    T::tcpArenaBlocks,
                    " blocks, but ",
                    T::tcpArenaReservingConnections,
                    " reserving connections x (",
                    T::tcpArenaReserved,
                    " to send + ",
                    T::tcpArenaReservedRx,
                    " to receive) needs ",
                    T::tcpArenaReservations,
                    ". Either add blocks, reduce the reservation, or cap "
                    "arenaReservingConnections."));
    static_assert(!T::tcpSharedArena || T::tcpArenaReservingConnections <= T::tcpConnections,
                  assertMessage("More connections are allowed to reserve than exist: ",
                                T::tcpArenaReservingConnections,
                                " reserving, ",
                                T::tcpConnections,
                                " connections."));
    // The floor is blocks held back from queues that already have storage. If
    // it swallowed what the reservations need, an established connection could
    // not claim the block that is supposed to guarantee its progress - the
    // deadlock the reservation exists to prevent, arrived at from the other
    // side.
    static_assert(!T::tcpSharedArena
                    || T::tcpArenaFloor + T::tcpArenaReservations <= T::tcpArenaBlocks,
                  assertMessage("The arena floor leaves too little for the reservations: ",
                                T::tcpArenaFloor,
                                " floor + ",
                                T::tcpArenaReservingConnections,
                                " reserving connections x (",
                                T::tcpArenaReserved,
                                " to send + ",
                                T::tcpArenaReservedRx,
                                " to receive) "
                                "exceeds the ",
                                T::tcpArenaBlocks,
                                " blocks there are."));
    static_assert(T::tcpArenaFloor < 2 || T::tcpConnections >= 2,
                  assertMessage("With an arena floor the last connection is for the service class "
                                "(PortClass), and there is only ",
                                T::tcpConnections,
                                ": nobody else could open one."));
    static_assert(!T::tcpSharedArena || T::tcpArenaBlockBytes >= 64,
                  assertMessage("Arena blocks of ",
                                T::tcpArenaBlockBytes,
                                " bytes spend more on bookkeeping than on data. Use at least 64."));
    static_assert(!T::tcpSack || T::tcpSackBlocks >= 1,
                  "SACK is enabled but the scoreboard has no entries, so no block the peer "
                  "reports could ever be recorded and recovery would silently fall back to "
                  "NewReno. Set features.sackBlocks >= 1 or features.sack = false.");
    // The two above and below stay literals on purpose: the failing value is
    // zero in both cases and the message already says so. A number adds
    // nothing where the only way to fail is to have none.
    static_assert(!T::tcpSack || T::tcpOooBlocks >= 1,
                  "SACK is enabled but there are no out-of-order blocks, so the receiver has "
                  "nothing to report and every SACK option would be empty. Set tcp.oooBlocks "
                  ">= 1 or features.sack = false.");
    static_assert(T::tcpListeners == 0 || T::tcpBacklog >= 1,
                  "There are listeners but no listen backlog: every SYN would be dropped and no "
                  "inbound connection could ever complete. Set tcp.backlog >= 1 (or "
                  "tcp.listeners = 0 for a device that only connects out).");
    static_assert(
      T::tcpMss > T::tcpDataOptionBytes + 63,
      assertMessage("The negotiated MSS of ",
                    T::tcpMss,
                    " barely exceeds the ",
                    T::tcpDataOptionBytes,
                    " bytes of per-segment option overhead: every segment would be mostly "
                    "header. Raise packets.ipMtu or turn off features.timestamps."));
    // A tiny slot has to be able to hold what it is for. Below a minimum
    // Ethernet frame it would serve nothing and every request would escalate,
    // which costs a comparison and saves no memory at all.
    static_assert(
      T::packetTinySlots == 0 || T::packetTinyBytes >= 64,
      assertMessage("PacketSizing::tinyBytes is ",
                    T::packetTinyBytes,
                    ", below a minimum Ethernet frame - no frame would ever fit, so the "
                    "class only wastes the ",
                    T::packetTinySlots * T::packetTinyBytes,
                    " bytes its slots occupy."));

    // And it has to be smaller than the class above it, or it IS the class
    // above it with a different name.
    static_assert(T::packetTinySlots == 0 || T::packetTinyBytes < T::ethMtu,
                  assertMessage("PacketSizing::tinyBytes (",
                                T::packetTinyBytes,
                                ") must be smaller than frameBytes (",
                                T::ethMtu,
                                "), or the tiny class IS the small class under another name."));

    // Deliberately counts small slots ALONE, not small + tiny.
    //
    // A staged frame may be a full MTU, so only a small (or large) slot can
    // hold one; tiny slots cannot absorb transmit staging and must not be
    // allowed to paper over a pool that is too small for it. Keeping them out
    // of this bound is also what makes them a useful reserve - staging can
    // never consume the class the receive path relies on for acknowledgements.
    static_assert(T::packetPoolSize >= T::txStagingFrames + 2,
                  assertMessage("The TX staging ring holds ",
                                T::txStagingFrames,
                                " frames but the pool has only ",
                                T::packetPoolSize,
                                " slots, so a full staging ring starves the receive path. The pool "
                                "needs at least ",
                                T::txStagingFrames + 2,
                                "."));
    static_assert(
      T::packetHeadroom >= 14 + 40 + 20,
      assertMessage("packetHeadroom is ",
                    T::packetHeadroom,
                    " bytes, too small for the 74 an Ethernet + IPv6 + TCP header needs."));
    // Of either pool: the clients ask for service sockets, and a port of one class gets a socket of the other when its
    // own has none (NetStack::udpBind).
    static_assert(
      T::udpSockets + T::udpServiceSockets >= 2,
      assertMessage(
        "At least two UDP sockets (udp.sockets + udp.serviceSockets) are needed for the "
        "DHCP clients alone; this configuration has ",
        T::udpSockets + T::udpServiceSockets,
        "."));
    static_assert(T::ipMtu + 14 <= T::ethMtu,
                  assertMessage("The link MTU does not fit in a frame buffer: ",
                                T::ipMtu,
                                " + 14 bytes of Ethernet header is ",
                                T::ipMtu + 14,
                                ", larger than the ",
                                T::ethMtu,
                                "-byte frame. Every full-size datagram would overrun its packet."));
    static_assert(
      T::ethMtu >= 590,
      assertMessage("A frame size of ",
                    T::ethMtu,
                    " cannot carry the 576 bytes every IPv4 host must accept (576 + 14 = "
                    "590)."));
    // RFC 2308 section 5: the limit on a cached negative answer "should not be greater than that applied to positive
    // answers".
    static_assert(T::dnsMaxNegativeTtl <= T::dnsMaxTtl,
                  "dnsMaxNegativeTtl is longer than dnsMaxTtl: a name could be remembered as "
                  "missing for longer than an address is remembered at all (RFC 2308 section 5).");
    return true;
}

// The receive window and a link chip's receive ring (W5500Raw and Ch390Raw assert it of their traits). What the window
// lets the peers have under way waits in the chip's ring until the driver has read it, and what does not fit the chip
// drops, telling nobody: only TCP's reassembly behind it sees the hole, and the peer repairs it at its retransmission
// timer. Counted in frames, as the ring keeps them: each full-size, carrying the smallest full segment (IPv6, with the
// timestamp option where that is on), `recordBytes` more of ring each (the chip's length or header and check
// sequence). Shared (TcpSizing::linkRxBytes): a connection's part is whole segments, one at least (Tcp::partAmong),
// rounded up to the window field's unit; else one connection's window, its last segment a part one.
template<typename T>
[[nodiscard]] consteval std::size_t tcpWindowFrames() {
    std::size_t const segment = T::ipMtu - 40 - 20 - (T::tcpTimestamps ? 12U : 0U);
    if constexpr(T::tcpLinkRxBytes != 0) {
        std::size_t const part = std::max<std::size_t>(1, T::tcpLinkRxBytes / segment) * segment;
        // The window field's unit (RFC 7323 section 2.2; TcpOptions::ourWscale): the part rounded up to it.
        std::size_t unit = 1;
        for(std::size_t want = T::tcpRxBytes; want > 0xffffU && unit < (std::size_t{1} << 14U);
            want >>= 1U)
        {
            unit <<= 1U;
        }
        std::size_t const offered = (part + unit - 1) / unit * unit;
        return (offered + segment - 1) / segment;
    } else {
        return (T::tcpRxBytes + segment - 1) / segment;
    }
}

// The full frames a receive ring of `ringBytes` keeps, each `recordBytes` more there than the frame itself.
template<typename T>
[[nodiscard]] consteval std::size_t ringFrames(std::size_t ringBytes,
                                               std::size_t recordBytes) {
    return ringBytes / (14 + T::ipMtu + recordBytes);
}

// ---------------------------------------------------------------------------
// Profiles - the aggregates pre-filled for shapes that keep recurring.
// Derive from one and override whatever differs.
// ---------------------------------------------------------------------------

namespace Profile {

    // One connection, smallest workable rings. For a device that reports to a
    // single collector and nothing else.
    //
    // Every optional protocol feature is off. At a 1 KiB window there is under
    // one segment in flight, so SACK has no hole to repair and window scaling
    // no window to scale; timestamps would spend 12 bytes of every segment to
    // improve an RTO that a single-segment flight barely uses. This is the
    // configuration where the feature switches earn their keep.
    struct Minimal : BaseNetTraits {
        static constexpr TcpSizing tcp{.connections = 2,
                                       .listeners   = 1,
                                       .rxBytes     = 1024,
                                       .txBytes     = 1024,
                                       .oooBlocks   = 2};
        // One autoconfigured address. A part this size is on a fixed link with
        // a fixed prefix; it will never be renumbered, and the second slot only
        // earns its 56 bytes during the overlap a renumbering creates.
        static constexpr NeighborSizing neighbors{.arpCacheEntries = 4,
                                                  .ndpCacheEntries = 4,
                                                  .arpPending      = 2,
                                                  .ndpPending      = 2,
                                                  .slaacAddresses  = 1};
        static constexpr TcpFeatures    features{.windowScaling = false,
                                                 .timestamps    = false,
                                                 .paws          = false,
                                                 .sack          = false};
        static constexpr PacketSizing   packets{.count = 8, .largeSlots = 1};
        static constexpr UdpSizing      udp{.sockets = 4, .rxDatagrams = 4};
        // No DHCP server on a part this size, so it should not carry the
        // tables for one. Zero is honest rather than clever: if such a device
        // ever did start a server, start() clamps its pool to this and it would
        // hand out nothing - which is the visible failure, not a silent one.
        static constexpr ServiceSizing services{.dnsQueries      = 1,
                                                .dnsCacheEntries = 2,
                                                .txStagingFrames = 4,
                                                .dhcpLeases      = 0};
    };

    // UDP telemetry with occasional TCP for configuration.
    //
    // The TCP here carries configuration, not bulk: a couple of segments at a
    // time, where loss recovery is dominated by the RTO rather than by how
    // cleverly holes are repaired. Timestamps stay on because a good RTO is
    // what those short exchanges actually depend on; SACK and scaling do not
    // pay for themselves at a 2 KiB window.
    struct Sensor : BaseNetTraits {
        // Two: enough to follow a renumbering without dropping the telemetry
        // connection, which is the one thing this profile must not do.
        static constexpr NeighborSizing neighbors{.slaacAddresses = 2};
        // A sensor is a client on somebody else's network, never the server.
        // Eight frames of transmit staging, not the default sixteen: telemetry
        // sends a datagram at a time, and validateTraits wants the pool two
        // slots above the staging ring - 16 against 16 failed it.
        static constexpr ServiceSizing services{.txStagingFrames = 8, .dhcpLeases = 0};
        static constexpr TcpSizing     tcp{.connections = 2,
                                           .rxBytes     = 2048,
                                           .txBytes     = 2048,
                                           .oooBlocks   = 2};
        static constexpr TcpFeatures   features{.windowScaling = false,
                                                .timestamps    = true,
                                                .paws          = false,
                                                .sack          = false};
        static constexpr PacketSizing  packets{.count = 16, .largeSlots = 1};
        static constexpr UdpSizing     udp{.sockets = 6, .rxDatagrams = 16};
    };

    // Many short-lived connections: a shared arena is the whole point here,
    // because most of them are idle most of the time.
    struct Server : BaseNetTraits {
        static constexpr TcpSizing    tcp{.connections     = 20,
                                          .listeners       = 4,
                                          .rxBytes         = 8192,
                                          .txBytes         = 8192,
                                          .oooBlocks       = 8,
                                          .arenaBlocks     = 192,
                                          .arenaBlockBytes = 512};
        static constexpr PacketSizing packets{.count = 32, .largeSlots = 2};
        static constexpr UdpSizing    udp{.sockets = 12, .rxDatagrams = 16};
    };

    // A few connections moving real data: large windows, shared so one
    // transfer can use what the others are not.
    struct Streaming : BaseNetTraits {
        static constexpr TcpSizing    tcp{.connections     = 6,
                                          .rxBytes         = 32768,
                                          .txBytes         = 32768,
                                          .oooBlocks       = 16,
                                          .arenaBlocks     = 224,
                                          .arenaBlockBytes = 1024};
        static constexpr PacketSizing packets{.count = 32, .largeSlots = 2};
    };

}   // namespace Profile

// The defaults, resolved - what a component sees when nobody configures
// anything. Applications derive from BaseNetTraits or a Profile, not from
// this.
using DefaultNetTraits = ResolvedTraits<BaseNetTraits>;

// ---------------------------------------------------------------------------
// Contracts
//
// Stated as concepts rather than as comments: a traits type missing a knob, or
// a clock that does not model the steady-clock interface, is reported at the
// point of use instead of as a deep instantiation error.
// ---------------------------------------------------------------------------

template<typename Clock>
concept ClockLike = requires {
    typename Clock::time_point;
    { Clock::now() } -> std::same_as<typename Clock::time_point>;
} && requires(typename Clock::time_point instant) {
    { instant + std::chrono::milliseconds{1} } -> std::convertible_to<typename Clock::time_point>;
    { instant < instant } -> std::convertible_to<bool>;
};

// Exhaustive on purpose: every `Traits::X` a component reads appears here,
// because the concept only does its stated job - a missing knob reported at
// the point of use - for the constants it actually requires. It used to list
// about half of what the stack reads, and a traits type missing one of the
// rest sailed through the concept and failed as the deep instantiation error
// the concept exists to prevent. A new Traits read in a component gets a line
// here too. This rejects nothing that resolves: ResolvedTraits defines every
// flattened constant below and inherits every loose one from the
// application's BaseNetTraits-derived aggregate type.
template<typename T>
concept NetTraitsLike = requires {
    { T::ethMtu } -> std::convertible_to<std::size_t>;
    { T::ipMtu } -> std::convertible_to<std::size_t>;
    { T::metrics } -> std::convertible_to<bool>;
    { T::tcpArenaClassAccounting } -> std::convertible_to<bool>;
    { T::udpRxTimestamps } -> std::convertible_to<bool>;
    { T::faultInjection } -> std::convertible_to<bool>;
    { T::dhcpServerControl } -> std::convertible_to<bool>;
    { T::ipReassemblyBytes } -> std::convertible_to<std::size_t>;
    { T::ipReassemblyContexts } -> std::convertible_to<std::size_t>;
    { T::ipReassembly } -> std::convertible_to<std::chrono::milliseconds>;
    { T::arpCacheEntries } -> std::convertible_to<std::size_t>;
    { T::arpPending } -> std::convertible_to<std::size_t>;
    { T::arpEntryTtl } -> std::convertible_to<std::chrono::milliseconds>;
    { T::neighborReachability } -> std::convertible_to<bool>;
    { T::neighborReachableTime } -> std::convertible_to<std::chrono::milliseconds>;
    { T::neighborDelayFirstProbe } -> std::convertible_to<std::chrono::milliseconds>;
    { T::neighborMaxProbes } -> std::convertible_to<std::uint8_t>;
    { T::arpRequestRetry } -> std::convertible_to<std::chrono::milliseconds>;
    { T::arpRequestRetries } -> std::convertible_to<std::uint8_t>;
    { T::ndpCacheEntries } -> std::convertible_to<std::size_t>;
    { T::ndpPending } -> std::convertible_to<std::size_t>;
    { T::ndpEntryTtl } -> std::convertible_to<std::chrono::milliseconds>;
    { T::ndpRetry } -> std::convertible_to<std::chrono::milliseconds>;
    { T::ndpRetries } -> std::convertible_to<std::uint8_t>;
    { T::linkSilence } -> std::convertible_to<std::chrono::milliseconds>;
    { T::dhcpSilence } -> std::convertible_to<std::chrono::milliseconds>;
    { T::slaacAddresses } -> std::convertible_to<std::size_t>;
    { T::slaacRsRetry } -> std::convertible_to<std::chrono::milliseconds>;
    { T::slaacRsRetries } -> std::convertible_to<std::uint8_t>;
    { T::dadWait } -> std::convertible_to<std::chrono::milliseconds>;
    { T::dadRetry } -> std::convertible_to<std::chrono::milliseconds>;
    { T::arpProbeTime } -> std::convertible_to<std::chrono::milliseconds>;
    { T::dhcpLeases } -> std::convertible_to<std::size_t>;
    { T::ipv4DefaultTtl } -> std::convertible_to<std::uint8_t>;
    { T::dadTransmits } -> std::convertible_to<std::uint8_t>;
    { T::ipv6HopLimit } -> std::convertible_to<std::uint8_t>;
    { T::packetPoolSize } -> std::convertible_to<std::size_t>;
    { T::packetLargeSlots } -> std::convertible_to<std::size_t>;
    { T::packetTinySlots } -> std::convertible_to<std::size_t>;
    { T::packetTinyBytes } -> std::convertible_to<std::size_t>;
    { T::packetHeadroom } -> std::convertible_to<std::size_t>;
    { T::udpSockets } -> std::convertible_to<std::size_t>;
    { T::udpServiceSockets } -> std::convertible_to<std::size_t>;
    { T::udpServiceDatagrams } -> std::convertible_to<std::size_t>;
    { T::udpRxDatagrams } -> std::convertible_to<std::size_t>;
    { T::tcpConnections } -> std::convertible_to<std::size_t>;
    { T::tcpListeners } -> std::convertible_to<std::size_t>;
    { T::tcpBacklog } -> std::convertible_to<std::size_t>;
    { T::tcpRxBytes } -> std::convertible_to<std::size_t>;
    { T::tcpLinkRxBytes } -> std::convertible_to<std::size_t>;
    { T::tcpLinkRxTurnsWhenFull } -> std::convertible_to<bool>;
    { T::tcpLinkRxFills } -> std::convertible_to<std::chrono::microseconds>;
    { T::tcpTxBytes } -> std::convertible_to<std::size_t>;
    { T::tcpRxKeepPacketBytes } -> std::convertible_to<std::size_t>;
    { T::tcpRxChunks } -> std::convertible_to<std::size_t>;
    { T::tcpSharedArena } -> std::convertible_to<bool>;
    { T::tcpArenaBlocks } -> std::convertible_to<std::size_t>;
    { T::tcpArenaBlockBytes } -> std::convertible_to<std::size_t>;
    { T::tcpArenaReserved } -> std::convertible_to<std::size_t>;
    { T::tcpArenaReservedRx } -> std::convertible_to<std::size_t>;
    { T::tcpArenaReservingConnections } -> std::convertible_to<std::size_t>;
    { T::tcpArenaFloor } -> std::convertible_to<std::size_t>;
    { T::tcpArenaPromised } -> std::convertible_to<std::size_t>;
    { T::tcpMss } -> std::convertible_to<std::uint16_t>;
    { T::tcpRtoStart } -> std::convertible_to<std::chrono::milliseconds>;
    { T::tcpRtoMin } -> std::convertible_to<std::chrono::milliseconds>;
    { T::tcpRtoMax } -> std::convertible_to<std::chrono::milliseconds>;
    { T::tcpMaxRetries } -> std::convertible_to<std::uint8_t>;
    { T::tcpTimeWait } -> std::convertible_to<std::chrono::milliseconds>;
    { T::tcpTimeWaitGivesWay } -> std::convertible_to<bool>;
    { T::tcpFinWait2 } -> std::convertible_to<std::chrono::milliseconds>;
    { T::tcpMssProbeInterval } -> std::convertible_to<std::chrono::milliseconds>;
    { T::tcpDupAckThreshold } -> std::convertible_to<std::uint8_t>;
    { T::tcpLossProbeMin } -> std::convertible_to<std::chrono::milliseconds>;
    { T::tcpLossProbeAckDelay } -> std::convertible_to<std::chrono::milliseconds>;
    { T::tcpDelayedAck } -> std::convertible_to<std::chrono::milliseconds>;
    { T::tcpReceivingFor } -> std::convertible_to<std::chrono::milliseconds>;
    { T::tcpOutOfWindowAckInterval } -> std::convertible_to<std::chrono::milliseconds>;
    { T::tcpResetRate } -> std::convertible_to<Rate<std::chrono::seconds>>;
    { T::dnsQueries } -> std::convertible_to<std::size_t>;
    { T::dnsCacheEntries } -> std::convertible_to<std::size_t>;
    { T::dnsResponseBytes } -> std::convertible_to<std::size_t>;
    { T::dnsOverTcp } -> std::convertible_to<bool>;
    { T::mdnsProbe } -> std::convertible_to<bool>;
    { T::mdnsQueries } -> std::convertible_to<std::size_t>;
    { T::dnsRetries } -> std::convertible_to<std::uint8_t>;
    { T::dnsTimeout } -> std::convertible_to<std::chrono::milliseconds>;
    { T::dnsServerPort } -> std::convertible_to<std::uint16_t>;
    { T::dnsMaxTtl } -> std::convertible_to<std::chrono::seconds>;
    { T::dnsMaxNegativeTtl } -> std::convertible_to<Seconds32>;
    { T::adminServer } -> std::convertible_to<bool>;
    { T::adminSessionRate } -> std::convertible_to<Rate<std::chrono::seconds>>;
    { T::sntpPoll } -> std::convertible_to<std::chrono::milliseconds>;
    { T::sntpTimeout } -> std::convertible_to<std::chrono::milliseconds>;
    { T::sntpRetry } -> std::convertible_to<std::chrono::milliseconds>;
    { T::ptpDelayReqInterval } -> std::convertible_to<std::chrono::milliseconds>;
    { T::ptpTimeout } -> std::convertible_to<std::chrono::milliseconds>;
    { T::multicastRereport } -> std::convertible_to<std::chrono::milliseconds>;
    { T::tcpInitialCwndSegments } -> std::convertible_to<std::uint32_t>;
    { T::tcpOooBlocks } -> std::convertible_to<std::size_t>;
    { T::tcpKeepaliveIdle } -> std::convertible_to<std::chrono::milliseconds>;
    { T::tcpKeepaliveInterval } -> std::convertible_to<std::chrono::milliseconds>;
    { T::tcpKeepaliveProbes } -> std::convertible_to<std::uint8_t>;
    { T::tcpUserTimeout } -> std::convertible_to<std::chrono::milliseconds>;
    { T::icmpReplyRate } -> std::convertible_to<Rate<std::chrono::seconds>>;
    { T::icmpErrorRate } -> std::convertible_to<Rate<std::chrono::seconds>>;
    { T::neighborUnsolicitedMayCreate } -> std::convertible_to<bool>;
    { T::txStagingFrames } -> std::convertible_to<std::size_t>;
    { T::txStagingReserve } -> std::convertible_to<std::size_t>;
    { T::tcpWindowScaling } -> std::convertible_to<bool>;
    { T::tcpTimestamps } -> std::convertible_to<bool>;
    { T::tcpPaws } -> std::convertible_to<bool>;
    { T::tcpSack } -> std::convertible_to<bool>;
    { T::tcpLossProbe } -> std::convertible_to<bool>;
    { T::tcpSackBlocks } -> std::convertible_to<std::size_t>;
    { T::tcpDataOptionBytes } -> std::convertible_to<std::size_t>;
};

static_assert(NetTraitsLike<DefaultNetTraits>);
static_assert(validateTraits<DefaultNetTraits>());
// The presets are API (docs/Net/BufferPlan.md) that no build here uses, so they are
// checked here or nowhere: Sensor once failed this unnoticed.
static_assert(validateTraits<ResolvedTraits<Profile::Minimal>>());
static_assert(validateTraits<ResolvedTraits<Profile::Sensor>>());
static_assert(validateTraits<ResolvedTraits<Profile::Server>>());
static_assert(validateTraits<ResolvedTraits<Profile::Streaming>>());

// The traits a Config asks for, or the defaults when it names none - resolved
// either way, so components always see flattened, derived constants and the
// application always writes aggregates.
namespace Detail {
    // Validated on whichever type is actually handed out, not only on the
    // defaults above: a Config that brings its own traits is exactly the case
    // the sizing rules exist for, and it used to bypass them entirely.
    // A traits struct may cap its own cost: declare
    //   static constexpr std::size_t ramBudget = 128 * 1024;
    // and a configuration that grows past it becomes a BUILD error naming the
    // number, instead of a boot-log line one flash too late. footprint() is
    // the same arithmetic Node logs at boot, so the two cannot disagree.
    template<typename Resolved>
    consteval bool withinRamBudget() {
        if constexpr(requires { Resolved::ramBudget; }) {
            static_assert(footprint<Resolved>().total <= Resolved::ramBudget,
                          "net traits: footprint<Traits>().total exceeds Traits::ramBudget - "
                          "the buffers grew past the ceiling this traits struct set for itself");
        }
        return true;
    }

    template<typename Config>
    consteval auto pickNetTraits() {
        if constexpr(requires { typename Config::Traits::resolved_traits_marker; }) {
            static_assert(validateTraits<typename Config::Traits>());
            static_assert(withinRamBudget<typename Config::Traits>());
            return std::type_identity<typename Config::Traits>{};
        } else if constexpr(requires { typename Config::Traits; }) {
            static_assert(validateTraits<ResolvedTraits<typename Config::Traits>>());
            static_assert(withinRamBudget<ResolvedTraits<typename Config::Traits>>());
            return std::type_identity<ResolvedTraits<typename Config::Traits>>{};
        } else {
            return std::type_identity<DefaultNetTraits>{};
        }
    }
}   // namespace Detail

template<typename Config>
using net_traits_of_t = typename decltype(Detail::pickNetTraits<Config>())::type;

}   // namespace Kvasir::Net

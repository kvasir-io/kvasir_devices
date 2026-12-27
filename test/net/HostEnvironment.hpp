#pragma once
// Host-side scaffolding that lets the stack run in a fuzzer.
//
// The stack is written against a ClockLike and a link driver. On the host we
// supply the smallest possible versions of both:
//
//   FuzzClock  - a manually advanced clock. Real time would make every run
//                irreproducible, which is fatal for a fuzzer: the same input
//                must always take the same path. The fuzz target advances it
//                explicitly so timeouts and retransmissions are reachable
//                *and* deterministic.
//   NullLink   - a driver that owns the packet pool and swallows every frame
//                the stack tries to transmit, counting them so a target can
//                assert that a hostile input did not trigger an unbounded
//                send loop.
//
// Together they give a fully functional NetStack with no hardware, no OS
// sockets and no privileges.

#include "ReactionCheck.hpp"
#include "TestKey.hpp"
#include "WireCheck.hpp"
#include "kvasir/Net/Address.hpp"
#include "kvasir/Net/Checksum.hpp"
#include "kvasir/Net/Endian.hpp"
#include "kvasir/Net/IpAddr.hpp"
#include "kvasir/Net/NetStack.hpp"
#include "kvasir/Net/Tick.hpp"

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <optional>
#include <span>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

namespace NetFuzz {

// The address literals the configurations below are written in.
using Kvasir::Net::operator""_gateway;
using Kvasir::Net::operator""_ip;
using Kvasir::Net::operator""_mac;
using Kvasir::Net::operator""_subnet_mask;

// Deterministic clock: time only moves when a target says so.
struct FuzzClock {
    using duration   = std::chrono::milliseconds;
    using time_point = std::chrono::time_point<FuzzClock, duration>;

    static inline time_point current{};

    static time_point now() { return current; }

    static void advance(std::chrono::milliseconds by) { current += by; }

    static void reset() { current = time_point{}; }
};

// The pass argument every pumped component takes, built from the fuzz clock
// exactly as Node::poll() builds it from the real one - which is the whole
// argument for components taking a Tick rather than a bare `now` (Tick.hpp).
template<typename Clock = FuzzClock>
[[nodiscard]] Kvasir::Net::Tick<Clock> tick(bool ready       = true,
                                            bool linkChanged = false) {
    return {.now = Clock::now(), .ready = ready, .linkChanged = linkChanged};
}

// Every frame a test link is handed is judged by WireCheck (WireCheck.hpp): whatever the test or the fuzz input was
// about, what the stack put on the wire has to be a frame the RFCs let a host send. A broken rule ends the process
// with the rule and the frame - a unit test fails on it, a fuzz target reports the input.
#ifdef NET_WIRECHECK_SURVEY
inline int wireCheckFindings = 0;
#endif

inline void requireWellFormed(std::span<std::byte const>     frame,
                              Kvasir::Net::MacAddress const& sender) {
    WireCheck::Mac ours{};
    for(std::size_t i = 0; i < ours.size(); ++i) {
        ours[i] = std::to_integer<std::uint8_t>(sender.octets[i]);
    }
    auto const rule = WireCheck::broken(frame, ours);
    if(!rule) { return; }
    std::fprintf(stderr,
                 "WireCheck: %.*s\n  the frame (%zu bytes):",
                 static_cast<int>(rule->size()),
                 rule->data(),
                 frame.size());
    for(auto const octet : frame) {
        std::fprintf(stderr, " %02x", std::to_integer<unsigned>(octet));
    }
    std::fputc('\n', stderr);
#ifdef NET_WIRECHECK_SURVEY
    ++wireCheckFindings;
#else
    std::abort();
#endif
}

// One frame in, one outcome. Every frame the stack counts as received moves exactly one of its outcome counters
// (Counters.hpp, outcomes()): a drop with its reason, or the protocol that took it. A frame that moves none was
// dropped somewhere that says nothing - the failure that looks like a peer sending nothing at all - and one that
// moves two was counted twice. Every test link feeds its frames through here.
template<typename Stack>
void receiveAccounted(Stack&                            stack,
                      std::span<std::byte>              frame,
                      typename Stack::Clock::time_point now) {
    // The frame as it came: the stack rewrites in place.
    std::vector<std::byte> const asReceived{frame.begin(), frame.end()};
    auto const                   stats = stack.host.stats;
    stack.onFrame(frame, now);
    auto const& after    = stack.host.stats;
    auto const  received = after.framesReceived - stats.framesReceived;
    auto const  outcomes = after.outcomeSum() - stats.outcomeSum();
    if(received == 1 && outcomes == 1) { return; }
    std::fprintf(stderr,
                 "Accounting: one frame in, %llu received, %llu outcomes:",
                 static_cast<unsigned long long>(received),
                 static_cast<unsigned long long>(outcomes));
    forEachCounter(after, [&](std::string_view name, std::uint32_t value) {
        std::uint32_t was = 0;
        forEachCounter(stats, [&](std::string_view other, std::uint32_t old) {
            if(other == name) { was = old; }
        });
        if(value != was) {
            std::fprintf(stderr,
                         " %.*s+%u",
                         static_cast<int>(name.size()),
                         name.data(),
                         value - was);
        }
    });
    std::fprintf(stderr, "\n  the frame (%zu bytes):", asReceived.size());
    for(std::size_t i = 0; i < asReceived.size() && i < 96; ++i) {
        std::fprintf(stderr, " %02x", std::to_integer<unsigned>(asReceived[i]));
    }
    std::fputc('\n', stderr);
#ifndef NET_ACCOUNT_SURVEY
    std::abort();
#endif
}

// One send claimed, one frame on the wire. The counters that claim a frame went out - TCP's data segments
// (tcpSegmentsSent, retransmissions included), its resets (tcpResetsSent), ICMP's and ICMPv6's errors
// (icmpErrorsSent, icmpv6ErrorsSent) - each move by the frames of their kind the link's sink took. A link counts what
// it is handed (saw) and compares at every check with the counters' change since the last one: a counter bumped where
// nothing was sent, or twice for one frame, or a frame sent where its counter was forgotten, each stops the test.
//
// A frame the stack hands on may wait in a neighbour cache for its next hop (Dispatch::parked, Host.hpp): it counts
// as sent, and reaches the sink when the answer comes - or never, counted there (neighbor_parked_dropped,
// neighbor_parked_source_gone, neighbor_flush_dropped, neighbor_resolution_failed) or dropped with the link
// (linkGeneration). A reset or an ICMP error refused on its way down is not counted as sent; one that waited is, and
// may be refused when it leaves: a driver that would not take it (tcp_segments_refused for a reset; the link's own
// refusals, refused()), no packet (packet_pool_exhausted). So a check judges only once nothing is parked, and starts
// afresh, judging nothing, over a stretch in which one of those moved, or the counters were set back.
template<typename Stack>
class SendAccount {
public:
    // The frame a link's sink took.
    void saw(std::span<std::byte const> frame) {
        switch(kindOf(frame)) {
        case Kind::tcpData:     ++wire_.tcpData; break;
        case Kind::tcpReset:    ++wire_.tcpResets; break;
        case Kind::icmpError:   ++wire_.icmpErrors; break;
        case Kind::icmpv6Error: ++wire_.icmpv6Errors; break;
        case Kind::other:       break;
        }
    }

    // A frame the link's sink would not take.
    void refused() { ++refused_; }

    void check(Stack const& stack) {
        for(auto const& parked : stack.arp.pending) {
            if(parked.used) { return; }
        }
        for(auto const& parked : stack.ndp.pending) {
            if(parked.used) { return; }
        }
        auto const& now     = stack.host.stats;
        Kinds const claimed = claimedBy(now);
        auto const  lost    = lostIn(now) + refused_ + stack.linkGeneration();
        bool const  fresh   = lost != lost_ || claimed.tcpData < base_.tcpData
                           || claimed.tcpResets < base_.tcpResets
                           || claimed.icmpErrors < base_.icmpErrors
                           || claimed.icmpv6Errors < base_.icmpv6Errors || lost < lost_;
        if(!fresh) {
            Kinds const moved{claimed.tcpData - base_.tcpData,
                              claimed.tcpResets - base_.tcpResets,
                              claimed.icmpErrors - base_.icmpErrors,
                              claimed.icmpv6Errors - base_.icmpv6Errors};
            if(moved != wire_) {
                std::fprintf(
                  stderr,
                  "Accounting: sent - claimed / on the wire: tcp_segments_sent %llu / %llu data "
                  "segments, tcp_resets_sent %llu / %llu, icmp_errors_sent %llu / %llu, "
                  "icmpv6_errors_sent %llu / %llu\n",
                  static_cast<unsigned long long>(moved.tcpData),
                  static_cast<unsigned long long>(wire_.tcpData),
                  static_cast<unsigned long long>(moved.tcpResets),
                  static_cast<unsigned long long>(wire_.tcpResets),
                  static_cast<unsigned long long>(moved.icmpErrors),
                  static_cast<unsigned long long>(wire_.icmpErrors),
                  static_cast<unsigned long long>(moved.icmpv6Errors),
                  static_cast<unsigned long long>(wire_.icmpv6Errors));
                std::fprintf(stderr, "  what moved since the last check:");
                forEachCounter(now, [&](std::string_view name, std::uint32_t value) {
                    std::uint32_t was = 0;
                    forEachCounter(stats_, [&](std::string_view other, std::uint32_t old) {
                        if(other == name) { was = old; }
                    });
                    if(value != was) {
                        std::fprintf(stderr,
                                     " %.*s+%u",
                                     static_cast<int>(name.size()),
                                     name.data(),
                                     value - was);
                    }
                });
                std::fputc('\n', stderr);
#ifndef NET_ACCOUNT_SURVEY
                std::abort();
#endif
            }
        }
        base_  = claimed;
        lost_  = lost;
        wire_  = Kinds{};
        stats_ = now;
    }

private:
    struct Kinds {
        std::uint64_t tcpData{};
        std::uint64_t tcpResets{};
        std::uint64_t icmpErrors{};
        std::uint64_t icmpv6Errors{};

        bool operator==(Kinds const&) const = default;
    };

    enum class Kind : std::uint8_t { tcpData, tcpReset, icmpError, icmpv6Error, other };

    template<typename Stats>
    static Kinds claimedBy(Stats const& stats) {
        return Kinds{static_cast<std::uint64_t>(stats.tcpSegmentsSent),
                     static_cast<std::uint64_t>(stats.tcpResetsSent),
                     static_cast<std::uint64_t>(stats.icmpErrorsSent),
                     static_cast<std::uint64_t>(stats.icmpv6ErrorsSent)};
    }

    template<typename Stats>
    static std::uint64_t lostIn(Stats const& stats) {
        return static_cast<std::uint64_t>(stats.neighborParkedDropped)
             + stats.neighborParkedSourceGone + stats.neighborFlushDropped
             + stats.neighborResolutionFailed + stats.packetPoolExhausted
             + stats.tcpSegmentsRefused;
    }

    static unsigned octet(std::span<std::byte const> frame,
                          std::size_t                at) {
        return at < frame.size() ? std::to_integer<unsigned>(frame[at]) : 0U;
    }

    // What the frame is, read from its own octets (RFC 791 section 3.1, RFC 8200 section 3, RFC 9293 section 3.1,
    // RFC 792, RFC 4443 section 2.1): no extension header, as this stack sends TCP and ICMPv6 errors.
    static Kind kindOf(std::span<std::byte const> frame) {
        constexpr std::size_t ip        = 14;
        unsigned const        etherType = (octet(frame, 12) << 8U) | octet(frame, 13);
        std::size_t           transport = 0;
        std::size_t           ipEnd     = 0;
        unsigned              protocol  = 0;
        bool                  v6        = false;
        if(etherType == 0x0800) {
            transport = ip + (std::size_t{octet(frame, ip) & 0xfU} * 4);
            ipEnd     = ip + ((octet(frame, ip + 2) << 8U) | octet(frame, ip + 3));
            protocol  = octet(frame, ip + 9);
            // A fragment past the first carries no header of its own.
            if((((octet(frame, ip + 6) & 0x1fU) << 8U) | octet(frame, ip + 7)) != 0) {
                return Kind::other;
            }
        } else if(etherType == 0x86dd) {
            transport = ip + 40;
            ipEnd     = transport + ((octet(frame, ip + 4) << 8U) | octet(frame, ip + 5));
            protocol  = octet(frame, ip + 6);
            v6        = true;
        } else {
            return Kind::other;
        }
        if(protocol == 6) {
            if((octet(frame, transport + 13) & 0x04U) != 0) { return Kind::tcpReset; }
            std::size_t const header = std::size_t{octet(frame, transport + 12) >> 4U} * 4;
            return ipEnd > transport + header ? Kind::tcpData : Kind::other;
        }
        if(protocol == 1 && !v6 && octet(frame, transport) == 3) { return Kind::icmpError; }
        if(protocol == 58 && v6 && octet(frame, transport) >= 1 && octet(frame, transport) <= 4) {
            return Kind::icmpv6Error;
        }
        return Kind::other;
    }

    Kinds         wire_{};
    Kinds         base_{};
    std::uint64_t lost_{};
    std::uint64_t refused_{};
    // The counters at the last check, for what a failing one names.
    std::remove_cvref_t<decltype(std::declval<Stack const&>().host.stats)> stats_{};
};

// What the stack does while it takes one frame is judged by ReactionCheck (ReactionCheck.hpp): some frames no host may
// answer, whatever their checksums say. The link hands the judge the frame, the frames it is handed meanwhile and the
// stack's claims and holdings before and after; a broken rule ends the process with the rule and the frame, as
// WireCheck's does.
template<typename Stack>
class Reactions {
public:
    void begin(std::span<std::byte const> frame,
               Stack const&               stack) {
        if(!on) { return; }
        frame_.assign(frame.begin(), frame.end());
        ReactionCheck::Ours ours{};
        for(std::size_t i = 0; i < ours.ip.size(); ++i) {
            ours.ip[i]   = std::to_integer<std::uint8_t>(stack.host.ip.octets[i]);
            ours.mask[i] = std::to_integer<std::uint8_t>(stack.host.subnet.octets[i]);
        }
        judge_.begin(frame_, ours, counts(stack));
    }

    void sent(std::span<std::byte const> frame) {
        if(on) { judge_.sent(frame); }
    }

    void end(Stack const& stack) {
        if(!on) { return; }
        auto const rule = judge_.end(counts(stack));
        if(!rule) { return; }
        std::fprintf(stderr,
                     "ReactionCheck: %.*s\n  the frame received (%zu bytes):",
                     static_cast<int>(rule->size()),
                     rule->data(),
                     frame_.size());
        for(auto const octet : frame_) {
            std::fprintf(stderr, " %02x", std::to_integer<unsigned>(octet));
        }
        std::fputc('\n', stderr);
        std::abort();
    }

    // Off only for a test that makes the stack answer what no host may - and says why.
    bool on{true};

private:
    static ReactionCheck::Counts counts(Stack const& stack) {
        auto const&   stats = stack.host.stats;
        std::uint64_t held  = 0;
        for(auto const& connection : stack.tcp.conns) {
            if(connection.state != Kvasir::Net::TcpState::closed) { ++held; }
        }
        for(auto const& half : stack.tcp.backlog.entries) {
            if(half.active) { ++held; }
        }
        return {.tcpSegmentsSent  = stats.tcpSegmentsSent,
                .tcpResetsSent    = stats.tcpResetsSent,
                .icmpErrorsSent   = stats.icmpErrorsSent,
                .icmpv6ErrorsSent = stats.icmpv6ErrorsSent,
                .reassembled      = stats.fragmentsReassembled,
                .tcpHeld          = held};
    }

    ReactionCheck::Judge   judge_{};
    std::vector<std::byte> frame_{};
};

// Nothing held. Once the link is gone and the application holds nothing of the stack's, every packet is back in
// the pool, no connection is open and no handshake is waiting: what stays then is something nobody will ever free
// - on a device, a pool that is one packet smaller for good. A fuzz target calls this at the end of every input,
// after it has let go of what it took (datagrams, streams).
template<typename Stack>
void requireNothingHeld(Stack&                            stack,
                        typename Stack::Clock::time_point now) {
    stack.onLinkLost(
      now);   // every connection aborted, the neighbour caches and the frames parked in them gone
    stack.serviceFast(now);
    stack.serviceSlow(now);
    std::size_t open = 0;
    for(auto const& connection : stack.tcp.conns) {
        if(connection.state != Kvasir::Net::TcpState::closed) { ++open; }
    }
    std::size_t waiting = 0;
    for(auto const& half : stack.tcp.backlog.entries) {
        if(half.active) { ++waiting; }
    }
    using Pool                  = Kvasir::Net::PacketPool<typename Stack::Traits>;
    std::size_t const available = stack.pool.available();
    if(open == 0 && waiting == 0 && available == Pool::totalSlots) { return; }
    std::fprintf(stderr,
                 "Held: after the link was lost %zu of %zu packets are back in the pool, %zu "
                 "connections are open, "
                 "%zu handshakes wait\n",
                 available,
                 static_cast<std::size_t>(Pool::totalSlots),
                 open,
                 waiting);
    std::abort();
}

// Every bounded table of a stack, counted: what a cycle of the link, of a group, of a connection takes and has to give
// back. Not the state a stack keeps on purpose across such a cycle (neighbour entries, the path MTU cache, a
// lease): a test compares the census after one repetition of a cycle with the census after the third, never with a
// fresh stack's, so a table that settles once is no drift and one that grows by a slot per repetition is.
struct Census {
    std::size_t packetsFree{};   // PacketPool::available()
    std::size_t connections{};   // slots open, or still held by the application
    std::size_t halfOpen{};      // listen backlog entries
    std::size_t listeners{};     // active listeners
    std::size_t v4Groups{};      // joined IPv4 groups
    std::size_t v6Groups{};      // joined IPv6 groups
    std::size_t groupJoins{};    // joins of them, counted per group
    std::size_t oooBlocks{};     // out-of-order blocks parked
    std::size_t arenaFree{};     // arena blocks no ring holds (0 without an arena)
    std::size_t arenaOwed{};     // of those, owed to reservations (BufferArena::owed)
    std::size_t udpSockets{};    // UDP sockets bound, both classes
    std::size_t parked{};        // frames parked for a neighbour's address, ARP and ND
    std::size_t
      reassembling{};   // reassembly contexts holding a datagram not yet whole, both families

    friend bool operator==(Census const&,
                           Census const&) = default;

    // One line per table that differs, `before` -> `after`, on stderr.
    static void printDifference(Census const& before,
                                Census const& after) {
        auto const row = [](char const* name, std::size_t was, std::size_t is) {
            if(was != is) { std::fprintf(stderr, "    census %-14s %zu -> %zu\n", name, was, is); }
        };
        row("packetsFree", before.packetsFree, after.packetsFree);
        row("connections", before.connections, after.connections);
        row("halfOpen", before.halfOpen, after.halfOpen);
        row("listeners", before.listeners, after.listeners);
        row("v4Groups", before.v4Groups, after.v4Groups);
        row("v6Groups", before.v6Groups, after.v6Groups);
        row("groupJoins", before.groupJoins, after.groupJoins);
        row("oooBlocks", before.oooBlocks, after.oooBlocks);
        row("arenaFree", before.arenaFree, after.arenaFree);
        row("arenaOwed", before.arenaOwed, after.arenaOwed);
        row("udpSockets", before.udpSockets, after.udpSockets);
        row("parked", before.parked, after.parked);
        row("reassembling", before.reassembling, after.reassembling);
    }
};

template<typename Stack>
[[nodiscard]] Census censusOf(Stack const&                      stack,
                              typename Stack::Clock::time_point now) {
    Census census{};
    census.packetsFree = stack.pool.available();
    for(auto const& connection : stack.tcp.conns) {
        if(connection.used || connection.state != Kvasir::Net::TcpState::closed) {
            ++census.connections;
        }
    }
    for(auto const& half : stack.tcp.backlog.entries) {
        if(half.active) { ++census.halfOpen; }
    }
    for(auto const& listener : stack.tcp.listeners) {
        if(listener.active) { ++census.listeners; }
    }
    for(auto const& groups : {stack.host.v4Groups.joins, stack.host.v6Groups.joins}) {
        for(auto const joins : groups) { census.groupJoins += joins; }
    }
    census.v4Groups = stack.host.v4Groups.count;
    census.v6Groups = stack.host.v6Groups.count;
    for(auto const& block : stack.tcp.outOfOrder().blocks()) {
        if(block.owner != nullptr) { ++census.oooBlocks; }
    }
    assert(stack.tcp.outOfOrder().holdsAny() == (census.oooBlocks != 0));
    census.arenaFree = stack.tcp.arenaUsage().free;
    census.arenaOwed = stack.tcp.arenaUsage().owed;
    for(auto const& socket : stack.udpPool) {
        if(socket.inUse) { ++census.udpSockets; }
    }
    for(auto const& socket : stack.udpServicePool) {
        if(socket.inUse) { ++census.udpSockets; }
    }
    for(auto const& waiting : stack.arp.pending) {
        if(waiting.used) { ++census.parked; }
    }
    for(auto const& waiting : stack.ndp.pending) {
        if(waiting.used) { ++census.parked; }
    }
    auto const count = [&](auto const& contexts) {
        for(auto const& context : contexts) {
            if(context.active && now < context.deadline) { ++census.reassembling; }
        }
    };
    count(stack.ipv4.reasm.contexts);
    count(stack.ipv6.reasm.contexts);
    return census;
}

// Every out-of-order block that says it holds octets holds them: an owner, and a packet of at least its length. A
// block with an owner and no packet is reported in the SACK option as data held (collectSackBlocks), and the peer
// never sends it again - what an eviction that gave up its victim before the replacement was in hand left behind.
template<typename Stack>
[[nodiscard]] bool parkedBlocksHoldTheirOctets(Stack const& stack) {
    return std::ranges::all_of(stack.tcp.outOfOrder().blocks(), [](auto const& block) {
        return block.owner == nullptr || block.data.data().size() >= block.len;
    });
}

// A handshake from `remotePort` waiting in the listen backlog (TcpBacklog.hpp)
// for its third leg: the acknowledgment number that completes it (our ISS +
// 1), or nothing. A SYN takes no connection slot until then, so a test that
// answers our SYN-ACK reads this instead of a connection's sndNxt.
template<typename Stack>
[[nodiscard]] std::optional<std::uint32_t> halfOpenAck(Stack const&  stack,
                                                       std::uint16_t remotePort) {
    for(auto const& half : stack.tcp.backlog.entries) {
        // One that waits for blocks (Tcp::sendOwedSynAcks) has sent none.
        if(half.active && !half.synAckUnsent && half.remotePort == remotePort) {
            return (half.iss + 1U).value();
        }
    }
    return std::nullopt;
}

// Default sizing for fuzzing: small enough that exhaustion paths are actually
// reachable within a short input, large enough to exercise real logic.
struct FuzzSizing : Kvasir::Net::BaseNetTraits {
    static constexpr Kvasir::Net::TcpSizing     tcp{.connections = 4,
                                                    .listeners   = 2,
                                                    .rxBytes     = 1024,
                                                    .txBytes     = 1024,
                                                    .oooBlocks   = 8};
    static constexpr Kvasir::Net::PacketSizing  packets{.count = 8, .largeSlots = 1};
    static constexpr Kvasir::Net::UdpSizing     udp{.sockets = 4, .rxDatagrams = 4};
    static constexpr Kvasir::Net::ServiceSizing services{.txStagingFrames = 4};
    // The admin port is off by default (NetTraits.hpp); the host suite serves one (test_line_server, fuzz_line).
    static constexpr bool adminServer = true;
};

// The sizing of a device rather than of a fuzzer: twenty connections whose queues come out of a shared arena,
// thirty-two packets, a receive queue of ten full segments (a 16 KiB MAC buffer holds ten 1516-octet frames, each
// carrying 1448 octets of TCP payload), large segments kept in the packet they came in, and the tail loss probe.
// Paths that only open up at this size - the arena's reservations and floor, the hybrid receive queue, a window
// wider than one scale unit - are what a target built with NET_FUZZ_SHAPE_BOARD is for (fuzz_tcp_board). Neighbour
// unreachability detection is on, as on the device: a target keeps the peer's address known itself.
struct FuzzBoardSizing : Kvasir::Net::BaseNetTraits {
    static constexpr Kvasir::Net::TcpFeatures   features{.lossProbe = true};
    static constexpr Kvasir::Net::TcpSizing     tcp{.connections                = 20,
                                                    .listeners                  = 5,
                                                    .rxBytes                    = 10 * 1448,
                                                    .txBytes                    = 16384,
                                                    .rxKeepPacketBytes          = 512,
                                                    .rxChunks                   = 5,
                                                    .oooBlocks                  = 8,
                                                    .arenaBlocks                = 32,
                                                    .arenaBlockBytes            = 2048,
                                                    .arenaReservedBlocksPerConn = 1,
                                                    .arenaReservingConnections  = 8,
                                                    .arenaFloorBlocks           = 4};
    static constexpr Kvasir::Net::PacketSizing  packets{.count = 32, .largeSlots = 2};
    static constexpr Kvasir::Net::UdpSizing     udp{.sockets          = 6,
                                                    .rxDatagrams      = 16,
                                                    .serviceSockets   = 12,
                                                    .serviceDatagrams = 2};
    static constexpr Kvasir::Net::ServiceSizing services{.txStagingFrames = 24};
    static constexpr bool                       adminServer = true;
};

// The device's sizing with D-SACK (RFC 2883, `features.duplicateSack`): what the receiver reports of a segment that
// arrived twice goes first in its SACK option, and the peer reads it as data held - a target built with
// NET_FUZZ_SHAPE_DSACK (fuzz_tcp_dsack).
struct FuzzDuplicateSackSizing : FuzzBoardSizing {
    static constexpr Kvasir::Net::TcpFeatures features{.lossProbe = true, .duplicateSack = true};
};

// The device's sizing with F-RTO (RFC 5682 section 3, `features.forwardRto`): after a retransmission timeout the
// acknowledgements that follow decide whether it was spurious - new data sent in step 2b, the window given back on
// a spurious verdict, the conventional recovery otherwise - a target built with NET_FUZZ_SHAPE_FRTO (fuzz_tcp_frto).
struct FuzzForwardRtoSizing : FuzzBoardSizing {
    static constexpr Kvasir::Net::TcpFeatures features{.lossProbe = true, .forwardRto = true};
};

// A device whose link keeps two full frames of what arrives (a 10BASE-T1S MAC-PHY's receive buffer): the ring is
// shared (`linkRxBytes`), so the connections that receive are offered parts of it or take turns - under queues and an
// arena much roomier than that, whose blocks hold less than a segment: a place has two of them to receive. A target
// built with NET_FUZZ_SHAPE_RING (fuzz_tcp_ring).
struct FuzzLinkRingSizing : FuzzBoardSizing {
    static constexpr Kvasir::Net::TcpSizing tcp{.connections                  = 20,
                                                .listeners                    = 5,
                                                .backlog                      = 20,
                                                .rxBytes                      = 16384,
                                                .txBytes                      = 16384,
                                                .rxKeepPacketBytes            = 512,
                                                .rxChunks                     = 5,
                                                .oooBlocks                    = 16,
                                                .arenaBlocks                  = 40,
                                                .arenaBlockBytes              = 1024,
                                                .arenaReservedBlocksPerConn   = 1,
                                                .arenaReservedRxBlocksPerConn = 2,
                                                .arenaReservingConnections    = 8,
                                                .arenaFloorBlocks             = 4,
                                                .linkRxBytes                  = 2 * 1448,
                                                .linkRxFills = std::chrono::microseconds{2458}};
};

// The same on a link whose ring holds four full frames (an SPI controller's receive buffer holds eight or ten): one
// of them is promised to nobody (Tcp::chooseWhoHasLess, turnsAreTaken), two receivers have a part of two segments
// each, and the acknowledgement of such a pair may wait for the answer (Tcp::acknowledge). None of that is compiled
// in on a ring of two. One block to receive a place, as in the shape below. A target built with NET_FUZZ_SHAPE_RING_OF_FOUR (fuzz_tcp_ring_of_four).
struct FuzzRingOfFourSizing : FuzzLinkRingSizing {
    static constexpr Kvasir::Net::TcpSizing tcp = [] {
        auto sizing                         = FuzzLinkRingSizing::tcp;
        sizing.arenaBlocks                  = 32;
        sizing.arenaReservedRxBlocksPerConn = 1;
        sizing.linkRxBytes                  = 4 * 1448;
        return sizing;
    }();
};

// The same arena under a link that keeps no ring: every connection counts what is free of it as its own. Targets
// built with NET_FUZZ_SHAPE_ARENA (fuzz_tcp_arena) and NET_FUZZ_SHAPE_SERVICE (fuzz_tcp_service: the other peers' port
// is of the service class).
struct FuzzContendedArenaSizing : FuzzLinkRingSizing {
    static constexpr Kvasir::Net::TcpSizing tcp = [] {
        auto sizing                         = FuzzLinkRingSizing::tcp;
        sizing.arenaBlocks                  = 32;
        sizing.arenaReservedRxBlocksPerConn = 1;
        sizing.linkRxBytes                  = 0;
        return sizing;
    }();
};

// The device's sizing with a staging ring of six frames between the stack and the wire (TxStagingRing.hpp), two of them
// kept from new data and a newer acknowledgement taking the older one's place, as for a link that takes a frame only
// now and then. A target built with NET_FUZZ_SHAPE_STAGING (fuzz_tcp_staging), which attaches the ring.
struct FuzzStagingSizing : FuzzBoardSizing {
    static constexpr Kvasir::Net::ServiceSizing services{.txStagingFrames  = 6,
                                                         .txStagingReserve = 2};
};

// The same ring without a reserve, as for a link that drains it as fast as it fills. A target built with
// NET_FUZZ_SHAPE_QUEUE (fuzz_tcp_queue).
struct FuzzQueueSizing : FuzzBoardSizing {
    static constexpr Kvasir::Net::ServiceSizing services{.txStagingFrames = 6};
};

// Resolved here so the tests can keep reading flat names (FuzzTraits::tcpMss)
// while the stack is configured with aggregates. One target may be built at the device's sizing instead.
#ifdef NET_FUZZ_SHAPE_BOARD
using FuzzTraits = Kvasir::Net::ResolvedTraits<FuzzBoardSizing>;
#elifdef NET_FUZZ_SHAPE_DSACK
using FuzzTraits = Kvasir::Net::ResolvedTraits<FuzzDuplicateSackSizing>;
#elifdef NET_FUZZ_SHAPE_FRTO
using FuzzTraits = Kvasir::Net::ResolvedTraits<FuzzForwardRtoSizing>;
#elifdef NET_FUZZ_SHAPE_RING
using FuzzTraits = Kvasir::Net::ResolvedTraits<FuzzLinkRingSizing>;
#elifdef NET_FUZZ_SHAPE_RING_OF_FOUR
using FuzzTraits = Kvasir::Net::ResolvedTraits<FuzzRingOfFourSizing>;
#elif defined(NET_FUZZ_SHAPE_ARENA) || defined(NET_FUZZ_SHAPE_SERVICE)
using FuzzTraits = Kvasir::Net::ResolvedTraits<FuzzContendedArenaSizing>;
#elifdef NET_FUZZ_SHAPE_STAGING
using FuzzTraits = Kvasir::Net::ResolvedTraits<FuzzStagingSizing>;
#elifdef NET_FUZZ_SHAPE_QUEUE
using FuzzTraits = Kvasir::Net::ResolvedTraits<FuzzQueueSizing>;
#else
using FuzzTraits = Kvasir::Net::ResolvedTraits<FuzzSizing>;
#endif

struct FuzzConfig {
    using Traits = FuzzTraits;

    static constexpr Kvasir::Net::MacAddress mac = "02:00:00:00:00:01"_mac;

    static constexpr std::string_view hostname = "fuzz";

    static constexpr Kvasir::Net::StaticIpConfig ipConfig{"192.0.2.50"_ip,
                                                          "192.0.2.1"_gateway,
                                                          "255.255.255.0"_subnet_mask};
};

// The same stack, but with TCP queues drawn from a shared arena instead of
// per-connection arrays. Everything else is identical, so a test can run the
// same traffic through both and compare.
struct FuzzArenaSizing : Kvasir::Net::BaseNetTraits {
    static constexpr Kvasir::Net::TcpSizing     tcp{.connections                = 4,
                                                    .listeners                  = 2,
                                                    .rxBytes                    = 1024,
                                                    .txBytes                    = 1024,
                                                    .oooBlocks                  = 8,
                                                    .arenaBlocks                = 24,
                                                    .arenaBlockBytes            = 128,
                                                    .arenaReservedBlocksPerConn = 1};
    static constexpr Kvasir::Net::PacketSizing  packets{.count = 8, .largeSlots = 1};
    static constexpr Kvasir::Net::UdpSizing     udp{.sockets = 4, .rxDatagrams = 4};
    static constexpr Kvasir::Net::ServiceSizing services{.txStagingFrames = 4};
};

using FuzzArenaTraits = Kvasir::Net::ResolvedTraits<FuzzArenaSizing>;

struct FuzzArenaConfig {
    using Traits = FuzzArenaTraits;

    static constexpr Kvasir::Net::MacAddress mac = "02:00:00:00:00:01"_mac;

    static constexpr std::string_view hostname = "fuzz-arena";

    static constexpr Kvasir::Net::StaticIpConfig ipConfig{"192.0.2.50"_ip,
                                                          "192.0.2.1"_gateway,
                                                          "255.255.255.0"_subnet_mask};
};

// The peer of a test link, answering the stack's questions for its own addresses - opt in, per address.
//
// A test link answers nothing by default: a neighbour a test made known (`arp.insert`, TcpTestHelpers' meet())
// stays known only until unreachability detection asks it (`neighborReachability`, on by default; RFC 4861 section
// 7.3.3, RFC 1122 section 2.3.2.1): 30 s after the last confirmation, the first frame to it arms three unicast
// probes, and with none answered the neighbour is given up. A test that runs that long without the peer
// acknowledging data - a zero window, retransmissions running out - would see its peer vanish under it, which no
// peer that is there does. `answerFor` names an address the peer answers for: an ARP request for an IPv4 one
// (RFC 826, "Packet Reception": the fields swapped, the opcode set to reply, sent to the asker), a Neighbor
// Solicitation for an IPv6 one (RFC 4861 section 7.2.4: to the solicitation's source, Solicited set, with the
// Target Link-Layer Address option and so Override set - which the section allows for a unicast solicitation too,
// where Linux v6.12's ndisc_recv_ns leaves both out). Asked to the broadcast or a group, or to the peer's own
// hardware address - the unicast probe - it answers; a probe to another hardware address never reaches it. Nothing
// else: another address, the other family, the stack's own replies and advertisements, an IPv6 duplicate address
// detection probe (whose answer would be a defence to all nodes, RFC 4862 section 5.4.3) go unanswered.
//
// The link calls look() with every frame it took and answer() before its clock moves: the answer arrives at the
// moment of the question, through receiveAccounted like any frame received.
class NeighborResponder {
public:
    // The peer answers for `address` (its family says which question) with `mac`. Naming an address again
    // replaces its hardware address.
    void answerFor(Kvasir::Net::IpAddr const&     address,
                   Kvasir::Net::MacAddress const& mac) {
        for(auto& peer : peers) {
            if(peer.address == address) {
                peer.mac = mac;
                return;
            }
        }
        peers.push_back(Peer{address, mac});
    }

    // One frame the stack sent. A question the peer receives for one of its addresses queues its answer.
    void look(std::span<std::byte const> frame) {
        if(frame.size() < ethHeader) { return; }
        auto const etherType = Kvasir::Net::loadBigEndian<std::uint16_t>(frame, 12);
        for(auto const& peer : peers) {
            // The I/G bit of the destination (IEEE 802, first octet's lowest bit): the broadcast and every
            // group; otherwise the frame reaches only the station it is addressed to.
            bool const toAGroup  = (frame[0] & std::byte{1}) != std::byte{0};
            bool const reachesIt = toAGroup || std::ranges::equal(frame.first(6), peer.mac.octets);
            if(!reachesIt) { continue; }
            if(etherType == 0x0806) { answerArp(frame, peer); }
            if(etherType == 0x86dd) { answerSolicitation(frame, peer); }
        }
    }

    // The answers queued since the last call, into `stack` as frames received now.
    template<typename Stack>
    void answer(Stack& stack) {
        auto due = std::exchange(answers, {});
        for(auto& frame : due) {
            receiveAccounted(stack, std::span<std::byte>{frame}, Stack::Clock::now());
            ++answered;
        }
    }

    // The answers queued and not handed to the stack yet, as they will go: what a test of the responder reads.
    [[nodiscard]] std::span<std::vector<std::byte> const> waiting() const { return answers; }

    // Answers handed to the stack.
    std::size_t answered{0};

private:
    struct Peer {
        Kvasir::Net::IpAddr     address;
        Kvasir::Net::MacAddress mac;
    };

    static constexpr std::size_t ethHeader = 14;

    std::vector<Peer>                   peers{};
    std::vector<std::vector<std::byte>> answers{};

    // RFC 826: hardware type, protocol type, their lengths, the opcode at octet 6, then sender hardware (8) and
    // protocol (14) address, target hardware (18) and protocol (24) address - 28 octets for Ethernet and IPv4.
    void answerArp(std::span<std::byte const> frame,
                   Peer const&                peer) {
        using namespace Kvasir::Net;
        if(frame.size() < ethHeader + 28) { return; }
        auto const arp = frame.subspan(ethHeader);
        if(loadBigEndian<std::uint16_t>(arp, 6) != 1) { return; }   // ares_op$REQUEST
        if(!(IpAddr{Ipv4Address{arp.subspan(24).first<4>()}} == peer.address)) { return; }
        std::vector<std::byte> reply(ethHeader + 28);
        auto const             out = std::span<std::byte>{reply};
        std::ranges::copy(arp.subspan(8, 6), out.begin());   // to the asker
        std::ranges::copy(peer.mac.octets, out.begin() + 6);
        storeBigEndian<std::uint16_t>(out, 12, 0x0806);
        auto const body = out.subspan(ethHeader);
        std::ranges::copy(arp.first(6), body.begin());   // hardware and protocol, as asked
        storeBigEndian<std::uint16_t>(body, 6, 2);       // ares_op$REPLY
        std::ranges::copy(peer.mac.octets, body.begin() + 8);
        std::ranges::copy(arp.subspan(24, 4), body.begin() + 14);
        // The asker's addresses as the target.
        std::ranges::copy(arp.subspan(8, 10), body.begin() + 18);
        answers.push_back(std::move(reply));
    }

    // RFC 8200 section 3: the next header at octet 6, source at 8, destination at 24 of a 40-octet header. RFC
    // 4861 section 4.3: type 135, the target at octet 8 of the message; section 4.4: the advertisement, type 136,
    // flags R S O in the top bits of octet 4, the target, and a Target Link-Layer Address option (type 2, one
    // unit of eight octets).
    void answerSolicitation(std::span<std::byte const> frame,
                            Peer const&                peer) {
        using namespace Kvasir::Net;
        if(frame.size() < ethHeader + 40 + 24) { return; }
        auto const ip      = frame.subspan(ethHeader);
        auto const message = ip.subspan(40);
        if(ip[6] != std::byte{58} || message[0] != std::byte{135}) { return; }
        Ipv6Address const target{message.subspan(8).first<16>()};
        Ipv6Address const source{ip.subspan(8).first<16>()};
        if(!(IpAddr{target} == peer.address) || source.isUnspecified()) { return; }
        std::size_t const      size = 32;
        std::vector<std::byte> advert(ethHeader + 40 + size);
        auto const             out = std::span<std::byte>{advert};
        std::ranges::copy(frame.subspan(6, 6), out.begin());   // to the asker
        std::ranges::copy(peer.mac.octets, out.begin() + 6);
        storeBigEndian<std::uint16_t>(out, 12, 0x86dd);
        auto const header = out.subspan(ethHeader);
        header[0]         = std::byte{0x60};
        storeBigEndian<std::uint16_t>(header, 4, static_cast<std::uint16_t>(size));
        header[6] = std::byte{58};
        header[7] = std::byte{255};   // section 7.1.2: an advertisement arrives with hop limit 255
        std::ranges::copy(target.bytes, header.begin() + 8);
        std::ranges::copy(source.bytes, header.begin() + 24);
        auto const body = header.subspan(40);
        body[0]         = std::byte{136};
        body[4]         = std::byte{0x60};   // Solicited, Override
        std::ranges::copy(target.bytes, body.begin() + 8);
        body[24] = std::byte{2};
        body[25] = std::byte{1};
        std::ranges::copy(peer.mac.octets, body.begin() + 26);
        storeBigEndian<std::uint16_t>(
          body,
          2,
          l4ChecksumIp(IpAddr{target}, IpAddr{source}, 58, std::span<std::byte const>{body}));
        answers.push_back(std::move(advert));
    }
};

// A link driver that keeps the pool and drops everything it is handed.
class NullLink {
public:
    using Clock  = FuzzClock;
    using Stack  = Kvasir::Net::NetStack<FuzzClock, FuzzConfig>;
    using Traits = FuzzTraits;

    explicit NullLink(Kvasir::Net::SecretKey key = testKey()) : stack{key} {
        stack.host.packetSink
          = Kvasir::Net::PacketSink<Traits>::template bind<&NullLink::sink>(*this);
        stack.host.ip            = FuzzConfig::ipConfig.ownIp;
        stack.host.gateway       = FuzzConfig::ipConfig.gateway;
        stack.host.subnet        = FuzzConfig::ipConfig.subnetMask;
        stack.host.mac           = FuzzConfig::mac;
        stack.host.v6LinkLocal   = Kvasir::Net::linkLocalFromMac(stack.host.mac);
        stack.dhcpClient.enabled = false;   // no server to talk to
        stack.dhcpv6.enabled     = false;
    }

    NullLink(NullLink const&)            = delete;
    NullLink& operator=(NullLink const&) = delete;

    Stack stack;

    std::size_t transmitted{0};
    std::size_t bytesTransmitted{0};
    // The largest single frame emitted since construction (or since a test
    // zeroed it). Counting bytes across a window of ticks cannot tell "one
    // oversized segment" from "several in-window ones"; this can.
    std::size_t largestFrame{0};
    // A copy of the last frame emitted, so a test can inspect what actually
    // went on the wire rather than only counting.
    std::vector<std::byte> lastFrame{};

    // Opt-in history of every frame emitted, for tests that need to judge a
    // burst as a set rather than by its last member. Off by default: the
    // fuzzers run this link for hours and must not accumulate.
    bool                                keepFrames{false};
    std::vector<std::vector<std::byte>> frames{};

    // A driver that will not take the frame right now: staging full, ARP
    // pending, no transmit credit. Returning false is what every real driver
    // does under backpressure, and until this existed no host test could reach
    // any of the paths that handle it - `tcp_send_backpressure` and
    // `tcp_syn_ack_dropped` were both reachable only on hardware, which is
    // where the second one was eventually found.
    //
    // Off by default: the fuzzers and every existing test expect a link that
    // always accepts.
    bool        refuseFrames{false};
    std::size_t refused{0};

    // Every frame taken is judged by WireCheck. Off only for a test that makes the stack send what no host may -
    // and says why.
    bool checkFrames{true};

    // The peer's answers to the stack's ARP requests and Neighbor Solicitations, for the addresses a test names
    // (`neighbors.answerFor`, or TcpTestHelpers' meetAnswering()). Nobody answers by default: a neighbour the
    // stack probes is given up, which a test of that detection wants.
    NeighborResponder neighbors{};

    bool sink(Kvasir::Net::Packet<Traits>&& frame) {
        if(refuseFrames) {
            ++refused;
            sent.refused();
            return false;
        }
        took(frame.data());
        return true;   // consumed and dropped
    }

    // A frame the driver took, judged and kept as this link does it: for a sink of another kind too, which keeps the
    // packet (fuzz_tcp's staging ring).
    void took(std::span<std::byte const> d) {
        if(checkFrames) { requireWellFormed(d, stack.host.mac); }
        neighbors.look(d);
        reactions.sent(d);
        lastFrame.assign(d.begin(), d.end());
        if(keepFrames) { frames.emplace_back(d.begin(), d.end()); }
        sent.saw(d);
        ++transmitted;
        bytesTransmitted += d.size();
        largestFrame = std::max(largestFrame, d.size());
    }

    // What the stack claims to have sent against what this link was handed (SendAccount).
    SendAccount<Stack> sent{};

    // Whether the stack may answer what it takes (Reactions); `reactions.on = false` only with a reason.
    Reactions<Stack> reactions{};

    // Feed one raw Ethernet frame into the stack.
    void receive(std::span<std::byte> frame) {
        reactions.begin(frame, stack);
        receiveAccounted(stack, frame, FuzzClock::now());
        reactions.end(stack);
        sent.check(stack);
    }

    // Run the periodic timers, so timeout and retransmission paths are covered. What the peer answers to the
    // questions asked since the last step arrives first, before the clock moves.
    void tick(std::chrono::milliseconds by) {
        neighbors.answer(stack);
        FuzzClock::advance(by);
        stack.serviceFast(FuzzClock::now());
        stack.serviceSlow(FuzzClock::now());
        sent.check(stack);
    }
};

// The arena-backed twin of NullLink.
class ArenaLink {
public:
    using Clock  = FuzzClock;
    using Stack  = Kvasir::Net::NetStack<FuzzClock, FuzzArenaConfig>;
    using Traits = FuzzArenaTraits;

    explicit ArenaLink(Kvasir::Net::SecretKey key = testKey()) : stack{key} {
        stack.host.packetSink
          = Kvasir::Net::PacketSink<Traits>::template bind<&ArenaLink::sink>(*this);
        stack.host.ip            = FuzzArenaConfig::ipConfig.ownIp;
        stack.host.gateway       = FuzzArenaConfig::ipConfig.gateway;
        stack.host.subnet        = FuzzArenaConfig::ipConfig.subnetMask;
        stack.host.mac           = FuzzArenaConfig::mac;
        stack.host.v6LinkLocal   = Kvasir::Net::linkLocalFromMac(stack.host.mac);
        stack.dhcpClient.enabled = false;
        stack.dhcpv6.enabled     = false;
    }

    ArenaLink(ArenaLink const&)            = delete;
    ArenaLink& operator=(ArenaLink const&) = delete;

    Stack stack;

    std::size_t transmitted{0};
    std::size_t bytesTransmitted{0};

    SendAccount<Stack> sent{};
    Reactions<Stack>   reactions{};

    bool sink(Kvasir::Net::Packet<Traits>&& frame) {
        requireWellFormed(frame.data(), stack.host.mac);
        reactions.sent(frame.data());
        sent.saw(frame.data());
        ++transmitted;
        bytesTransmitted += frame.size();
        return true;
    }

    void receive(std::span<std::byte> frame) {
        reactions.begin(frame, stack);
        receiveAccounted(stack, frame, FuzzClock::now());
        reactions.end(stack);
        sent.check(stack);
    }

    void tick(std::chrono::milliseconds by) {
        FuzzClock::advance(by);
        stack.serviceFast(FuzzClock::now());
        stack.serviceSlow(FuzzClock::now());
        sent.check(stack);
    }
};

// ---------------------------------------------------------------------------
// The identity the frame corpus was captured against.
//
// This exists because of a measured problem, not a theoretical one. The fuzz
// corpus is seeded from `test/net/frames/` by tools/net_frames_to_fuzz_corpus.py -
// 636 seeds, most of them real frames off a real link. Those frames were
// addressed to the board in `frames/device.json`: 198.51.100.65. NullLink is
// 192.0.2.50. So every unicast IPv4 seed was dropped at the destination
// check, before any transport parser saw it, and the corpus had been teaching
// the fuzzer frame SHAPES while delivering none of the coverage its
// frame-corpus counterparts get.
//
// It went unnoticed because nothing fails: the fuzzer runs happily, finds
// nothing, and reports coverage that looks reasonable on its own.
//
// MEASURED, replaying the same 748 fuzz_icmp seeds through both:
//
//   NullLink       (192.0.2.50)      cov: 299
//   CorpusLink     (198.51.100.65)   cov: 568
//
// And an out-of-bounds read that 17.7M NullLink iterations never reached is
// caught by a plain CorpusLink replay in under a second.
//
// The two identities are deliberately NOT merged. Eighteen unit-test files are
// written against 192.0.2.x, some of it meaningful data (192.0.2.255 is a
// broadcast case, 192.0.2.256 an invalid-address one). FuzzConfig is a
// synthetic host for tests that build their own frames; this is the device the
// captured frames are addressed to. Targets that replay the corpus want this
// one.
struct CorpusConfig {
    using Traits = FuzzTraits;

    static constexpr Kvasir::Net::MacAddress mac = "de:ad:be:ef:00:01"_mac;

    static constexpr std::string_view hostname = "corpus";

    static constexpr Kvasir::Net::StaticIpConfig ipConfig{"198.51.100.65"_ip,
                                                          "198.51.100.1"_gateway,
                                                          "255.255.255.0"_subnet_mask};
};

class CorpusLink {
public:
    using Clock  = FuzzClock;
    using Stack  = Kvasir::Net::NetStack<FuzzClock, CorpusConfig>;
    using Traits = FuzzTraits;

    explicit CorpusLink(Kvasir::Net::SecretKey key = testKey()) : stack{key} {
        stack.host.packetSink
          = Kvasir::Net::PacketSink<Traits>::template bind<&CorpusLink::sink>(*this);
        stack.host.ip            = CorpusConfig::ipConfig.ownIp;
        stack.host.gateway       = CorpusConfig::ipConfig.gateway;
        stack.host.subnet        = CorpusConfig::ipConfig.subnetMask;
        stack.host.mac           = CorpusConfig::mac;
        stack.host.v6LinkLocal   = Kvasir::Net::linkLocalFromMac(stack.host.mac);
        stack.dhcpClient.enabled = false;
        stack.dhcpv6.enabled     = false;
    }

    CorpusLink(CorpusLink const&)            = delete;
    CorpusLink& operator=(CorpusLink const&) = delete;

    Stack stack;

    std::size_t transmitted{0};
    std::size_t bytesTransmitted{0};

    SendAccount<Stack> sent{};
    Reactions<Stack>   reactions{};

    bool sink(Kvasir::Net::Packet<Traits>&& frame) {
        requireWellFormed(frame.data(), stack.host.mac);
        reactions.sent(frame.data());
        sent.saw(frame.data());
        ++transmitted;
        bytesTransmitted += frame.size();
        return true;
    }

    void receive(std::span<std::byte> frame) {
        reactions.begin(frame, stack);
        receiveAccounted(stack, frame, FuzzClock::now());
        reactions.end(stack);
        sent.check(stack);
    }

    void tick(std::chrono::milliseconds by) {
        FuzzClock::advance(by);
        stack.serviceFast(FuzzClock::now());
        stack.serviceSlow(FuzzClock::now());
        sent.check(stack);
    }
};

// Steer input that is not already an IP frame into the protocol a target is
// about, and leave input that IS one alone.
//
// The steering exists so a target reaches its protocol from arbitrary bytes:
// without it, a mutation that clobbers the ethertype spends the rest of the run
// in the "unknown ethertype, ignore" path. But applying it unconditionally
// destroys a corpus seed that already carries a perfectly good frame - forcing
// IPv6 onto a captured IPv4 datagram makes it garbage, which is the other half
// of why the corpus was not being used.
//
// Returns true when the frame was left as it was.
[[nodiscard]] inline bool alreadyIp(std::span<std::byte const> frame) {
    if(frame.size() < 14) { return false; }
    auto const etherType = static_cast<std::uint16_t>(
      (std::to_integer<std::uint16_t>(frame[12]) << 8) | std::to_integer<std::uint16_t>(frame[13]));
    return etherType == 0x0800 || etherType == 0x86dd;
}

}   // namespace NetFuzz

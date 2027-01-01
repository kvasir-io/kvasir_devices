#pragma once
#include "kvasir/Net/Check.hpp"
#include "kvasir/Net/Checksum.hpp"
#include "kvasir/Net/Endian.hpp"
#include "kvasir/Net/EphemeralPort.hpp"
#include "kvasir/Net/FaultInjection.hpp"
#include "kvasir/Net/Host.hpp"
#include "kvasir/Net/Hot.hpp"
#include "kvasir/Net/IpAddr.hpp"
#include "kvasir/Net/Ipv4.hpp"
#include "kvasir/Net/Isn.hpp"
#include "kvasir/Net/L3.hpp"
#include "kvasir/Net/NetTraits.hpp"
#include "kvasir/Net/TcpBacklog.hpp"
#include "kvasir/Net/TcpCongestion.hpp"
#include "kvasir/Net/TcpConnection.hpp"
#include "kvasir/Net/TcpOptions.hpp"
#include "kvasir/Net/TcpOutOfOrder.hpp"
#include "kvasir/Net/TcpSack.hpp"
#include "kvasir/Net/TcpTypes.hpp"
#include "kvasir/Net/TokenBucket.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <span>
#include <utility>

namespace Kvasir::Net {

// ---------------------------------------------------------------------------
// A deliberately compact but functionally complete TCP (RFC 793) running in
// software over MACRAW.
//
// This file is the ENGINE: the state machine, the receive and transmit paths,
// congestion control, the option codecs and the timers. The connection record
// it drives is in TcpConnection.hpp, and the vocabulary both share is in
// TcpTypes.hpp. Three sets of static helpers the engine calls as its own
// members live in headers of their own and are private bases of `Tcp`: the
// option codec (TcpOptions.hpp), the sender's SACK scoreboard (TcpSack.hpp),
// and the congestion-window, MSS and RTO arithmetic (TcpCongestion.hpp). The
// out-of-order receive cache is a member, from TcpOutOfOrder.hpp.
//
// What is implemented:
//   * options: MSS, window scale (RFC 7323 s2), timestamps (RFC 7323 s3-5),
//     SACK (RFC 2018). Each of the three optional ones is a compile-time
//     switch in `TcpFeatures` and costs nothing at all when off.
//   * out-of-order receive into a shared pool of blocks, so a single loss does
//     not force the peer to resend everything behind it
//   * congestion control per RFC 5681 - slow start, congestion avoidance,
//     NewReno fast recovery - and RFC 6675 pipe-based recovery when SACK is
//     negotiated
//   * RFC 6298 RTO estimation with Karn's algorithm, replaced by timestamp
//     echo when the option is in use
//   * RFC 5961 blind-attack defences, RFC 6528 keyed initial sequence numbers,
//     RFC 1122 s4.2.2.17 persist timer
//   * a listen backlog apart from the connection pool (TcpBacklog.hpp, RFC
//     4987 s3.5), and TIME-WAIT kept against RSTs (RFC 1337) and reopened
//     only by a provably newer SYN (RFC 6191)
//
// Simplifications that remain:
//   * loss is declared from duplicate ACKs (RFC 5681) rather than from the
//     scoreboard (RFC 6675 IsLost); SACK informs *what* to retransmit, not
//     *when* to start
//   * no D-SACK, no Eifel/F-RTO spurious-retransmission undo
// ---------------------------------------------------------------------------

// Every size comes from Traits. The table sizes and the two ring sizes were
// once template parameters defaulted from it - never passed by
// anyone, and an override would have desynchronised the window arithmetic,
// which read Traits::tcpRxBytes directly.
template<ClockLike Clock, NetTraitsLike Traits = DefaultNetTraits>
struct Tcp
  : private TcpOptions<Clock, Traits>
  , private TcpSack<Clock, Traits>
  , private TcpCongestion<Clock, Traits> {
    using time_point = typename Clock::time_point;
    using Conn       = TcpConnection<Clock, Traits>;

    struct Listener {
        std::uint16_t port{};
        bool          active{false};
        // What connections accepted here are for. A command or admin port
        // takes `service` and its connections take no place among those that
        // reserve from the shared arena; a port that carries a stream takes `bulk` and keeps its
        // guaranteed block. See TcpConnection::reserveBuffers.
        PortClass portClass{PortClass::bulk};
    };

    using SackBlock = TcpSackBlock;

    // The helper bases (see the top of this file). Each is empty and holds
    // only static functions; a using-declaration below names every one the
    // engine calls, so a call reads like a member call and its definition is
    // one search away.
    using Options    = TcpOptions<Clock, Traits>;
    using Sack       = TcpSack<Clock, Traits>;
    using Congestion = TcpCongestion<Clock, Traits>;

    // The parsed segment, and the most SACK blocks one carries: TcpOptions.hpp.
    using Options::maxSackBlocks;
    using Seg = typename Options::Seg;

    static constexpr std::size_t connectionCount = Traits::tcpConnections;

    std::array<Conn, Traits::tcpConnections>   conns{};
    std::array<Listener, Traits::tcpListeners> listeners{};

    // Inbound handshakes that have not completed (TcpBacklog.hpp): a SYN
    // takes one of these, a slot of `conns` only once its ACK arrives.
    using HalfOpen = TcpHalfOpen<Clock>;
    TcpBacklog<Clock, Traits::tcpBacklog> backlog{};

    // Arena occupancy, and how much of it belongs to each port class.
    //
    // This is what decides whether splitting the arena by class is worth
    // doing. Service connections already take no place, so segregating them
    // only pays if the main arena can then SHRINK by what they hold - and that
    // is a number to measure, not to argue about. `peak` is the arena's own
    // high-water mark; the per-class figures are instantaneous, because a
    // block is attributable to a class only through the connection holding it.
    struct ArenaUsage {
        std::size_t blocks{};
        std::size_t free{};   // blocks no ring holds now
        std::size_t owed{};   // of those, promised to reserving connections (BufferArena::owed)
        std::size_t peak{};
        std::size_t bulkPeak{};
        std::size_t servicePeak{};
    };

    [[nodiscard]] ArenaUsage arenaUsage() const {
        return ArenaUsage{.blocks      = Conn::Arena::blockCount,
                          .free        = arena_.available(),
                          .owed        = arena_.owed(),
                          .peak        = arena_.peakInUse(),
                          .bulkPeak    = peakValue(bulkPeak_),
                          .servicePeak = peakValue(servicePeak_)};
    }

    static constexpr std::size_t peakValue(std::size_t value) { return value; }

    template<std::uint8_t Tag>
    static constexpr std::size_t peakValue(AbsentMetric<Tag>) {
        return 0;
    }

    // Sampled from the poll loop rather than when the metrics are read.
    //
    // Reading them at metrics time reports service occupancy as zero every
    // time, and does so convincingly: the connection being sampled is the
    // admin connection itself, and its reply is still sitting in the command
    // writer's buffer, not yet in a tx ring. The poll loop runs while replies
    // are actually queued, so it sees what the sampler never can.
    void noteArenaPeaks() {
        if constexpr(Traits::tcpSharedArena && Traits::tcpArenaClassAccounting) {
            std::size_t bulk    = 0;
            std::size_t service = 0;
            for(auto const& connection : conns) {
                if(connection.state == TcpState::closed) { continue; }
                auto const held = connection.arenaBlocksHeld();
                if(connection.portClass == PortClass::service) {
                    service += held;
                } else {
                    bulk += held;
                }
            }
            if(bulk > bulkPeak_) { bulkPeak_ = bulk; }
            if(service > servicePeak_) { servicePeak_ = service; }
        }
    }

    Tcp(HostContext<Traits>& host,
        L3<Clock,
           Traits>&          layer3)
      : host_{host}
      , l3_{layer3} {}

    // ---- application-facing entry points ----------------------------------

    // Dropping the result leaks the pool slot it took: nothing else can reach
    // that connection to close or release it.
    [[nodiscard]] Conn* connect(IpAddr                    ipAddr,
                                std::uint16_t             port,
                                time_point                now,
                                PortClass                 which   = PortClass::bulk,
                                std::chrono::milliseconds timeout = std::chrono::milliseconds{0}) {
        // An OPEN to an address that is no host's is refused (L3::mayBePeer), before it costs a connection.
        if(!l3().mayBePeer(ipAddr)) { return nullptr; }
        // So is one this host has no address to open from (RFC 1122 section 3.2.1.3: a datagram leaves from one of
        // the host's own addresses): no IPv4 address before the lease or after it ended, no IPv6 address for the
        // destination's scope while the link-local one is under test. The address is chosen once, before the first
        // SYN (RFC 1122 section 4.2.3.7), and kept - and 0.0.0.0 or :: is none to keep: the IP layer refuses every
        // segment from it, and an address that comes later is not the connection's (over IPv4 followAddress ends
        // it, over IPv6 the answers find no connection). The caller asks again once there is one.
        if(!host().hasSourceFor(ipAddr)) { return nullptr; }
        // And one to port 0 (RFC 6335 section 6): its answers are dropped (noConnection), it could never open.
        if(port == 0) { return nullptr; }
        IpAddr const local = host().sourceFor(ipAddr);
        if(!arenaTakesOneMore(which, now)) {
            ++host().stats.tcpArenaRefused;
            return nullptr;
        }
        Conn* connection = alloc(now, false);
        if(connection == nullptr) { return nullptr; }
        if(timeout.count() != 0) { connection->connectDeadline = now + timeout; }
        connection->portClass = which;
        connection->used      = true;
        connection->isServer  = false;
        connection->openedAt  = now;
        connection->lastHeard = now;
        noteReceiving(*connection, now);
        connection->lastProgress = now;
        connection->state        = TcpState::synSent;
        connection->remoteIp     = ipAddr;
        connection->setLocalIp(local);
        connection->remotePort = port;
        connection->localPort  = nextEphemeral();
        connection->iss        = Seq{genIss(connection->localIp(),
                                            connection->localPort,
                                            connection->remoteIp,
                                            connection->remotePort,
                                            now)};
        connection->sndUna     = connection->iss;
        connection->sndNxt     = connection->iss;
        connection->sndMax     = connection->iss;
        connection->mss        = defaultMss(*connection);   // until the SYN-ACK says
        initTimestampOffset(*connection);
        // The SYN is timed (sampleHandshake).
        startRttTiming(*connection, connection->iss + 1U, now);
        ++connection->sndNxt;   // SYN consumes one sequence number
        armRtoFresh(*connection, now);
        (void)sendOwedControl(*connection, now);
        return connection;
    }

    bool listen(std::uint16_t port,
                PortClass     which = PortClass::bulk) {
        if(findListener(port) != nullptr) { return true; }   // already listening
        for(auto& listener : listeners) {
            if(!listener.active) {
                listener.active    = true;
                listener.port      = port;
                listener.portClass = which;
                // Where the floor has them to spare: rings grow down to it.
                if constexpr(Traits::tcpArenaFloor >= 2) {
                    if(which == PortClass::service) { arena_.keepPair(); }
                }
                return true;
            }
        }
        return false;
    }

    // Whether one more connection may take an arena reservation.
    //
    // The cap is what lets the arena be smaller than `connections x 2 x
    // reserved`. Counting live reservations rather than tracking a quota means
    // a closed connection gives its place back automatically. Only a TAKEN
    // reservation counts (TcpConnection::holdsReservation): a connection's
    // rings start with none, so an open in SYN-SENT or SYN-RECEIVED, and the
    // connection asking at its third leg, take no place. Counting the
    // reservation the rings used to start with, two unanswered opens kept an
    // established connection out for the 243 s of their retries, and the third
    // leg found one place fewer than the service pass after it.
    [[nodiscard]] bool mayReserve() const {
        if constexpr(!Traits::tcpSharedArena) {
            return true;
        } else {
            std::size_t reserving = 0;
            for(auto const& connection : conns) {
                if(connection.holdsReservation()) { ++reserving; }
            }
            return reserving < Traits::tcpArenaReservingConnections;
        }
    }

    // Whether the arena has a block for either ring of one more connection: a peer is let in only where it can be
    // answered. Rings grow down to the floor and what is owed, so with everything they may borrow in the hands of
    // connections nobody reads there is a pair for every reserving place and for every two blocks of the floor. Taken
    // all the same, a connection past those held nothing, offered a window of nothing and had no room for an answer,
    // until one of the others was read or closed. Said of the moment it opens: one past the reserving places that
    // says nothing holds nothing, and may find the blocks gone once it asks.
    //
    // The last pair is the service class's (BufferArena::keepPair).
    [[nodiscard]] bool arenaTakesOneMore([[maybe_unused]] PortClass  which,
                                         [[maybe_unused]] time_point now) const {
        if constexpr(Traits::tcpArenaPromised == 0) {
            return true;
        } else {
            std::size_t const spare = arena_.available();
            if(which == PortClass::service && arena_.kept() == 2) { return spare >= 2; }
            // A place: free, its blocks among those owed, or a stopped connection's (yieldPlace) and with it its blocks.
            if(which == PortClass::bulk) {
                if(mayReserve()) { return spare >= arena_.kept() + 2; }
                if(std::ranges::any_of(conns,
                                       [&](Conn const& connection) {
                                           return connection.holdsReservation()
                                               && peerStopped(connection, now);
                                       }))
                {
                    return true;
                }
            }
            return spare >= arena_.owed() + arena_.kept() + 2;
        }
    }

    // What a connection arriving on `port` should be classed as.
    [[nodiscard]] PortClass classOfListener(std::uint16_t port) const {
        auto const* listener = findListener(port);
        return listener == nullptr ? PortClass::bulk : listener->portClass;
    }

    // Hand out the next newly-established inbound connection for `port`. The
    // slot is marked accepted whether or not the caller keeps the pointer, so
    // dropping it strands the connection until it times out.
    [[nodiscard]] [[NET_HOT]] Conn* accept(std::uint16_t port) {
        // Every listening service asks on every pass, and almost always for
        // nothing: skip the sweep until a handshake completes (see
        // acceptPending_).
        if(!acceptPending_) { return nullptr; }
        bool otherPorts = false;
        for(auto& connection : conns) {
            if(connection.used && connection.isServer && !connection.accepted
               && (connection.state == TcpState::established
                   || connection.state == TcpState::closeWait))
            {
                if(connection.localPort == port) {
                    connection.accepted = true;
                    return &connection;
                }
                otherPorts = true;
            }
        }
        acceptPending_ = otherPorts;
        return nullptr;
    }

    // The link is gone: every connection with it. No RST - there is nobody
    // to send it to - and no FIN handshake that would sit in FIN_WAIT_1
    // retransmitting for thirty seconds into a dead link, which is what
    // closing them politely did. Accepted connections
    // keep their slot until the application releases its handle, and report
    // aborted(); everything else is reclaimed at once.
    void abortAll(time_point now) {
        for(auto& connection : conns) {
            if(connection.state == TcpState::closed) { continue; }
            abort(connection, now, /*tellPeer=*/false, TcpCloseReason::linkLost);
        }
        backlog.clear();
    }

    void release(Conn* connection) {
        if(connection == nullptr) { return; }
        // What the peer sent is lost, and it is told: RFC 9293 section 3.6.1, "if such a host issues a CLOSE call while
        // received data is still pending in the TCP connection [...] SHOULD send a RST to show that data was lost"
        // (SHLD-3). With nothing of ours on the way the next service pass sends it, and the slot is free. An answer
        // that is goes first, a peer may throw it away at a reset (section 3.10.7.4): the reset waits until our FIN is
        // acknowledged (processSynchronized) - Linux sends it here and throws away what it has not sent (tcp.c,
        // __tcp_close). Not once both sides have said their FIN: section 3.10.5 has no reset there.
        bool const lost
          = connection->available() != 0 && !connection->abortRequested
         && (canReceive(connection->state) || connection->state == TcpState::closeWait);
        connection->resetOwed = lost;
        if(lost && connection->tx.empty()) {
            ++host().stats.tcpUnreadResets;
            connection->abortRequested = true;
        } else if(connection->state == TcpState::established
                  || connection->state == TcpState::closeWait)
        {
            connection->close();   // be polite if still open
        } else if(connection->state == TcpState::synSent
                  || connection->state == TcpState::synReceived)
        {
            // Nobody is waiting for a graceful close of a handshake that has
            // not completed; a released handle used to leave the handshake
            // running to its retry budget.
            connection->abortRequested = true;
        }
        if(connection->state == TcpState::closed) { connection->resetState(); }
        connection->used = false;   // engine reclaims once fully closed
        // Nothing is read or written through it again: no reservation either, and nothing kept to be read. (A slot
        // that is closed was emptied by its reset above, and its next connection starts with all of the room.)
        connection->finishReservations();
        if(connection->state != TcpState::closed) { connection->stopReading(); }
    }

    // The out-of-order cache, to be looked at: what is parked, and what a SACK block reported (a test holds the stack
    // to keeping reported data until rcvNxt passes it, RFC 2018 section 8).
    [[nodiscard]] auto const& outOfOrder() const { return ooo_; }

    // ---- receive path ------------------------------------------------------

    // For a ring of two frames (noteLook). A frame of any kind came in: what is not a segment as well was offered no
    // room by anybody.
    void noteFrame() {
        if constexpr(smallRing) { ++look_.frames; }
    }

    // The driver stopped reading, its time was up, and there are frames in the link's ring yet.
    void ringLeftUnread() {
        if constexpr(smallRing) { look_.leftUnread = true; }
    }

    // `owner` is the pool packet the frame arrived in, when the driver handed
    // one over. It lets a large in-order segment be kept rather than copied -
    // see HybridRxQueue. Passing null is always safe: everything is copied.
    [[NET_HOT]] void onSegment(L4In const&     pkt,
                               time_point      now,
                               Packet<Traits>* owner) {
        rxOwner_ = owner;
        onSegment(pkt, now);
        rxOwner_ = nullptr;
    }

    [[NET_HOT]] void onSegment(L4In const& pkt,
                               time_point  now) {
        if constexpr(smallRing) { ++look_.segments; }
        // TCP is a UNICAST protocol. RFC 1122 section 4.2.3.10.
        //
        // The IP layer accepts broadcast and multicast on purpose - ARP, DHCP,
        // IGMP, mDNS and NDP all depend on it - and TCP never asked. So ONE
        // broadcast SYN made every device on the subnet burn a connection slot
        // and answer with a SYN-ACK, and one broadcast segment to a closed
        // port made every device emit an RST at whatever source address was in
        // the header: a reflector with an amplification factor equal to the
        // number of devices on the segment, needing no spoofing to exhaust
        // every connection pool at once. ICMP echo has always checked this
        // (it is the smurf defence); the primitive existed and TCP did not use
        // it.
        if(!host().isOurUnicast(pkt.dst)) {
            ++host().stats.framesDroppedNotForUs;
            return;
        }
        // And it comes from one host: RFC 9293 section 3.9.2.3, "An incoming SYN with an invalid source address
        // MUST be ignored either by TCP or by the IP layer" (MUST-63). The IP layers refuse groups, broadcast
        // addresses, our own - and the unspecified address with a unicast destination (Ipv4Layer::fromNowhereAllowed,
        // Ipv6Layer::receive).

        // verify checksum (received checksum field included -> 0 if valid)
        if(l4ChecksumIp(pkt.src,
                        pkt.dst,
                        std::to_underlying(IpProto::tcp),
                        std::span<std::byte const>{pkt.payload.data(), pkt.payload.size()})
           != 0)
        {
            // Counted: a marginal PHY otherwise shows frames_received climbing,
            // every drop counter at zero, and TCP simply not working.
            ++host().stats.framesDroppedChecksum;
            return;
        }

        auto parsed = parse(host(), pkt.payload);
        if(!parsed) { return; }   // counted in parse
        ++host().stats.tcpSegmentsChecked;
        Seg& segment = *parsed;

        Conn* connection = find(pkt.dst, segment.dport, pkt.src, segment.sport);
        if(connection != nullptr) {
            process(*connection, segment, now);
            return;
        }
        // One not answered yet is to its peer as if there were none: LISTEN takes what comes from there, but for a reset
        // that ends it.
        if(HalfOpen* half = backlog.find(pkt.dst, segment.dport, pkt.src, segment.sport);
           half != nullptr && (!half->synAckUnsent || (segment.flags & tcp_flag::rst) != 0))
        {
            processHalfOpen(*half, segment, now);
            return;
        }

        noConnection(pkt, segment, now);
    }

    // A segment for no connection and no handshake: a SYN to a listener, a stray, a probe. Out of the per-segment
    // onSegment (NET_COLD, Hot.hpp), as passiveOpen is.
    [[NET_COLD]] void noConnection(L4In const& pkt,
                                   Seg const&  segment,
                                   time_point  now) {
        // Port 0 is reserved (RFC 6335 section 6): no listener, connection or handshake has it - connect() opens none
        // to it, and a SYN from it makes none - and an answer, a reset for no connection or a SYN-ACK, went to port
        // 0, which no host's stack takes. Dropped unanswered, whatever the flags, a reset too. Linux answers both
        // (tcp_ipv4.c: tcp_v4_rcv takes no notice of the ports before its socket lookup, tcp_v4_send_reset swaps
        // them): a deliberate departure, Tcp.md.
        if(segment.sport == 0 || segment.dport == 0) {
            ++host().stats.tcpPortZeroDropped;
            return;
        }

        // RFC 9293 section 3.10.7.2, LISTEN: "first check for a RST" - one
        // is ignored. A SYN|FIN is discarded for the same reason Linux does
        // it: it is a probe, not a connection attempt, and a FIN on a SYN
        // would leave RCV.NXT one short of the sequence the peer continues
        // from. Either flavour used to take a connection slot and reflect a
        // SYN-ACK to whatever source was on it.
        if((segment.flags & tcp_flag::syn) && !(segment.flags & tcp_flag::ack)) {
            if(segment.flags & (tcp_flag::rst | tcp_flag::fin)) {
                ++host().stats.tcpBadFlagsDropped;
                return;   // never answered, whether or not anything listens
            }
            if(hasListener(segment.dport)) {
                passiveOpen(pkt.dst, pkt.src, segment, now);
                return;
            }
        }

        // RFC 793 (SEGMENT ARRIVES, LISTEN state), fourth case: a segment that
        // carries neither SYN, RST nor ACK cannot be a valid part of any
        // connection, and a listening port must simply drop it. Answering with
        // a reset - which is what happens if this falls through to the line
        // below - is the deviation nmap reports as `T2(R=Y)`.
        //
        // Closed ports are different: there a reset is the correct answer, and
        // it is what tells a client "nobody is listening" straight away instead
        // of making it wait for a timeout.
        bool const noControlBits
          = (segment.flags & (tcp_flag::syn | tcp_flag::rst | tcp_flag::ack)) == 0;
        if(noControlBits && hasListener(segment.dport)) {
            ++host().stats.tcpBadFlagsDropped;
            return;
        }

        // For no connection, no handshake and no listener: answered with a reset, unless it is one.
        ++host().stats.tcpDroppedNoConnection;
        if(!(segment.flags & tcp_flag::rst)) {
            // Budgeted: a RST per unmatched segment, from any source, at line
            // rate, is a reply an attacker chooses the recipient of.
            if(!resetBudgeted(pkt.dst, pkt.src, now)) { return; }
            sendRst(pkt.dst, pkt.src, segment, now);
        }
    }

    // ---- periodic service --------------------------------------------------

    // The IPv4 address went - a DHCP NAK or an expired lease (RFC 2131 section 4.4.5: the client "MUST ... stop
    // using the address"), or another address took its place - under connections opened on it: each one ends, and
    // the application is told why (addressLost). Kept, they went on sending from 0.0.0.0, or from an address the
    // host no longer holds (RFC 1122 section 4.2.3.7: every segment leaves from the connection's own address), until
    // their retransmissions gave up. No reset: there is no address left to send it from.
    //
    // The same for an IPv6 address that became invalid - a DHCPv6 lease withdrawn, expired or replaced, a SLAAC
    // address whose valid lifetime is over (RFC 4862 section 5.5.4: "An invalid address MUST NOT be used as a source
    // address in outgoing communications"). A deprecated address is still one of ours, and "SHOULD continue to be
    // used as a source address in existing communications" (same section): its connections stay. And a handshake
    // waiting in the backlog on an address that went is dropped too, or its SYN-ACK retransmissions and the reset
    // at their end would leave from it.
    void followAddress(time_point now) {
        if(host().ip == addressSeen_ && host().v6AddressesLost == v6LostSeen_) { return; }
        addressSeen_ = host().ip;
        v6LostSeen_  = host().v6AddressesLost;
        for(auto& connection : conns) {
            if(connection.state == TcpState::closed || holdsLocal(connection.localIp())) {
                continue;
            }
            ++host().stats.tcpAddressLost;
            abort(connection, now, /*tellPeer=*/false, TcpCloseReason::addressLost);
        }
        for(HalfOpen& half : backlog.entries) {
            if(!half.active || holdsLocal(half.localIp())) { continue; }
            ++host().stats.tcpAddressLost;
            half.active = false;
        }
    }

    // Is `local`, the address a connection is on, still the host's? Over IPv4 the one address it has; over IPv6
    // any of its unicast addresses, deprecated ones included.
    [[nodiscard]] bool holdsLocal(IpAddr const& local) const {
        if(local.isV4()) { return local.v4() == host().ip; }
        return host().isOurUnicast(local);
    }

    // The segments sent from here on are full-size again: the size on trial once the smaller one got through
    // (suspectBlackHole), or the size black-hole detection halved an interval ago (fullSizeLost). The first ACK past
    // a small segment's worth of them keeps the size (fullSizeCarried); a timeout first takes it back (fullSizeLost).
    // Not while a loss is being repaired: what goes again there is no experiment, and a trial's repair at the
    // smaller size has to get through first - the next pass looks again.
    void tryFullSegment(Conn& connection) {
        std::uint16_t const full
          = connection.mssOnTrial != 0 ? connection.mssOnTrial : connection.mssFull;
        if(full <= connection.mss) {
            if(connection.mssFull <= connection.mss) { connection.mssFull = 0; }
            connection.mssOnTrial    = 0;
            connection.mssTrialFails = 0;
            connection.mssProbeAt.clear();
            return;
        }
        bool const sending
          = connection.state == TcpState::established || connection.state == TcpState::closeWait;
        if(!sending || connection.fastRecovery || connection.rtoRecovery) { return; }
        connection.mssProbeAt.clear();
        connection.mssProbeFallback = connection.mss;
        connection.mssProbeSeq      = connection.sndNxt;
        connection.mss              = full;
        connection.mssProbing       = true;
        ++host().stats.tcpMssProbes;
    }

    // A full-size segment tried (tryFullSegment) was acknowledged: the size stays. A trial ends there, nothing
    // halved; a halving kept before it keeps its own try an interval later.
    [[NET_COLD]] void fullSizeCarried(Conn&      connection,
                                      time_point now) {
        connection.mssProbing    = false;
        connection.mssOnTrial    = 0;
        connection.mssTrialFails = 0;
        if(connection.mssFull <= connection.mss) {
            connection.mssFull = 0;
        } else {
            connection.mssProbeAt = now + Traits::tcpMssProbeInterval;
        }
        ++host().stats.tcpMssRestored;
    }

    // A full-size segment tried reported held by a SACK block (RFC 2018): one that starts where the full-size segments
    // began, or past it, and holds more than a smaller segment does. The path carried it - however the one before it
    // fared: RFC 4821 section 6.1 has the SACK scoreboard "distinguish between the isolated loss of just a probe and
    // other losses", and a full size lost to random loss is often followed by one that arrives.
    [[NET_COLD]] void fullSizeSacked(Conn&      connection,
                                     Seg const& segment,
                                     time_point now) {
        for(std::size_t i = 0; i < segment.sackN; ++i) {
            auto const& block = segment.sack[i];
            if(seqGeq(block.left, connection.mssProbeSeq)
               && seqLeq(block.right, highestSent(connection))
               && block.right - block.left > connection.mssProbeFallback)
            {
                fullSizeCarried(connection, now);
                return;
            }
        }
    }

    // Black-hole detection (the idea behind RFC 4821; RFC 8899 section 4.3). Reacting to ICMP "fragmentation needed"
    // only helps when that message arrives, and on the open internet it is filtered often enough that relying on it
    // is a mistake: the handshake completes, then every full-size segment vanishes and the connection retransmits the
    // same too-large packet until it gives up. But three timeouts in a row (blackHoleRetries) are no evidence about
    // the size: one segment and its acknowledgement cross a path that loses 20 % each way in 64 % of the rounds, and
    // after a timeout one segment is all that is in flight (RFC 5681 section 3.1) - a halving at once came 67 times in
    // 20 simulated transfers of 150 kB (test_sim_tcp, randomLossHalvesNothing: 1448 -> 718 -> 353 ...), each smaller
    // size more rounds with the same odds. So the size is put on trial: what goes again goes at half the size, and
    // once that got through (the repair after the timeout is over) a full-size segment is tried (tryFullSegment). An
    // acknowledgement past it, or a SACK block of it (fullSizeSacked), ends the trial; the halving is kept only when
    // blackHoleRetries tries in a row time out, each after the smaller size got through (fullSizeLost): RFC 8899's
    // MAX_PROBES, 3, for "robustness to isolated packet loss" (section 5.1.2), and Linux v6.12's
    // tcp_mtup_probe_failed (tcp_input.c) takes a probe as failed only where what went before it was acknowledged and
    // the probe was not. (Linux's timeout path, tcp_mtu_probing in tcp_timer.c, lowers the size at once, but only
    // with net.ipv4.tcp_mtu_probing set: tcp_sk_init in tcp_ipv4.c leaves it 0.) Nothing new while a trial runs: an
    // outage of the smaller size too is no news about the size.
    [[NET_COLD]] void suspectBlackHole(Conn&      connection,
                                       time_point now) {
        if(connection.mssOnTrial != 0) { return; }
        connection.mssOnTrial    = connection.mss;
        connection.mssTrialFails = 0;
        connection.mss
          = std::max<std::uint16_t>(static_cast<std::uint16_t>(connection.mss / 2), minProbeMss);
        connection.mssProbeAt = now;
        ++host().stats.tcpMssTrials;
    }

    // A full-size segment tried timed out: back to the smaller size at once - not after three more timeouts. On
    // trial, the blackHoleRetries-th such try in a row keeps the halving (suspectBlackHole), and the one before it
    // has the next try come once the smaller size got through again. A kept halving tries the full size again an
    // interval later.
    [[NET_COLD]] void fullSizeLost(Conn&      connection,
                                   time_point now) {
        connection.mss        = connection.mssProbeFallback;
        connection.mssProbing = false;
        // What timed out was sent before the try: a smaller segment lost, no word on the full size - it goes again
        // once the repair is through. Linux v6.12 (tcp_input.c, tcp_fastretrans_alert) takes a probe as failed
        // only "tp->snd_una == tp->mtu_probe.probe_seq_start".
        if(seqLt(connection.sndUna, connection.mssProbeSeq)) {
            connection.mssProbeAt = now;
            return;
        }
        connection.mssProbeAt = now + Traits::tcpMssProbeInterval;
        if(connection.mssOnTrial == 0) { return; }
        if(++connection.mssTrialFails < blackHoleRetries) {
            connection.mssProbeAt = now;
            return;
        }
        // The size to go back to once the path carries it again: the largest it was, over several halvings.
        if constexpr(Traits::tcpMssProbeInterval.count() != 0) {
            connection.mssFull = std::max(connection.mssFull, connection.mssOnTrial);
        } else {
            connection.mssFull = 0;
            connection.mssProbeAt.clear();
        }
        connection.mssOnTrial    = 0;
        connection.mssTrialFails = 0;
        ++host().stats.tcpPathMtuReductions;
    }

    // A router lowered the link's MTU under open IPv6 connections (an advertisement, Slaac::onLinkMtu): what they
    // send from now on fits it, as after a Packet Too Big (onPathMtu). linkMss() was read at the SYN only, and every
    // full segment of an older connection went out as two fragments for as long as it lasted. Never larger again
    // from here: a link forgotten (the next one, nothing said) is no news that the path grew.
    void followLinkMtu() {
        if(host().v6LinkMtu == linkMtuSeen_) { return; }
        linkMtuSeen_ = host().v6LinkMtu;
        for(auto& connection : conns) {
            if(connection.state == TcpState::closed || !connection.remoteIp.isV6()) { continue; }
            connection.mss        = std::min(connection.mss, linkMss(connection.remoteIp));
            connection.mssFull    = std::min(connection.mssFull, linkMss(connection.remoteIp));
            connection.mssOnTrial = std::min(connection.mssOnTrial, linkMss(connection.remoteIp));
        }
    }

    // A path MTU was learned for a host (PathMtuCache.hpp): by a report that quoted one connection - onPathMtu has
    // shrunk that one - or a UDP datagram. RFC 1191 section 6.4: "The TCP layer must track the PMTU for the
    // destination of a connection; it should not send datagrams that would be larger than this." Every connection to
    // that host follows; the others sent each full segment in fragments until the entry aged out, and one fragment
    // lost was the segment lost. Nothing is sent again here: that is for "the specific connection specified by the
    // Datagram Too Big message" alone (same section). Never larger again, as in followLinkMtu.
    void followPathMtu(time_point now) {
        std::uint16_t const revision = l3().pathMtuRevision();
        if(revision == pathMtuSeen_) { return; }
        pathMtuSeen_ = revision;
        for(auto& connection : conns) {
            if(connection.state == TcpState::closed) { continue; }
            std::uint16_t const fits = pathMss(connection.remoteIp, now);
            connection.mss           = std::min(connection.mss, fits);
            connection.mssFull       = std::min(connection.mssFull, fits);
            connection.mssOnTrial    = std::min(connection.mssOnTrial, fits);
        }
    }

    void service(time_point now) {
        noteArenaPeaks();
        followAddress(now);   // first: nothing below sends from an address that went
        serviceBacklog(now);
        followLinkMtu();
        followPathMtu(now);
        countReceivers(now);
        chooseWhoHasLess();
        if(turnsAreTaken()) { giveTurns(now); }
        // Every connection once, from the one behind the last that sent data (nextToSend_).
        std::size_t next = nextToSend_;
        for(std::size_t unvisited = conns.size(); unvisited != 0; --unvisited) {
            Conn& connection = conns[next];
            next             = next + 1 == conns.size() ? 0 : next + 1;
            if(connection.state == TcpState::closed) {
                // Once, when the application has let go. Resetting every idle
                // slot on every pass was 40 % of an idle pass with 20 slots
                // (4 memsets and 2 queue sweeps each; PC samples).
                if(!connection.used && !connection.pristine) { connection.resetState(); }
                continue;
            }
            if(connection.state == TcpState::timeWait) {
                if(connection.timeWaitDeadline.reached(now)) {
                    connection.closeReason = TcpCloseReason::peerFin;
                    toClosed(connection);
                } else {
                    sendDueAck(connection, now);
                }
                continue;
            }
            // The application asked for an abort: RST now, whatever state.
            if(connection.abortRequested) {
                connection.abortRequested = false;
                abort(connection, now, /*tellPeer=*/true, TcpCloseReason::userAbort);
                continue;
            }
            // connect() with a deadline: give up on a SYN nobody answers
            // sooner than the retransmission budget would.
            if(connection.state == TcpState::synSent && connection.connectDeadline.reached(now)) {
                abort(connection, now, /*tellPeer=*/false, TcpCloseReason::connectTimeout);
                continue;
            }
            // FIN_WAIT_2: the peer acknowledged our FIN and owes us its own.
            // If it never arrives the slot is ours to reclaim - see
            // onFinAcked for why nothing else can.
            //
            // No `continue` after the check: the peer may still be sending
            // to us in FIN_WAIT_2 (half-close), and the receive-side duties
            // below - the delayed ACK, the window update - have to run. The
            // early exit here is what left a half-closed receiver silent once
            // its window filled.
            // The full size again (tryFullSegment): with a size on trial as soon as the repair is through
            // (suspectBlackHole and fullSizeLost set the time to now), an interval after a halving that was kept.
            if(connection.mssProbeAt.reached(now)) { tryFullSegment(connection); }
            if(connection.state == TcpState::finWait2) {
                if(connection.timeWaitDeadline.reached(now)) {
                    ++host().stats.tcpFinWait2Timeouts;
                    abort(connection, now, /*tellPeer=*/true, TcpCloseReason::finWait2);
                    continue;
                }
            }
            if(connection.controlOwed && !host().stagingFull() && sendOwedControl(connection, now))
            {
                continue;
            }
            if(connection.repairOwed && !host().stagingFull()) { resumeRepair(connection, now); }
            if constexpr(Traits::tcpLossProbe) {
                // The probe's timer is never later than the retransmission timer and is looked at first: where
                // both are due the probe goes, and the timer starts afresh behind it (RFC 8985 section 7.3).
                if(connection.probe.at.reached(now) && sendLossProbe(connection, now)) { continue; }
                // What lies below the peer's report has stood for a reordering window (section 6.2, step 5). Where no
                // segment left for it - no hole stands any more, the repair behind a timeout goes on, the link took
                // none - the pass goes on: an acknowledgement owed is due now, and the retransmission timer runs while
                // the link takes nothing (test_tcp_loss_probe).
                if(connection.probe.reorderAt.reached(now) && detectLossByTime(connection, now)) {
                    continue;
                }
                // A hole's retransmission has had its time too (figure 1, event 7).
                if(connection.probe.holeLostAt.reached(now)
                   && detectLostRetransmission(connection, now))
                {
                    continue;
                }
            }
            if(connection.rtoRunning && now >= connection.rtoDeadline) {
                retransmit(connection, now);
                continue;   // give recovery a tick before sending anything new
            }
            bool const sending = connection.state == TcpState::established
                              || connection.state == TcpState::closeWait;
            if(sending) {
                if(!withinUserTimeout(connection, now)) { continue; }   // stuck; slot reclaimed
                if(!keepalive(connection, now)) { continue; }   // peer is gone; slot reclaimed
                restoreReservation(connection, now);
            } else if(connection.state == TcpState::finWait1
                      || connection.state == TcpState::closing
                      || connection.state == TcpState::lastAck)
            {
                // Our FIN is out and not acknowledged - and, since it no longer waits for that, perhaps data
                // before it. What a peer that has gone does not take is not delivered in these states either:
                // the same limit (it used to apply to that data while the FIN was still held back). CLOSING too:
                // data behind a window the peer shut is probed for ever (the persist timer counts no retries), and
                // a CLOSING peer that fell silent there held the slot for good (fuzz_tcp's way out found it).
                if(!withinUserTimeout(connection, now)) { continue; }
            }
            withdrawTurn(connection);
            // Before sendData, so that if there is data to send the ACK rides out on it and this costs no frame at all.
            sendDueAck(connection, now);
            // The receive-side duties run in every state that can receive:
            // FIN_WAIT_1 and FIN_WAIT_2 included. They used to run only in
            // the two sending states, so a peer streaming into a connection
            // we had half-closed had its small segments acknowledged only by
            // the 2*MSS rule, and once it filled our window was never told
            // it had reopened.
            if(sending || canReceive(connection.state)) {
                // FIN-WAIT-1 with data before our FIN still unacknowledged: nothing new is sent in that state -
                // but what a rewind of SND.NXT took back (a path-MTU report) goes again from here, and the FIN
                // behind it (maybeSendFin).
                if(sending
                   || (connection.state == TcpState::finWait1
                       && (connection.tx.size() != 0 || connection.rtoRecovery)))
                {
                    Seq const before = connection.sndNxt;
                    sendData(connection, now);
                    if(connection.sndNxt != before) { nextToSend_ = next; }
                }
                // Window update, RFC 1122 4.2.3.3 (receiver-side silly window
                // avoidance). Once the application has drained the receive ring
                // the peer has to be TOLD: it may be parked on a small window
                // with nothing else that would make us send a segment.
                //
                // The rule is about the INCREASE, not the absolute value:
                // advertise as soon as the window can be raised by at least
                // min(2*MSS, capacity/2) - of the buffer the ring has, not of
                // the one it may have at most: over a shared arena that is
                // what it holds and could still be lent (RFC 9293 section
                // 3.8.6.2.2: Fr * RCV.BUFF, Fr = 1/2). Measured by the
                // configured ring, one that got a single block of 1024 octets
                // was never told of it once it had been full: the peer sent an
                // octet with each of its probes, five a second.
                //
                // The previous rule fired only when the window had fallen below
                // one MSS, which left the common case unfixed. Measured on the
                // W5500: `sndWnd` pinned at 2400 with a 1448-byte MSS - above
                // one MSS, so no update was ever sent, but under two segments,
                // so the peer sent one segment per round trip. The PC reported
                // `rwnd_limited` for 65-89 % of a bulk upload while the sink
                // was in fact draining the ring to EMPTY on every service pass.
                // The application was never the bottleneck; the silence was.
                //
                // Compare like with like: `lastAdvWnd` is stored exactly as it
                // went on the wire, i.e. already scaled, so it has to be shifted
                // back up before being compared against a byte count. The old
                // code compared the scaled field directly against `connection.mss` in
                // bytes, which is only correct while the shift happens to be 0.
                // Parked data the queue had no room for when its hole was
                // repaired goes in as soon as there is room - room the
                // application's read or another ring of the arena gave back -
                // and not only when the peer's next segment calls drain: the
                // peer may be waiting for exactly this acknowledgement, with
                // the data reported in SACK blocks and nothing more to send.
                if(Seq const beforeDrain = connection.rcvNxt;
                   ooo_.holdsAny() && connection.rx.freeSpace() != 0)
                {
                    auto const drained = ooo_.drain(host(), connection);
                    if(drained.fin) { takeFin(connection, now); }
                    if(connection.rcvNxt != beforeDrain) {
                        connection.rxHeldBack = drained.heldBack;
                        connection.rxHeldBackTold.clear();
                        sendAck(connection, now);
                    }
                }
                // The part once a pass, for the room and the step (offerableRoom).
                std::size_t const  part       = partOfTheRing(connection);
                std::size_t const  space      = connection.rx.freeSpace();
                std::size_t const  room       = std::min(space, part);
                std::uint8_t const shift      = connection.wscaleOk ? connection.rcvShift : 0;
                std::size_t const  advertised = static_cast<std::size_t>(connection.lastAdvWnd)
                                             << shift;
                // (A part of the link's ring may be a single segment: then that is a step.)
                std::size_t const buffer = connection.rx.size() + space;
                std::size_t const step
                  = std::min({std::size_t{2U} * connection.mss, buffer / 2, part});
                // Behind the peer's FIN there is nobody to tell (CLOSE-WAIT, whose data goes out above): asked first, so
                // the other questions are not asked in vain.
                if(!connection.peerClosed
                   && ((room > advertised && (room - advertised) >= step) || turnToTell(connection)
                       || heldForNoTurn(connection, now) || quietWithARest(connection, room, now)
                       || waitsForASegment(connection, room, advertised, step))
                   && !host().stagingFull())
                {
                    sendWindowUpdate(connection, now);
                }
                // An acknowledgement held for the application's turn (acknowledge) that no data of it took along.
                if constexpr(sharesLinkRing) {
                    if(connection.ackAfterPasses != 0) {
                        --connection.ackAfterPasses;
                        if(connection.ackAfterPasses == 0) { sendAck(connection, now); }
                    }
                }
            }
            // Data before our FIN that a timeout found in flight, in the states that neither send nor receive - or
            // that a path-MTU report took back (SND.NXT behind SND.MAX): no timer need be running for that, an
            // acknowledgement up to the rewound SND.NXT stops it, and CLOSING sent nothing again for good.
            if((connection.rtoRecovery || seqGt(connection.sndMax, connection.sndNxt))
               && (connection.state == TcpState::lastAck || connection.state == TcpState::closing))
            {
                sendData(connection, now);
            }
            maybeSendFin(connection, now);
        }
    }

    // Between two frames of a pass, for a driver that reads them one after the other over its bus: the turns that the
    // last one freed are given and told now, not behind the pass's last frame. Nothing else of service(): what is
    // counted once a pass (countReceivers, noteLook, ackAfterPasses) goes on being.
    //
    // A device that takes longer to read a frame than the line to carry one found the next frame of the ring complete
    // whenever it was done with one, and told the turns of both together. Their two segments then came back to back,
    // and the line stood still while the second was read: twelve uploads into a receive buffer of two frames moved a
    // third less for as long as their turns stayed together (test_sim_both_directions).
    //
    // `now` is the pass's, as for service(): an offer is judged by the time of the pass that made it (countReceivers).
    // Dated later than the pass, those of a device slower still ran out one by one instead of together, a third turn
    // was given beside two that were on their way, and the ring overflowed.
    //
    // The bound: it helps while reading a frame takes up to about half as long again as the line needs for one. A
    // device slower than that still finds the next frame there, and with less of a pause between two turns it loses a
    // few more frames to the full ring than without: simulated, a full segment every 1.2 ms on the line and 1.6 ms or
    // more to read one, a handful a second at most, each repeated by its sender.
    [[NET_COLD]] void tellTurns([[maybe_unused]] time_point now) {
        if constexpr(sharesLinkRing) {
            if constexpr(smallRing) { look_.betweenFrames = true; }
            if(!turnsAreTaken()) { return; }
            giveTurns(now);
            for(Conn& connection : conns) {
                // One whose room is gone is service()'s to take back (withdrawTurn).
                if(turnToTell(connection) && canReceive(connection.state)
                   && connection.rx.freeSpace() >= fullSegment(connection) && !host().stagingFull())
                {
                    sendWindowUpdate(connection, now);
                }
            }
        }
    }

    [[gnu::always_inline]] void sendWindowUpdate(Conn&      connection,
                                                 time_point now) {
        ++host().stats.tcpWindowUpdatesSent;
        bool const owed = connection.ackDueAt.set();
        sendAck(connection, now);
        // Refused, a window update is this rule's to send again, while the room is there: no acknowledgement is owed
        // for it (emit). Owed, the room shrunk by the next pass - another connection's ring took the arena's blocks -
        // it went out with the old window: a pure ACK that repeats the last one, to the peer a duplicate (RFC 5681
        // section 2).
        if(!owed) { connection.ackDueAt.clear(); }
    }

    // A delayed acknowledgement that has come due, or one the staging ring had no room for (stillOwed) - in every
    // state: the peer's FIN is acknowledged in CLOSING and TIME-WAIT, one that comes again in LAST-ACK too. (Served
    // only where something can still be received, such a one never went, and the peer sent its FIN again when its
    // timer ran out.) Inlined: service() asks on every pass, and runs from RAM - a function of its own lay in flash.
    [[gnu::always_inline]] void sendDueAck(Conn&      connection,
                                           time_point now) {
        if constexpr(Traits::tcpDelayedAck.count() != 0) {
            if(connection.ackDueAt.reached(now) && sendAck(connection, now)) {
                ++host().stats.tcpDelayedAcksSent;
            }
        }
    }

    // ---- path MTU ---------------------------------------------------------

    // Consecutive timeouts before the segment size is put on trial, and full-size tries in a row that time out
    // before its halving is kept (suspectBlackHole): RFC 8899's MAX_PROBES (section 5.1.2). Low enough to recover a
    // black-holed connection well inside its retry budget.
    static constexpr std::uint8_t blackHoleRetries = 3;
    // RFC 9293 section 3.8.3 (b), MUST-20: "When the number of transmissions of the same segment reaches or exceeds
    // threshold R1, pass negative advice [...] to the IP layer" - from this timeout in a row on, which sends the third
    // retransmission ("at least 3", SHLD-10): the neighbour cache asks whether the next hop is still there
    // (NeighborCache::doubt). Without it a peer at a new hardware address is found late, or too late.
    static constexpr std::uint8_t doubtRetries = 3;
    using Congestion::minProbeMss;   // the MSS floor, TcpCongestion.hpp

    // The smallest MTU each family guarantees, and the floor a path-MTU report
    // may never push us below.
    //
    // IPv4 (RFC 1122 section 3.3.3): 576 is what every host must accept, and it
    // is what we assume when a router reports no MTU at all - RFC 792 predates
    // the field, so a zero there means "too big" and nothing more.
    //
    // IPv6 (RFC 8200 section 5, RFC 8201 section 4): every IPv6 link carries at
    // least 1280 bytes, and a node MUST NOT reduce its estimate below that. A
    // report claiming less is either a broken router or a forgery, and in both
    // cases the correct answer is 1280 rather than the number offered.
    static constexpr std::uint16_t minIpv4Mtu = 576;
    static constexpr std::uint16_t minIpv6Mtu = 1280;

    // A router could not forward one of our segments because it was too big
    // and we had set Don't Fragment. The ICMP error names the next hop's MTU.
    //
    // This has to be acted on, because the alternative is a black hole: every
    // full-size segment is silently discarded somewhere in the path, the
    // connection retransmits the same too-large segment forever, and small
    // segments (the handshake) get through fine - so the connection *opens*
    // and then hangs the moment real data flows. It is one of the most
    // confusing failure modes in networking, and it is entirely self-inflicted
    // by setting DF without handling this message.
    //
    // `original` is the start of the returned IP payload (our TCP header), so
    // the ports identify which connection to clamp.
    //
    // True when the quote is a segment of a connection still in flight (the window check below): only then does the
    // IP layer learn the path MTU from it too (Icmp.hpp, onPathMtuReport). A report quoting no connection, or one
    // the connection refuses, is not acted on at all - as Linux v6.12 tcp_v4_err / tcp_v6_err return before
    // tcp_v4_mtu_reduced / tcp_v6_mtu_reduced update the route.
    bool onPathMtu(IpAddr        peer,
                   std::uint16_t localPort,
                   std::uint16_t remotePort,
                   std::uint16_t nextHopMtu,
                   std::size_t   headerOverhead,
                   Seq           quotedSeq) {
        Conn* connection = findForPeer(localPort, peer, remotePort);
        if(connection == nullptr) {
            ++host().stats.tcpPathMtuIgnored;
            return false;
        }

        // RFC 5927 section 7.2: the quoted sequence number must lie inside the
        // window we actually have outstanding. Without this an off-path
        // attacker who can guess the four-tuple owns the connection - and the
        // damage is not a smaller MSS, it is the REWIND below.
        //
        // The old `candidate >= mss` guard looks like it stops repetition and
        // does not. Forge an MTU giving candidate < MinProbeMss: mss is
        // floored at 216, so a candidate of, say, 100 satisfies
        // `100 >= 216 == false` on EVERY message, for ever, while mss never
        // changes - and `snd_nxt = sndUna` runs every time. At 50 forged
        // packets a second the send window is rewound before it can ever be
        // acknowledged and the connection transfers zero bytes indefinitely,
        // reporting healthy the whole while.
        if(!seqGeq(quotedSeq, connection->sndUna) || !seqLt(quotedSeq, connection->sndNxt)) {
            ++host().stats.tcpPathMtuIgnored;
            return false;
        }

        // The floor is decided HERE, from the peer's family, rather than by the
        // caller passing it in. Two ICMP parsers reach this function and they
        // had different floors - the v6 one had none at all, because it simply
        // handed the reported value to code written for IPv4 and inherited the
        // 68/576 numbers. A Packet Too Big claiming 600 therefore pushed the
        // segment size to 540, where RFC 8201 section 4 requires it to hold at
        // 1220. Deriving it from `peer` is what stops the two paths drifting
        // apart again; see the same lesson in Icmp.hpp, where v4 went years
        // without the checksum check that v6 always had.
        std::uint16_t mtu = nextHopMtu;
        if(peer.isV4()) {
            // A router that reports no MTU still tells us something useful:
            // whatever we sent was too big.
            if(mtu < 68) { mtu = minIpv4Mtu; }
        } else {
            mtu = std::max(mtu, minIpv6Mtu);
        }
        if(mtu <= headerOverhead) {
            ++host().stats.tcpPathMtuIgnored;
            return true;
        }

        auto const candidate = static_cast<std::uint16_t>(mtu - headerOverhead);
        // Never grow the MSS from one of these, and never below the floor every
        // implementation must accept - a forged or corrupted report must not be
        // able to throttle us into uselessness.
        if(candidate >= connection->mss) {
            ++host().stats.tcpPathMtuIgnored;
            return true;
        }
        std::uint16_t const newMss = std::max<std::uint16_t>(candidate, minProbeMss);
        // Only react to a real CHANGE. Clamping to the floor repeatedly is not
        // new information, and treating it as such is what let a single forged
        // MTU value rewind the window on every repetition.
        if(newMss >= connection->mss) {
            ++host().stats.tcpPathMtuIgnored;
            return true;
        }
        connection->mss = newMss;
        // The path's own word: no full-size segment is tried again over what it said.
        connection->mssFull       = 0;
        connection->mssOnTrial    = 0;
        connection->mssTrialFails = 0;
        connection->mssProbing    = false;
        connection->mssProbeAt.clear();
        ++host().stats.tcpPathMtuReductions;
        // In SYN-SENT and SYN-RECEIVED only our SYN is in flight, and it carries no data: nothing to send again at the
        // new size. Taken back, SND.NXT stood on the SYN's own number, and the first data went out there - one octet
        // early, every octet of the stream off by one (fuzz_tcp_board, regression syn_rewound_by_a_path_mtu_report).
        // Linux's tcp_simple_retransmit (tcp_input.c, v6.12) marks lost only what is longer than the new segment
        // size, which a SYN without data never is.
        if(connection->state == TcpState::synSent || connection->state == TcpState::synReceived) {
            return true;
        }

        // What is already in flight was built at the old size and will never
        // arrive. Resend it now, at the new one. Remember how far it went:
        // often it DID arrive (the report was forged, or the path grew back),
        // and the peer's ACK for it lands above the rewound snd_nxt - which is
        // data we sent, not "an ACK for something not yet sent". Judged
        // against snd_nxt alone, that ACK drew a challenge ACK and was dropped
        // with any data it carried, and the connection could not advance (a
        // path-MTU test over the radio link ended in resets;
        // test_icmp_path_mtu "an ACK for data sent before the rewind").
        if(seqGt(connection->sndNxt, connection->sndMax)) {
            connection->sndMax = connection->sndNxt;
        }
        connection->sndNxt = connection->sndUna;
        // One segment as it is sent at the new size (effectiveMss: options taken off), as after a timeout.
        connection->cwnd = effectiveMss(*connection);
        endTimeoutRepair(*connection);   // sendData sends it all again, from SND.UNA on
        // A recovery ends with it, as with a timeout: its repairs were of the old size, and counted as in the network
        // they filled the window of one segment until the timer ran out.
        if(connection->fastRecovery) { endRecovery(*connection); }
        return true;
    }

    // A hard ICMP error for a segment of ours (Icmp.hpp, onHardErrorReport): the peer's port or protocol does not
    // exist, or nothing is let through to it. It ends an OPEN - as `refused`, at once, where it used to run to its
    // timeout - whose SYN it quotes: in SYN-SENT the one sequence number in flight is the SYN's, so a forger has to
    // guess all of it (RFC 5927 section 4.1). An established connection is not touched: its peer has answered, and
    // what the error says of a port that does is not believed (section 5.2).
    void onHardError(IpAddr        peer,
                     std::uint16_t localPort,
                     std::uint16_t remotePort,
                     Seq           quotedSeq,
                     time_point    now) {
        Conn* connection = findForPeer(localPort, peer, remotePort);
        if(connection == nullptr || connection->state != TcpState::synSent
           || quotedSeq != connection->iss)
        {
            ++host().stats.icmpErrorsIgnored;
            return;
        }
        abort(*connection, now, /*tellPeer=*/false, TcpCloseReason::refused);
    }

    // The segment size towards `remote` on this link: the traits' - and over IPv6 no more than the MTU a router
    // advertised leaves behind sixty octets of headers (RFC 4861 section 6.3.4, host().v6LinkMtu; RFC 8200: forty
    // of IPv6, RFC 9293: twenty of TCP). What a SYN offers, and the most a connection sends.
    [[nodiscard]] std::uint16_t linkMss(IpAddr const& remote) const {
        std::uint16_t const ours = Congestion::ourMssTo(remote);
        if(!remote.isV6() || host().v6LinkMtu == 0) { return ours; }
        return std::min<std::uint16_t>(ours, static_cast<std::uint16_t>(host().v6LinkMtu - 60U));
    }

    // The most a connection sends to `remote` in one segment: linkMss, and no more than the path MTU learned for that
    // host leaves behind TCP's twenty octets. Not what a SYN offers: that is about what we take, and the path towards
    // us is another one (RFC 1191 section 3.1).
    [[nodiscard]] std::uint16_t pathMss(IpAddr const& remote,
                                        time_point    now) const {
        return static_cast<std::uint16_t>(
          std::min<std::size_t>(linkMss(remote), l3().payloadLimit(remote, now) - 20U));
    }

private:
    // ---- the helper bases' functions, as members ---------------------------
    // TcpOptions.hpp
    using Options::buildOptions;
    using Options::maxOptionBytes;
    using Options::negotiateOptions;
    using Options::negotiateWscale;
    using Options::ourTimestamp;
    using Options::parse;
    using Options::scaledWindow;
    // TcpSack.hpp
    using Sack::nextHole;
    using Sack::pipe;
    using Sack::sackActive;
    using Sack::updateScoreboard;
    // TcpCongestion.hpp
    using Congestion::armRtoFresh;
    using Congestion::collectRttSample;
    using Congestion::dataOptionBytes;
    using Congestion::defaultMss;
    using Congestion::effectiveCwnd;
    using Congestion::effectiveMss;
    using Congestion::enterLoss;
    using Congestion::negotiatedMss;
    using Congestion::startCongestionControl;
    using Congestion::startRttTiming;
    using Congestion::stopRto;

    std::reference_wrapper<HostContext<Traits>> host_;
    std::reference_wrapper<L3<Clock, Traits>>   l3_;

    [[nodiscard]] HostContext<Traits>& host() const { return host_.get(); }

    [[nodiscard]] L3<Clock,
                     Traits>&
    l3() const {
        return l3_.get();
    }

    // ---- helpers -----------------------------------------------------------

    static bool canReceive(TcpState state) {
        return state == TcpState::established || state == TcpState::finWait1
            || state == TcpState::finWait2;
    }

    // Cursor for the linear fallback walk in nextEphemeral() below.
    std::uint16_t ephemeral_{ephemeralPortLow};

    // An ephemeral port an off-path attacker cannot predict (RFC 6056).
    //
    // This was a linear counter from a fixed 49152, incremented by one and
    // never reseeded - so after observing ONE outbound connection an attacker
    // knew every local port the device would ever use again. That is the
    // enabling half of both the forged-ICMP attack above and any blind
    // RST/data injection: the ISN is properly keyed (Isn.hpp), but keying the
    // sequence number while leaving the port a counter puts the four-tuple
    // entropy far below what the ISN design assumes.
    //
    // The construction itself is UDP's (EphemeralPort.hpp), called rather than
    // repeated. Unlike UDP this cannot report failure - a connect() has to have
    // a source port - so it takes the linear-fallback form.
    std::uint16_t nextEphemeral() {
        auto const clock
          = std::chrono::duration_cast<std::chrono::microseconds>(Clock::now().time_since_epoch());
        return pickEphemeralPort(host().secret,
                                 clock,
                                 0x504F'5254U,   // 'PORT'
                                 ephemeral_,
                                 [this](std::uint16_t candidate) { return portInUse(candidate); });
    }

    // Is any live connection already using this local port?
    [[nodiscard]] bool portInUse(std::uint16_t candidate) const {
        for(auto const& connection : conns) {
            if(connection.state != TcpState::closed && connection.localPort == candidate) {
                return true;
            }
        }
        return hasListener(candidate);
    }

    // Tells emit() to pull the payload straight out of the send ring rather
    // than from a span the caller already copied.
    struct RingSource {
        std::size_t offset{0};
        std::size_t length{0};
        bool        active{false};
    };

    // ---- timestamps (RFC 7323) --------------------------------------------
    //
    // Their negotiation and our TSval are in TcpOptions.hpp. What a received
    // timestamp does to the connection is here.

    // RFC 7323 section 5: is `tsVal` older than `recent`, the TSval remembered of the peer - modulo 2^32? Never than
    // one of 0, as in Linux's tcp_paws_check, which PAWS, the request socket and tcp_replace_ts_recent ask alike:
    // "Some OSes send SYN and SYNACK messages with tsval=0 tsecr=0, then following tcp messages have valid values.
    // Ignore 0 value, or else 'negative' tsval might forbid us to accept their packets." Such a peer's clock is past
    // 2^31 for half of its time, and every segment after its SYN then read as older: the third step was refused once
    // it had taken a slot, and nothing a peer sent behind such a SYN-ACK was taken. The first segment taken sets the
    // real value (recordTimestamp).
    [[nodiscard]] static bool olderThan(Seq tsVal,
                                        Seq recent) {
        return recent.value() != 0 && seqLt(tsVal, recent);
    }

    // RFC 7323 section 4.3. TS.Recent only advances for a segment at or below
    // what we have already acknowledged - otherwise a segment from ahead of the
    // stream would set the value we echo back, and the peer's own RTT estimate
    // would measure something that never happened.
    //
    // And only for a segment inside the window (section 5.3: R2, "If the segment is outside the window, reject it",
    // comes before R3 records), and with an acceptable acknowledgement (RFC 5961 section 5.2 drops the segment
    // whole otherwise): processSynchronized asks both first, in Linux's order (tcp_validate_incoming, tcp_ack, then
    // tcp_replace_ts_recent) - appendix D's summary records before the acceptability test, which section 5.3 and
    // RFC 5961 put first. SEG.SEQ =< Last.ACK.sent alone is a comparison modulo 2^32, which a segment 2^30
    // behind RCV.NXT passes too. A sender who knows the four-tuple and nothing else set TS.Recent that way to its
    // own TSval - up to 2^31 ahead of the peer's clock - and PAWS then dropped every real segment of the peer as
    // old, for as long as the peer's clock took to catch up; its retransmissions kept the connection heard, so the
    // 24-day rule never freed it. The segment has to reach Last.ACK.sent: SEG.SEQ =< Last.ACK.sent =<
    // SEG.SEQ + SEG.LEN, one unsigned distance - Linux's form (tcp_replace_ts_recent with tcp_sequence's lower edge,
    // rcv_wup; the FIN left out: a FIN sent again once our acknowledgement of it is out is taken for its
    // acknowledgement - acceptability: it ends at RCV.NXT - and records nothing). A repeat that ends at RCV.WUP or
    // after it - acceptable (the first step's left edge), it reaches Last.ACK.sent, the RCV.NXT of the last
    // acknowledgement sent - records its TSval, as Linux's does. One cut shorter, which ends before it: recordRepeat.
    // Last.ACK.sent is RCV.WUP (rcvWup), as Linux's tcp_replace_ts_recent reads rcv_wup: both are RCV.NXT as the
    // last acknowledgement that left had it (emit), or IRS + 1 the moment the handshake gives it (promote,
    // processSynSent - Linux's tcp_rcv_synsent_state_process sets rcv_wup there too, before its ACK is sent).
    // Asked of a segment in the window, it still keeps out one ahead of what was acknowledged (out of order) and a
    // retransmission across RCV.NXT while our acknowledgement of the original is still delayed (section 4.3 (A)).
    static void recordTimestamp(Conn&      connection,
                                Seg const& segment) {
        if constexpr(Traits::tcpTimestamps) {
            if(!connection.ts.ok || !segment.tsPresent) { return; }
            if((!connection.ts.haveRecent || !olderThan(segment.tsVal, connection.ts.recent))
               && connection.rcvWup - segment.seq <= segment.data.size())
            {
                connection.ts.recent     = segment.tsVal;
                connection.ts.haveRecent = true;
            }
        }
    }

    // RFC 7323 section 4.3, rule (2): "If: SEG.TSval >= TS.Recent and SEG.SEQ <= Last.ACK.sent then SEG.TSval is
    // copied to TS.Recent" - no lower edge, and appendix D's summary records so before the acceptability test.
    // Appendix H (f)(1) names what RFC 1323's rule, which also asked Last.ACK.sent < SEG.SEQ + SEG.LEN, got wrong:
    // "It failed to update TS.Recent for a retransmitted segment that resulted from a lost <ACK>". So a repeat of
    // octets we hold already - sent again because our acknowledgement of them was lost - records its TSval, and the
    // acknowledgement it draws echoes the repeat, not the original. recordTimestamp asks a segment to reach
    // Last.ACK.sent (section 5.3: R2, the window, before R3), and a repeat cut shorter than the original
    // (Tcp::retransmit once black-hole detection made the segment smaller, or a peer that splits its
    // retransmissions) ends behind it: the first step refuses it (acceptability; Linux's tcp_sequence drops it
    // before tcp_replace_ts_recent too), and its acknowledgement echoed the original's TSval. The peer took that for
    // a round trip spanning its retransmission timeouts - what section 4.3 (C) says of a filled hole: "An RTT
    // computed from an earlier segment would probably include the sender's retransmit timeout, badly biasing the
    // sender's average RTT estimate" - as a first sample, an RTO three times the seconds its retransmissions had
    // waited (RFC 6298 (2.2)), and its FIN, lost twice, came after our FIN-WAIT-2 had given up. Recorded only where
    // recordTimestamp already lets a segment record: SEG.SEQ at most one segment (linkMss, what our SYN offered)
    // behind Last.ACK.sent - not RCV.NXT: a full repeat that reaches Last.ACK.sent records while our acknowledgement
    // of later octets is still delayed, and so does one cut short -, an acceptable acknowledgement (RFC 5961 section
    // 5.2), a TSval not older than TS.Recent (R3; PAWS, R1, ran in process()). A sender off the path that knows the
    // four-tuple guesses within the same band as before: a segment of that size anywhere in it reaches
    // Last.ACK.sent and is taken. A repeat further behind - the first of several segments whose acknowledgements
    // were all lost - still echoes the older TSval, as in Linux. Out of line (NET_COLD, Hot.hpp): a rare path of the
    // NET_HOT receive path - inlined, it went into RAM with processSynchronized (+104 octets there, +12 now).
    [[NET_COLD]] void recordRepeat([[maybe_unused]] Conn&      connection,
                                   [[maybe_unused]] Seg const& segment) const {
        if constexpr(Traits::tcpTimestamps) {
            if(segment.data.empty() || (segment.flags & tcp_flag::ack) == 0) { return; }
            // Refused with the ACK bit, a segment that starts at RCV.WUP or behind it ends behind it: one that
            // reaches it is taken (acceptability, a shut window's allowance too). One that starts past RCV.WUP is
            // a distance round the sequence space here and records nothing.
            if(connection.rcvWup - segment.seq > linkMss(connection.remoteIp)) { return; }
            if(acknowledgesTheUnacceptable(connection, segment)) { return; }
            if(!connection.ts.ok || !segment.tsPresent) { return; }
            if(connection.ts.haveRecent && olderThan(segment.tsVal, connection.ts.recent)) {
                return;
            }
            connection.ts.recent     = segment.tsVal;
            connection.ts.haveRecent = true;
        }
    }

    // A round-trip sample from the echoed timestamp, and the whole reason to
    // carry the option.
    //
    // Karn's algorithm must discard any sample that spans a retransmission,
    // because a bare ACK cannot say which copy it acknowledges - so the
    // estimator goes blind for exactly as long as the path is losing packets,
    // which is when a good RTO matters most. TSecr says which copy, so
    // measurement continues through recovery.
    //
    // Deliberately only taken on an ACK that advances sndUna, not on every
    // duplicate: RFC 7323 appendix G notes that sampling far more often than
    // once per round trip biases the RFC 6298 variance term downwards. Partial
    // ACKs during recovery advance sndUna, so the samples that matter are
    // still taken.
    [[NET_WARM]]
    bool collectTimestampRtt(Conn&                       connection,
                             Seg const&                  segment,
                             [[maybe_unused]] time_point now) const {
        if constexpr(!Traits::tcpTimestamps) {
            return false;
        } else {
            if(!connection.ts.ok || !segment.tsPresent || segment.tsEcr.value() == 0) {
                return false;
            }
            Seq const  nowTs = ourTimestamp(connection);
            auto const delta = signedDistance(nowTs, segment.tsEcr);
            // An echo from the future, or older than the RTO ceiling, is not a
            // measurement - it is a peer echoing a value it invented, and
            // feeding it to the estimator is how a hostile peer would drive our
            // RTO to its maximum and stall every retransmission.
            // TSval ticks are milliseconds (ourTimestamp), so the distance is
            // the round trip.
            if(delta < 0 || Millis32{static_cast<std::uint32_t>(delta)} > Traits::tcpRtoMax) {
                return false;
            }
            connection.rtt.sample(Millis32{static_cast<std::uint32_t>(delta)});
            connection.rttTiming = false;
            ++host().stats.tcpTimestampRttSamples;
            return true;
        }
    }

    // How long TS.Recent stays valid without a segment (RFC 7323 section 5.5): the fastest timestamp clock the RFC
    // allows, a millisecond a tick, wraps its sign bit in 24.8 days, and from then on every new segment looks older
    // than TS.Recent.
    static constexpr std::chrono::days tsRecentIdleLimit{24};

    // PAWS (RFC 7323 section 5). A segment whose timestamp went backwards
    // cannot belong to this incarnation of the connection, whatever its
    // sequence number says. Returns true when the segment must be dropped.
    // `heardBefore` is when the segment before this one arrived.
    bool pawsReject(Conn&      connection,
                    Seg const& segment,
                    time_point now,
                    time_point heardBefore) {
        if constexpr(!Traits::tcpPaws) {
            return false;
        } else {
            if(!connection.ts.ok || !connection.ts.haveRecent || !segment.tsPresent) {
                return false;
            }
            if((segment.flags & tcp_flag::rst) != 0) { return false; }
            if(!olderThan(segment.tsVal, connection.ts.recent)) { return false; }
            // Section 5.5: TS.Recent is invalid on a connection "idle for more than 24 days" - asked only now that
            // the check failed, as the section says - and then "the segment is accepted, regardless of the failure
            // of the timestamp check, and rule R3 updates TS.Recent with the TSval from the new segment": not set
            // here, before the window and the acknowledgement are asked (recordTimestamp), or a segment RFC 5961
            // then drops had set it all the same - Linux's tcp_paws_check lets it through to tcp_replace_ts_recent
            // too. Idle is the time since the peer was last heard (lastHeard, which every segment the connection
            // takes refreshes: Tcp::heard); the section leaves the measure to the implementation.
            if(now - heardBefore > tsRecentIdleLimit) {
                connection.ts.haveRecent = false;
                return false;
            }
            ++host().stats.tcpPawsDropped;
            // Section 5.3, R1: "send an acknowledgment in reply as specified in RFC 793 page 69 and drop the
            // segment" - answered as Linux's tcp_validate_incoming answers it, from this connection's own limit and
            // never from one the stack shares (a sender who learns there whether its guess at TS.Recent was low
            // reads the timestamp clock of a connection it cannot see - the CVE-2016-5696 channel; sendChallengeAck).
            // A SYN is challenged (RFC 5961 section 4.2; Linux: syn_challenge). An acknowledgement alone from behind
            // RCV.NXT is not answered at all (tcp_disordered_ack_check: "Old ACK are common ... do not send a
            // dupack"): a late duplicate of the peer's, which the peer has long followed with newer ones. Anything
            // else is answered as a segment outside the window is (answerUnacceptable).
            if((segment.flags & tcp_flag::syn) != 0) {
                sendChallengeAck(connection, now);
                return true;
            }
            bool const carries = !segment.data.empty() || (segment.flags & tcp_flag::fin) != 0;
            if(!carries && (segment.flags & tcp_flag::ack) != 0
               && seqLt(segment.seq, connection.rcvNxt))
            {
                return true;
            }
            answerUnacceptable(connection, segment, now);
            return true;
        }
    }

    // The window we offer: what the receive ring can take, but never less
    // than what the last segment on the wire promised. With a shared arena
    // freeSpace() counts blocks a ring could still borrow, so it falls when
    // another connection takes them - with RCV.NXT unchanged - and an ACK
    // carrying the smaller number moves the right edge left, which RFC 9293
    // section 3.8.6 advises against (SHLD-14): a peer sending into the window it had been
    // given has its tail dropped silently.
    // A promise that the ring then cannot honour is a loss the peer repairs
    // by retransmission; the arena floor is what keeps that rare.
    [[nodiscard]] [[NET_HOT]] std::size_t receiveWindow(Conn const& connection) const {
        std::size_t const room = connection.rx.freeSpace();
        if(seqGt(connection.rcvAdv, connection.rcvNxt)) {
            return std::max<std::size_t>(room, connection.rcvAdv - connection.rcvNxt);
        }
        return room;
    }

    // ---- the link's receive ring, shared ------------------------------------
    //
    // A link chip keeps what has arrived in a ring of a few full frames and drops, unseen, what does not fit
    // (TcpSizing::linkRxBytes). What every connection may have under way at once is the sum of the windows offered, so
    // the connections that receive are offered equal parts of the ring. Offered only: what arrives is judged and taken
    // by the queue's room (receiveWindow), as before - a peer that had the larger window when fewer were receiving
    // uses it up, its edge is never drawn back (RFC 9293 section 3.8.6, SHLD-14).
    //
    // A connection that has received nothing for tcpReceivingFor - for a round trip's timeout since room was offered
    // to it again (offeredAgain) - has no part and keeps what it was offered: one of them starting to send, its first
    // flight comes on top. One that lets its offers stand - small messages, or a segment now and then - is offered a
    // segment whenever it is acknowledged, and costs the others what it sends at a time, not what it is offered
    // (noteOctets, ringForReceivers).
    //
    // More connections receiving than the ring has segments take turns (giveTurns): less than a segment would stop a
    // sender that avoids silly windows, and one segment each overflowed the ring - twelve uploads into ten frames lost
    // a frame in ten, and one of them waited seven seconds in its sender's retransmission backoff. As many as the ring
    // holds beside what is still offered are offered one segment, the others a zero window; a turn ends once its
    // segment is used up, and the next goes to the one that waited longest. A turn's window update goes out unasked: a
    // sender at a zero window probes in growing steps and would find out late.

    static constexpr bool sharesLinkRing = Traits::tcpLinkRxBytes != 0;

    // What the timestamp option takes of every segment, padded (RFC 7323 appendix A).
    static constexpr std::size_t timestampSpace = 12;

    // What a full segment takes of the ring, which counts whole frames with this payload each (TcpSizing::linkRxBytes):
    // a full frame, as long whatever the peer fills it with - 1448 octets beside its timestamps or 1460 without, 20
    // less of each over IPv6. Measured by each peer's own segment, a ring of two frames, 2896 octets, held one of a
    // peer without timestamps: half the ring for such an upload alone, and beside one with timestamps, which had an
    // even part, a turn that never fitted (fuzz_tcp_ring).
    static constexpr std::size_t ringSegment
      = Traits::tcpMss - (Traits::tcpTimestamps ? timestampSpace : std::size_t{0});

public:
    // A ring of fewer than three frames (a 10BASE-T1S MAC-PHY's receive buffer of two).
    static constexpr bool smallRing = sharesLinkRing && Traits::tcpLinkRxBytes < 3 * ringSegment;

private:
    static_assert(!smallRing || Traits::tcpLinkRxFills > std::chrono::microseconds{0},
                  "tcp.linkRxFills is zero, and the link's receive ring (tcp.linkRxBytes) holds "
                  "fewer than three full frames: give the time the line takes to fill it.");

    static constexpr bool turnsWhenFull = Traits::tcpLinkRxTurnsWhenFull && !smallRing;

    // Octets of a full segment of the peer's, as far as a receive queue holds one: a turn wants room for it, and with
    // queues of 1024 octets nobody was ever given one (giveTurns): two uploads stood still for good.
    [[nodiscard]] [[NET_HOT]] std::size_t fullSegment(Conn const& connection) const {
        std::size_t segment = linkMss(connection.remoteIp);
        if constexpr(Traits::tcpTimestamps) {
            if(connection.ts.ok) { segment -= timestampSpace; }
        }
        if constexpr(Traits::tcpRxBytes < Traits::tcpMss) {
            segment = std::min<std::size_t>(segment, Traits::tcpRxBytes);
        }
        return segment;
    }

    // What a SYN or SYN-ACK offers at least: two segments. Linux never sends a segment larger than half the largest
    // window it was ever offered (tcp_bound_to_half_wnd); offered one segment from the handshake on, it sent halves -
    // eight uploads into a ring of eight frames went as 724-octet segments, a fifth slower.
    [[nodiscard]] static constexpr std::size_t handshakeOffer(std::size_t segment) {
        if constexpr(sharesLinkRing) {
            return 2 * segment;
        } else {
            return 0;
        }
    }

    // Those two segments in a receive queue with `room`: whole also where a shared arena lends less than both at the
    // moment. Cut to what the arena lent beside downloads whose send rings held it, 1024 or 2048 octets, uploads from
    // Linux went in segments of half that for good, and what such a segment leaves of a turn is no room for the next
    // one (giveTurns). A full segment waits in the packet it came in and takes no block (HybridRxQueue), as long as
    // the arena lends as much as it carries; while it lends less, the segment is cut to that and its rest comes again
    // (tcp_rx_short_accept) - now and then as the uploads open, where the small segments were for good. The price is
    // paid once, at the opening: the sender takes the rest for sent, and nothing but its timer brings it again, 0.2 s
    // with Linux. A queue that copies every segment has the arena's room and no more.
    [[nodiscard]] static constexpr std::size_t handshakeRoom(std::size_t room,
                                                             std::size_t segment) {
        std::size_t const offer = std::min(handshakeOffer(segment), Traits::tcpRxBytes);
        bool const        kept
          = Traits::tcpRxKeepPacketBytes != 0 && segment >= Traits::tcpRxKeepPacketBytes;
        return kept && room != 0 ? offer : std::min(room, offer);
    }

    // What the ring has for those that use what they are offered: all of it less a message of each that does not and
    // sent one lately (countReceivers). Two frames at least, as far as it holds them: a ring of two less a message of
    // 100 octets would be one turn at a time, half of what the segment carries (turnReserve). One, while a
    // ring of two has to keep a frame free (noteLook).
    [[nodiscard]] std::size_t ringForReceivers() const {
        std::size_t const ring = Traits::tcpLinkRxBytes;
        return std::max(std::min(ring, (smallRing ? 1U : 2U) * ringSegment),
                        ring - std::min(ring, messages_));
    }

    [[nodiscard]] std::size_t partAmong(std::size_t receivers,
                                        std::size_t segment) const {
        std::size_t const even = ringForReceivers() / std::max<std::size_t>(1, receivers);
        return std::max<std::size_t>(1, even / ringSegment) * segment;
    }

    // One frame of a ring of more than two is never promised. Promised to its last one, the ring drops whatever else
    // comes for as long as those that receive go on: the first flight of a new client, the first segment of one that
    // had paused, what one of them sends again. On a ring of ten frames two that opened beside ten uploads moved
    // nothing, or took the places of two of those, and of seven uploads two that paused for a second stood still for
    // as long as the other five sent. So where even parts are the whole ring, one connection has a frame less, each in
    // its turn, for a few of its offers: were it for one, those that send in the reverse order of the slots would all
    // have less, as each takes over from the one it sends behind.
    void chooseWhoHasLess() {
        if constexpr(sharesLinkRing) {
            oneHasLess_ = !smallRing
                       && partAmong(receivers_, ringSegment) * receivers_ + ringSegment
                            > Traits::tcpLinkRxBytes;
            if(!oneHasLess_ || (nextHasLess_ != nullptr && nextHasLess_->ringTurn.counted)) {
                return;
            }
            if(hasLess_ != nullptr && hasLess_->ringTurn.counted && toldLess_ < 4) { return; }
            Conn* last   = nullptr;
            Conn* before = nullptr;
            for(Conn& connection : conns) {
                if(&connection == hasLess_) { before = last; }
                if(connection.ringTurn.counted) { last = &connection; }
            }
            nextHasLess_ = before != nullptr ? before : last;
        }
    }

    // An acknowledgement of this connection's went out. The next one takes over once it holds a frame less than its
    // part, not while it has all of it unused, and only then has the one before its whole part again.
    void noteToldLess(Conn const& connection) {
        if(&connection == nextHasLess_) {
            std::size_t const segment = fullSegment(connection);
            if((connection.rcvAdv - connection.rcvNxt) + segment > partAmong(receivers_, segment)) {
                return;
            }
            hasLess_  = std::exchange(nextHasLess_, nullptr);
            toldLess_ = 0;
        } else if(&connection == hasLess_ && toldLess_ < 4) {
            ++toldLess_;
        }
    }

    // As many receivers as the ring has frames, or more: they take turns, all of them, and those leave frames free
    // (turnReserve). A ring of two frames keeps none free: there, only with more receivers.
    [[nodiscard]] bool turnsAreTaken() const {
        if constexpr(sharesLinkRing) {
            return ringForReceivers()
                   / std::max<std::size_t>(1, receivers_ + (turnsWhenFull ? 1U : 0U))
                 < ringSegment;
        } else {
            return false;
        }
    }

    // Not one that lets its offers stand (noteOctets).
    [[nodiscard]] bool takesTurns([[maybe_unused]] Conn const& connection) const {
        if constexpr(sharesLinkRing) {
            return !connection.ringTurn.idle() && turnsAreTaken();
        } else {
            return false;
        }
    }

    // This connection's part; everything where the link keeps no ring. Taking turns: a segment on its turn, else
    // nothing. One that lets its offers stand shares the ring with the others like it as well: each offered it as if it
    // were the only one, four that sent a segment every 50 ms were offered sixteen frames of a ring of eight.
    [[NET_WARM]] [[nodiscard]] std::size_t partOfTheRing(Conn const& connection) const {
        if constexpr(sharesLinkRing) {
            std::size_t const segment = fullSegment(connection);
            // Taking turns or not, the last rest of a queue its application leaves unread is not offered right after
            // its octets: the delayed acknowledgement told it, the sender's override timer sent it, and it took the
            // last block of a shared arena from an upload beside it. Later it is: the application may wait for it.
            bool const unreadRest = !connection.rx.empty() && connection.rx.freeSpace() < segment;
            if(unreadRest && connection.ringTurn.withheld) { return 0; }
            std::size_t const sharing = receivers_ + (connection.ringTurn.idle() ? idle_ : 0U);
            std::size_t part = unreadRest || !takesTurns(connection) ? partAmong(sharing, segment)
                             : connection.ringTurn.due               ? segment
                                                                     : 0;
            if(oneHasLess_ && part > segment
               && (&connection == hasLess_ || &connection == nextHasLess_))
            {
                part -= segment;
            }
            // In the unit of the window field, rounded up: rounded down on the wire, a part of one segment is less
            // than one.
            std::size_t const unit = std::size_t{1}
                                  << (connection.wscaleOk ? connection.rcvShift : 0);
            return (part + unit - 1) & ~(unit - 1);
        } else {
            return ~std::size_t{0};
        }
    }

    [[nodiscard]] std::size_t offerableRoom(Conn const& connection) const {
        return std::min(connection.rx.freeSpace(), partOfTheRing(connection));
    }

    // The window a segment of ours carries: its part of the ring, and never less than was promised.
    [[nodiscard]] std::size_t offeredWindow(Conn const& connection) const {
        std::size_t const promised = seqGt(connection.rcvAdv, connection.rcvNxt)
                                     ? connection.rcvAdv - connection.rcvNxt
                                     : 0U;
        return std::max(offerableRoom(connection), promised);
    }

    [[nodiscard]] static bool receiving(Conn const& connection,
                                        time_point  now) {
        return connection.receivingUntil.set() && !connection.receivingUntil.reached(now);
    }

    // Room offered to a connection again after it had used up its part (a turn, or its even part): it counts as
    // receiving until its octets come (noteReceiving), at most for what RFC 6298 (2.3) gives a round trip, SRTT + 4 *
    // RTTVAR, and at least tcpDelayedAck. A sender with a segment queued sends it on the window update that opens its
    // window (RFC 9293 section 3.8.6.2.1, rule 1; Linux v6.12 tcp_rcv_established: tcp_ack, then tcp_data_snd_check),
    // a round trip before its octets are back - or, held by its congestion window, on the acknowledgement that opens
    // that one, which ours may hold back for tcpDelayedAck. And the round trip a connection that only receives knows is
    // its handshake's, taken before the load: without the floor, the offers to uploads beside downloads ran out before
    // their octets came, and the parts the others were given in their place overflowed the ring (simulated mixed load,
    // ring drops a run 3 -> 38 on a W5500, 2 -> 19 on a CH390). Not the floor of (2.4), which keeps a retransmission
    // timer from firing early: running out here sends nothing again, the offer only stops counting - it is not drawn
    // back (SHLD-14), and what the sender brings into it comes on top, as a first flight does. Counted for
    // tcpReceivingFor, room offered to connections with nothing to send held the turns: four sending a segment every
    // 300 ms held the two turns of a 10BASE-T1S device's receive buffer 250 ms of every 300, and an upload beside them
    // moved 0.04 Mbit/s, now 6.8 (test_sim_arena_close). No round trip measured, or a longer one: tcpReceivingFor.
    //
    // No floor on a ring of two segments (smallRing): what was left did not take the peer's next segment (stopped), so
    // nothing of it is in flight, and the smallest congestion window, the loss window, is one full segment (RFC 5681
    // section 3.1): it sends at once and waits for no acknowledgement. An offer that is not used holds half of such a
    // ring: with the floor, four connections sending a segment every 50 ms held both turns for 40 of them, and the
    // upload beside them moved 0.2 Mbit/s, now 4.7. A larger ring has turns enough beside those, and what the floor is
    // for: without it, twelve uploads taking turns beside four downloads overflowed the ring of a simulated W5500 three
    // times as often.
    //
    // But for as long as the line takes to fill the ring twice, where the driver has the turns told between two frames
    // (tellTurns): an offer is dated by its pass, before it is told, waits for the frame that is on the line, and its
    // segment for the one after. Where a handshake on the idle line had taken 1 ms, the offers of twelve uploads ran
    // out on their way, and every other time a third turn was told beside the two (test_sim_both_directions).
    [[NET_COLD]] void offeredAgain(Conn&      connection,
                                   time_point now) const {
        connection.ringTurn.used      = 0;
        connection.ringTurn.offeredAt = now;
        if(connection.ringTurn.idle()) { return; }
        // Less than a segment is no such offer, and all that a queue has whose application leaves it full: no octets
        // are to come for it. Counted, connections whose application read nothing and sent a few octets now and then
        // kept their parts from an upload beside them.
        if(!connection.rx.empty() && connection.rx.freeSpace() < fullSegment(connection)) {
            connection.receivingUntil.clear();
            return;
        }
        connection.receivingUntil = now + std::max(offerCountsFor(connection), offerFloor());
    }

    [[nodiscard]] [[NET_COLD]] static Millis32 offerCountsFor(Conn const& connection) {
        return connection.rtt.timeout(smallRing ? Millis32{0} : Millis32{Traits::tcpDelayedAck},
                                      Traits::tcpReceivingFor,
                                      Traits::tcpReceivingFor);
    }

    // And at least, on a ring of two frames whose turns are told between two of them (offeredAgain).
    [[nodiscard]] Millis32 offerFloor() const {
        if constexpr(smallRing) {
            if(look_.betweenFrames) {
                return std::min(std::chrono::ceil<Millis32>(2 * Traits::tcpLinkRxFills),
                                Millis32{Traits::tcpReceivingFor});
            }
        }
        return Millis32{0};
    }

    // The peer's next segment, as large as the largest it has sent, does not fit what is left of its offer: its sender
    // waits for the window (RFC 9293 section 3.8.6.2.1), or has nothing to send. partUsedUp for a peer of full
    // segments; one of small messages has room for a dozen of them left in what partUsedUp calls used up.
    [[nodiscard]] [[NET_HOT]] bool stopped(Conn const& connection) const {
        return leftOf(connection) < largestSegment(connection);
    }

    [[nodiscard]] static std::size_t leftOf(Conn const& connection) {
        return seqGt(connection.rcvAdv, connection.rcvNxt) ? connection.rcvAdv - connection.rcvNxt
                                                           : 0U;
    }

    [[NET_WARM]] [[nodiscard]] std::size_t largestSegment(Conn const& connection) const {
        std::size_t const full = fullSegment(connection);
        return connection.ringTurn.largest == 0
               ? full
               : std::min<std::size_t>(connection.ringTurn.largest, full);
    }

    // Its offer stands longer than a sender with something to send lets one: that sends one round trip after it was
    // told. Half a round trip more, 4 ms for a peer that is not at once and for what smoothed() cuts off, and what our
    // passes add: `now` is when a pass began, the offer leaves at its end, and what answers it is read in a later one.
    // With passes of 6 ms an upload was let go before the ring was read for its answer. Whether an acknowledgement of
    // ours is held back does not count: a sender of messages every 10 to 30 ms always has one to come, and kept its
    // part, half the ring of an upload beside two of them. Without a round trip measured: what the offer counts for,
    // and at least tcpDelayedAck.
    //
    // Not after tcpDelayedAck at least: a message every 50 ms, give or take, came sooner than that half of the time,
    // and its sender was taken for one that uses its offers. Each held a turn from one message to the next: of twelve
    // beside an upload eight or nine did, and the upload moved 0.3 Mbit/s of what a simulated W5500 can, now 14.4, and
    // on a ring of two frames 0.2, now 4.6 (test_sim_both_directions).
    [[nodiscard]] [[NET_HOT]] bool letsItStand(Conn const& connection,
                                               time_point  now) const {
        auto const& since = connection.ringTurn.offeredAt;
        if(!since.set()) { return false; }
        if(!connection.rtt.valid()) {
            return now >= since.at()
                            + std::max(offerCountsFor(connection), Millis32{Traits::tcpDelayedAck});
        }
        auto const stood = now - since.at();
        auto const uses  = 3 * connection.rtt.smoothed() / 2 + Millis32{4}
                         + 2 * std::max(passes_.last, passes_.before);
        return stood >= uses && stood >= uses + stagedBefore(now);
    }

    // How long our own frames keep the line before an offer told now, at most: a full staging ring while a connection
    // sends data, else nothing. The handshake did not measure it: counted without it, four uploads beside four
    // downloads were offered more than a ring of two frames holds. linkRxFills is the time two full frames take.
    [[nodiscard]] [[NET_COLD]] std::chrono::microseconds stagedBefore(time_point now) const {
        if constexpr(Traits::tcpLinkRxFills.count() == 0) {
            return {};
        } else {
            bool const sending = std::ranges::any_of(conns, [&](Conn const& one) {
                return one.state != TcpState::closed && lately(one.lastDataSent, now);
            });
            return sending ? Traits::tcpLinkRxFills * static_cast<int>(Traits::txStagingFrames) / 2
                           : std::chrono::microseconds{0};
        }
    }

    // Octets came on a link whose ring is shared. A connection that uses what it is offered is held to its part, and
    // what it has left of its offer is held of the ring. One that sends small messages, or a segment now and then,
    // lets its offers stand: counted among the receivers for tcpReceivingFor after each message, two that sent 100
    // octets every 50 ms took an upload beside them from 7.35 to 1.04 Mbit/s on a 10BASE-T1S segment, and two that
    // sent one octet stopped it. It is `idle`: offered a segment with every acknowledgement, without a part or a turn
    // (hasPart, takesTurns), and what it has sent at most at a time is kept free for it for tcpReceivingFor after each
    // message (ringForReceivers). The segment it starts to send more with may come on top, as a first flight does;
    // with the next one it counts.
    //
    // Judged when a segment's worth of octets has come since the last offer, or all it had room for: later than a
    // sender with something to send brings them (letsItStand)? Not by the time between two segments: small messages
    // that follow each other faster than that use no more of the ring. Idle with the second offer in a row that stood,
    // not with the first: a sender whose segment was lost lets one stand until its retransmission timer.
    //
    // On a ring of two frames a rest of its offer counts as an offer does (offeredAgain); that may run out before the
    // next segment comes, and it counts again with that. On a larger one for tcpReceivingFor, as when nothing is left:
    // a sender held up for longer than an offer counts came back to a ring whose parts the others had been given, and
    // four uploads beside four downloads on a simulated W5500 lost 110 frames there instead of 66.
    [[NET_HOT]] void noteOctets(Conn&       connection,
                                time_point  now,
                                std::size_t octets) {
        if constexpr(sharesLinkRing) {
            auto& turn   = connection.ringTurn;
            bool  all    = false;
            bool  judged = false;
            if(turn.rest != 0) {
                turn.leavesRest = octets != turn.rest;
                turn.rest       = 0;
            }
            if(!stopped(connection)) {   // else beyond its offer: a probe
                noteSegmentSize(connection, octets);
                all       = leftOf(connection) < octets + largestSegment(connection);
                turn.rest = static_cast<std::uint16_t>(
                  all && leftOf(connection) > octets ? leftOf(connection) - octets : 0);
                turn.used += octets;
                bool const late
                  = turn.offeredAt.set() ? letsItStand(connection, now) : turn.stood != 0;
                judged = all || late || turn.used >= fullSegment(connection);
                if(judged) {
                    if(!late) { turn.stood = 0; }
                    turn.used      = 0;
                    turn.offeredAt = now;
                }
            }
            if(smallRing && !judged) { return; }
            connection.receivingUntil = now
                                      + (smallRing && !all && !turn.idle()
                                           ? std::max(offerCountsFor(connection), offerFloor())
                                           : Millis32{Traits::tcpReceivingFor});
            // By what the last count made of it, not by whether it had a part a moment ago: on a ring of two frames a
            // claim runs out within a pass of a few milliseconds, and with its next segment in that pass a lone upload
            // was counted twice and offered half the ring, 3.05 instead of 5.6 Mbit/s.
            if(!turn.idle() && !std::exchange(turn.counted, true)) {
                countReceiver(connection, now);
            }
        } else {
            noteReceiving(connection, now);
        }
    }

    // Those that received lately, and those that used up what they were offered: such a one sends as soon as it may.
    // Not one whose application left what came unread and less than a segment's room: it is given no turn
    // (giveTurns), is offered nothing until it reads, and holds nothing of the ring - counted as waiting without a time
    // limit, three uploads whose application read nothing took an upload beside them from 8.34 to 0.01 Mbit/s
    // (test_sim_arena_close). Once it reads, it counts again on the next pass; an empty ring short of room is the
    // arena's, not the application's.
    [[nodiscard]] [[NET_HOT]] bool hasPart(Conn const& connection,
                                           time_point  now) const {
        return canReceive(connection.state) && !connection.ringTurn.idle()
            && (receiving(connection, now)
                || (stopped(connection)
                    && (connection.rx.empty()
                        || connection.rx.freeSpace() >= fullSegment(connection))));
    }

    // What a ring of two frames has to be told about the driver's looks at it. Both frames offered fill it, and what
    // comes beside them is lost, at two times:
    //
    // - after a late look. `now` is when the driver began to read, this runs once it has read. From there to the next
    //   `now` nobody looks: longer than the line takes to fill the ring (tcpLinkRxFills), and it was full before the
    //   look. Or the driver had to stop with frames still in it (ringLeftUnread), and the ring starts out full. Not
    //   the time of the whole pass: what the driver spends on reading makes room as it goes.
    // - in a pass that long, when frames came that nobody had been offered room for: datagrams, echo requests, ARP.
    //   A driver that has the turns told between two frames is at the ring each time, and its pass goes on for as long
    //   as the line does not pause: that one is behind when its reading took longer than timeToRead. By the length of
    //   the pass alone, a few datagrams took one of the two turns from uploads that filled the line; by the longest
    //   time for one frame, datagrams in the same exchange as a segment did. Not asked at all, a flood of them starved
    //   one of two uploads.
    //
    // One of these alone keeps no frame: a device that keeps up has long passes too, the driver finds frame after frame
    // and makes room as it reads. One that does not has the next within tcpDelayedAck, counted to the pass before this
    // one: where every pass is longer than that, every look is late.
    void noteLook(time_point now,
                  time_point lastPass) {
        bool const       late  = now - look_.ended > Traits::tcpLinkRxFills || look_.leftUnread;
        time_point const ended = Clock::now();
        bool const       behind
          = look_.betweenFrames
            ? ended - now > timeToRead(look_.segments, look_.frames - look_.segments)
            : now - lastPass > Traits::tcpLinkRxFills;
        bool const crowded = look_.frames > look_.segments && behind;
        if(late || crowded) {
            if(lately(look_.behindAt, lastPass)) {
                if(late) { look_.lateAt = now; }
                if(crowded) { look_.crowdedAt = now; }
            }
            look_.behindAt = now;
        }
        look_.frames     = 0;
        look_.segments   = 0;
        look_.leftUnread = false;
        look_.ended      = ended;
    }

    // How long a driver that has the turns told between two frames may take to read `segments` and `others`, frames of
    // any other kind: for a segment as long as the line takes to fill the ring, twice its own time on the line, and for
    // one of the others a sixteenth of that, what a datagram of up to 188 octets takes of the ring. It is room for the
    // datagrams a device that keeps up reads and answers on the way, and too little for a flood of them.
    [[nodiscard]] static constexpr std::chrono::microseconds timeToRead(std::int64_t segments,
                                                                        std::int64_t others) {
        constexpr std::chrono::microseconds fills = Traits::tcpLinkRxFills;
        return std::max(fills, fills * segments + fills / 16 * others);
    }

    // For as long as an acknowledgement may be delayed: switched with every look, one device at the edge offered both
    // frames in every other pass.
    [[nodiscard]] static bool lately(Instant<Clock> const& at,
                                     time_point            now) {
        return at.set() && now <= at.at() + Traits::tcpDelayedAck;
    }

    [[NET_HOT]] void countReceivers(time_point now) {
        if constexpr(sharesLinkRing) {
            receivers_ = 0;
            messages_  = 0;
            idle_      = 0;
            if constexpr(Conn::ringOfThree) { silent_ = 0; }

            time_point const lastPass = std::exchange(countedAt_, now);
            // At most what an acknowledgement may be delayed: one pass that long says nothing about the next.
            passes_ = {.last = std::chrono::duration_cast<Millis32>(
                         std::min<typename Clock::duration>(now - lastPass, Traits::tcpDelayedAck)),
                       .before = passes_.last};
            if constexpr(smallRing) { noteLook(now, lastPass); }
            for(auto& connection : conns) {
                // A free slot offers nothing and is owed nothing: its turn is as resetState() left it.
                if(connection.state == TcpState::closed && connection.pristine) {
                    NET_DCHECK(!connection.ringTurn.due && !connection.ringTurn.counted
                               && !connection.ringTurn.offeredAt.set()
                               && !connection.receivingUntil.set());
                    continue;
                }
                auto& turn = connection.ringTurn;
                if(!turn.idle() && !stopped(connection) && letsItStand(connection, now)) {
                    // Less than a segment left: it is told of a whole one, what it sends next may be more.
                    ++turn.stood;
                    turn.offeredAt.clear();
                    turn.due = partUsedUp(connection) && canReceive(connection.state)
                            && connection.rx.freeSpace() >= fullSegment(connection);
                    if(turn.due) { turn.place = ++turnsGiven_; }
                }
                // One offered room in the last pass is a receiver yet, whatever that counts for. `now` is the start of
                // a pass, for the offer and for its judge, but the offer leaves at the end of its pass, and what
                // answers it is read from the link in the next one at the earliest, before this: it looks a pass older
                // than it is. Judged by its age all the same, it was given up without a look at the ring wherever a
                // pass took longer than the handshake's round trip: with the segments of two uploads on the wire a
                // third was offered both frames of a 10BASE-T1S device's ring, 242 times in 12 s, and seven times as
                // many segments were lost. A receiver for the parts, not for the turns (giveTurns): what the last pass
                // offered is read before what this one offers comes.
                bool const unanswered = canReceive(connection.state) && !turn.idle()
                                     && connection.receivingUntil.set() && turn.offeredAt.set()
                                     && turn.offeredAt.at() >= lastPass;

                turn.counted  = unanswered || hasPart(connection, now);
                turn.withheld = !turn.counted && turn.offeredAt.set()
                             && now < turn.offeredAt.at() + Traits::tcpReceivingFor;
                if(turn.counted) { countReceiver(connection, now); }
                // Quiet for long or not: what it was offered stands.
                if(turn.idle() && canReceive(connection.state)) { ++idle_; }
                if constexpr(smallRing) {
                    // It may send at any time, a message or what the full ring dropped: beside both frames it was lost
                    // again and again. One that sent 100 octets every 50 ms beside three uploads waited 7 s, and an
                    // upload whose segment was lost got none in for as long as the others sent.
                    if(canReceive(connection.state) && !turn.counted && !partUsedUp(connection)
                       && lately(look_.lateAt, now))
                    {
                        messages_ = ringSegment;
                    }
                } else if(turn.idle() && canReceive(connection.state) && receiving(connection, now))
                {
                    messages_ += std::min<std::size_t>(turn.largest, ringSegment);
                }
            }
            if constexpr(smallRing) {
                if(lately(look_.crowdedAt, now)) { messages_ = ringSegment; }
            }
        }
    }

    // Taking turns: what the receivers have been offered and not yet used, in whole segments, and the turns given and
    // not yet on the wire, leave room in the ring for how many more - less two segments, for the SYNs, zero-window
    // probes and repeated first flights of those that wait; those go to the receivers that have used theirs up, the
    // one whose last turn lies furthest back first. Those that do not receive keep what they were offered beside it,
    // as when the parts are even.
    //
    // Two segments, not one: a connection whose first flight the full ring dropped repeats it after its timer as the
    // two segments of handshakeOffer at once, and those that opened together repeat theirs together. With a segment
    // of room, sixteen uploads opened at once into a ring of ten frames left one of them without a byte for seconds,
    // its repeats dropped at every step of its backoff (on a board too: two of twelve moved 50 kB in ten seconds).
    //
    // Furthest back, not round in slot order: one whose turn came back just after the round had passed it waited a
    // whole round again, every time - its turn took as long as a round, and it had one in five.
    //
    // NET_COLD: only while turns are taken (service), and inlined into the driver's poll it was half a KiB of RAM.
    [[NET_COLD]] void giveTurns(time_point now) {
        if constexpr(sharesLinkRing) {
            if(receivers_ == 0) { return; }
            // In frames, each counted as a full segment: a peer that cut its segment size fills one with two or
            // three, and a ring of frames holds no more of them.
            //
            // Less than a segment left holds none. The peer's next segment does not fit it (RFC 9293 section
            // 3.8.6.2.1; Linux's tcp_snd_wnd_test: the whole segment or nothing, until its timer probes), or it sends
            // messages, and the next of those is small and may not come for long. Counted, what four uploads in
            // 1024-octet segments had left of their turns, 424 octets each, filled a ring of two frames, and none of
            // them was given another turn; no more so what the handshake offered a download, which never uses it, or
            // one connection that had sent 40 messages of 100 octets.
            //
            // What the peer's whole segments leave of more than that is a frame: once its next segment fits, Linux
            // sends all that does, the rest as a smaller one behind the whole ones (tcp_mss_split_point), and into a
            // turn of 1448 octets 1440 and 8 where its segments are a little shorter than ours. Not one that was seen
            // to leave the rest (leavesRest): a sender of messages. Counted as two frames, a turn for one of 1200
            // octets was a ring of two frames whole, and nobody had one beside it.
            auto const held = [&](Conn const& connection, std::size_t segment) -> std::size_t {
                if(!connection.ringTurn.due && partUsedUp(connection)) { return 0; }
                std::size_t const promised = connection.ringTurn.due ? segment : leftOf(connection);
                std::size_t const sent     = largestSegment(connection);
                if(connection.ringTurn.leavesRest) {
                    return std::max<std::size_t>(1, promised / sent) * ringSegment;
                }
                return (promised + sent - 1) / sent * ringSegment;
            };
            // Of a ring of two what the last pass offered holds its turn until the next has looked, when the looks come
            // late: given on after a round trip, two were on their way and a third was offered one of their frames.
            bool const holds = [&] {
                if constexpr(smallRing) { return messages_ != 0 || lately(look_.lateAt, now); }
                return false;
            }();

            // Not while its messages still fit what it has left: given turns all the same, two connections that sent
            // one every 50 ms held a ring of two frames, and an upload beside them moved 0.9 Mbit/s instead of 4.5.
            // `rests`: more than a turn left, offered when fewer received.
            std::size_t used  = 0;
            std::size_t rests = 0;
            for(Conn const& connection : conns) {
                if(!hasPart(connection, now) && !(holds && connection.ringTurn.counted)) {
                    continue;
                }
                std::size_t const segment = fullSegment(connection);
                (leftOf(connection) > segment ? rests : used) += held(connection, segment);
            }
            for(;;) {
                Conn* next = nullptr;
                for(Conn& connection : conns) {
                    if(hasPart(connection, now) && takesTurns(connection)
                       && !connection.ringTurn.due && stopped(connection)
                       && connection.rx.freeSpace() >= fullSegment(connection)
                       && (next == nullptr || turnsSince(connection) > turnsSince(*next)))
                    {
                        next = &connection;
                    }
                }
                if(next == nullptr) { return; }
                std::size_t const segment = fullSegment(*next);
                next->ringTurn.due        = true;
                next->ringTurn.place      = ++turnsGiven_;
                std::size_t const more    = held(*next, segment);   // none before
                // Nothing held at all: a turn, whatever the ring - one smaller than two segments stopped them all.
                // One that does not fit yet is still the first once it does: one whose turn takes more frames than
                // the others' never had room while they went on past it.
                //
                // The rests leave room for one turn, whatever they are: they cannot be taken back, a sender of full
                // segments has used them up in a few of its own, and the turns of all waited for a slow one. One sent
                // 100 octets every 50 ms and had opened alone: eight uploads into a ring of eight frames stood still
                // for five seconds, for as long as it sent with 20 octets.
                std::size_t const ring   = ringForReceivers();
                std::size_t const taken  = more + turnReserve(ring);
                std::size_t const others = used + std::min(rests, ring - std::min(ring, taken));
                if(others != 0 && others + taken > ring) {
                    next->ringTurn.due = false;
                    return;
                }
                used += more;
            }
        }
    }

    // A turn given at the start of the pass whose room is gone before it was told: another connection's ring took the
    // arena's blocks. Told all the same, the window update repeated the last acknowledgement - to the peer a duplicate
    // (RFC 5681 section 2) - and the turn was spent on it. It is given again once there is room, first as before.
    void withdrawTurn([[maybe_unused]] Conn& connection) const {
        if constexpr(sharesLinkRing) {
            if(connection.ringTurn.due && connection.rx.freeSpace() < fullSegment(connection)) {
                connection.ringTurn.due = false;
            }
        }
    }

    // What giveTurns keeps free beside the turns: two segments, but never so much that fewer than two turns fit at
    // once - a ring of three segments keeps one, a ring of two none. Kept whole, a receive buffer of two frames (a
    // 10BASE-T1S MAC-PHY's) gave a turn only while nothing at all was held: one segment at a time for every upload
    // together, each its own round trip - four uploads moved 4.6 Mbit/s of a 10 Mbit/s segment, 8.4 with two turns
    // at once (test_sim_ring_segment, `onASegment`).
    [[nodiscard]] static constexpr std::size_t turnReserve(std::size_t ring) {
        return std::min(2 * ringSegment,
                        ring > 2 * ringSegment ? ring - 2 * ringSegment : std::size_t{0});
    }

    // How many turns were given since this connection's last. In the order they were given (giveTurns), not told: they
    // are told in the order of the slots, and of those told in one pass the first was always the one whose turn lay
    // furthest back. Of twelve uploads on a ring of ten frames it had twice the turns of the others.
    [[nodiscard]] std::uint32_t turnsSince(Conn const& connection) const {
        return turnsGiven_ - connection.ringTurn.number;
    }

    // The largest segment of the peer's (giveTurns).
    static void noteSegmentSize([[maybe_unused]] Conn&       connection,
                                [[maybe_unused]] std::size_t size) {
        if constexpr(sharesLinkRing) {
            connection.ringTurn.largest = static_cast<std::uint16_t>(
              std::max<std::size_t>(connection.ringTurn.largest,
                                    std::min<std::size_t>(size, 0xffffU)));
        }
    }

    // A connection that has sent octets of its own (past its SYN): an echo, a reply. Only there an acknowledgement
    // held for the application's turn finds data to ride on; held on an upload that is answered with nothing, the
    // peer waited for it - four uploads beside four downloads moved a third less.
    [[nodiscard]] static bool answers(Conn const& connection) {
        return seqGt(highestSent(connection), connection.iss + 1U);
    }

    // One more that receives, and whether it is one that answers: one that sent octets of ours within the time an
    // acknowledgement may be delayed. Not whether it ever did (answers): an upload that was greeted once takes all the
    // same (acknowledge).
    [[gnu::always_inline]] void countReceiver(Conn const&                 connection,
                                              [[maybe_unused]] time_point now) {
        ++receivers_;
        if constexpr(Conn::ringOfThree) {
            if(!lately(connection.lastDataSent, now)) { ++silent_; }
        }
    }

    // A turn given and not yet told.
    [[nodiscard]] static bool turnToTell(Conn const& connection) {
        if constexpr(sharesLinkRing) {
            return connection.ringTurn.due;
        } else {
            return false;
        }
    }

    // An acknowledgement held for the connection's next turn (acknowledge) once the receivers no longer take turns: no
    // turn comes to take it along, and the peer, its part used up, waits for the acknowledgement as it does with an
    // even part. Left to the delayed one's timer, an upload beside connections that send a segment now and then stood
    // still for tcpDelayedAck each time their turns ran out (test_sim_arena_close). One that is due is the timer's,
    // which this pass has asked already: refused by the driver there (stillOwed), it was tried again here, twice a
    // pass.
    [[nodiscard]] bool heldForNoTurn([[maybe_unused]] Conn const& connection,
                                     [[maybe_unused]] time_point  now) const {
        if constexpr(sharesLinkRing) {
            return connection.ackDueAt.set() && !connection.ackDueAt.reached(now)
                && partUsedUp(connection) && !takesTurns(connection) && !answers(connection);
        } else {
            return false;
        }
    }

    // Less than a segment is left of what it was offered, nothing came for a while, and there is room for one: it is
    // told, as one that takes turns is given one then (giveTurns). The step of a window update may be more than that
    // rest leaves of the part, and untold it counted as waiting for as long as it was open (hasPart): a connection its
    // application had closed, its peer silent with 456 octets left, halved the ring for an upload beside it for the
    // whole of FIN-WAIT-2 (fuzz_tcp_ring).
    //
    // However little the window grows by that, where RFC 9293 section 3.8.6.2.2 suggests a lower bound: what is told
    // has room for a full segment, so that no small one answers it, and a sender whose next segment does not fit waits
    // for it (Linux v6.12, tcp_snd_wnd_test), without it until its probe timer runs out, 200 ms or more.
    [[nodiscard]] bool quietWithARest([[maybe_unused]] Conn const& connection,
                                      [[maybe_unused]] std::size_t room,
                                      [[maybe_unused]] time_point  now) const {
        if constexpr(sharesLinkRing) {
            // As the window field says it, in its unit, rounded down.
            std::uint8_t const shift = connection.wscaleOk ? connection.rcvShift : 0;
            return partUsedUp(connection) && !receiving(connection, now)
                && ((room >> shift) << shift) >= fullSegment(connection);
        } else {
            return false;
        }
    }

    // Less than a segment is left of what it was offered, so that its peer waits, and there is room for one more: it is
    // told, as RFC 9293 section 3.8.6.2.2 has it (Eff.snd.MSS). The step of a window update is two segments otherwise:
    // one at a time drew up to 70 % more acknowledgements from a stream whose peer had not used its window up. For one
    // that waited, an increase between the two went untold until the delayed acknowledgement's timer: an application
    // that reads messages of half its queue of 8 KiB got about 30 a second.
    [[nodiscard]] bool waitsForASegment(Conn const& connection,
                                        std::size_t room,
                                        std::size_t advertised,
                                        std::size_t step) const {
        return room > advertised && room - advertised >= std::min<std::size_t>(step, connection.mss)
            && offeredLessThanASegment(connection);
    }

    // Octets came, or the connection opened: it has a part from now on, not from the next pass. Counted once a pass,
    // whatever became of its claim since the count: one that ran out, or was given up (offeredAgain), before the next
    // segment came counted twice, and a lone upload was offered half the ring.
    [[gnu::always_inline]] void noteReceiving(Conn&      connection,
                                              time_point now) {
        if constexpr(sharesLinkRing) {
            if(!std::exchange(connection.ringTurn.counted, true)) {
                countReceiver(connection, now);
            }
            connection.ringTurn.offeredAt = now;   // by the handshake
            connection.receivingUntil     = now + Traits::tcpReceivingFor;
        }
    }

    // What is left of the window the peer was offered takes no full segment.
    [[gnu::always_inline]] [[nodiscard]] bool
    offeredLessThanASegment(Conn const& connection) const {
        return !seqGt(connection.rcvAdv, connection.rcvNxt)
            || connection.rcvAdv - connection.rcvNxt < fullSegment(connection);
    }

    // The peer has no room left for a full segment: with a part of one or two segments the two that make an
    // acknowledgement due never come, and it waited for the delayed one's timer.
    [[gnu::always_inline]] [[nodiscard]] bool partUsedUp(Conn const& connection) const {
        if constexpr(sharesLinkRing) {
            return offeredLessThanASegment(connection);
        } else {
            return false;
        }
    }

    // Two full segments of the peer's since the last acknowledgement (acknowledge).
    [[gnu::always_inline]] [[nodiscard]] static bool secondSegmentCame(Conn const& connection) {
        return connection.unackedBytes + 2U * dataOptionBytes(connection) >= 2U * connection.mss;
    }

    // A link whose ring holds fewer than three of the peer's full segments, and room for one more of them, not two, in
    // what this connection was offered: the acknowledgement of this one goes at once, the sender's next segment waits
    // for it (on a turn of one segment, a smaller one: the sender's Nagle holds the rest until it is acknowledged).
    // Held for a second segment as RFC 5681 section 4.2 allows (and Linux does: __tcp_ack_snd_check, "more than one
    // full frame received"), all the ring offers is sent as a pair, and each pair waits a round trip: one upload over a
    // 10BASE-T1S segment into a receive buffer of two frames moved 6.2 Mbit/s against 8.4 acknowledged one by one
    // (test_sim_ring_segment, `onASegment`). Not on a larger ring: its parts of two segments are those of several
    // receivers, who keep the ring busy between them, and every second acknowledgement more was bus time the device had
    // not - four uploads over a simulated W5500 moved a tenth less. Not where the connection answers either: its answer
    // takes the acknowledgement along.
    [[gnu::always_inline]] [[nodiscard]] bool lastSegmentOfPart(Conn const& connection) const {
        if constexpr(smallRing) {
            std::size_t const segment = fullSegment(connection);
            return seqGt(connection.rcvAdv, connection.rcvNxt)
                && connection.rcvAdv - connection.rcvNxt < 2 * segment;
        } else {
            return false;
        }
    }

    // The window a reset is judged in: Linux's tcp_sequence, which tcp_validate_incoming asks before its reset rule -
    // from RCV.WUP ("before(end_seq, tp->rcv_wup)" is dropped) to RCV.NXT + RCV.WND ("after(seq, tp->rcv_nxt +
    // tcp_receive_window(tp))" is dropped), both ends in: the first step's window for a segment without octets
    // (acceptability). Outside it a reset is ignored; inside, it resets at RCV.NXT or the right-most SACK block's end
    // and is challenged anywhere else. RFC 5961 section 3.2 challenges only RCV.NXT < SEG.SEQ < RCV.NXT + RCV.WND and
    // drops the rest. The right edge is where a sender that gives up resets (sendRstFor: SND.MAX) once its last octets
    // filled the window and no SACK block reaches there (no block, or the octets before them missing too); dropped,
    // this end's connection stayed open until its own retransmission limit or user timeout. Challenged, the sender -
    // closed by then - answers with a reset at the challenge's acknowledgement, RCV.NXT (RFC 9293 section 3.10.7.1),
    // which resets. From RCV.WUP on behind RCV.NXT a reset was numbered before the peer heard of what arrived since.
    // Judged by SEG.SEQ alone at both ends, as the other rules of the reset are: Linux asks the left edge of the
    // segment's end, which for a reset without octets - all that Linux and this stack send - is SEG.SEQ. A sender off
    // the path gains nothing to reset by: the challenge goes to the peer, under the connection's limit.
    [[NET_COLD]] bool resetInWindow(Conn const& connection,
                                    Seq         seq) const {
        return seqGeq(seq, connection.rcvWup)
            && seqLeq(seq,
                      connection.rcvNxt + static_cast<std::uint32_t>(receiveWindow(connection)));
    }

    // A reset at the right edge of the right-most SACK block resets, as one at RCV.NXT does - Linux's
    // tcp_validate_incoming ("RFC 5961 3.2 (extend to match against (RCV.NXT - 1) after a FIN and SACK too if
    // available)": the furthest end_seq of tp->selective_acks, where tcp_is_sack), a deviation from RFC 5961 section
    // 3.2, which resets at RCV.NXT alone. A sender that gives up numbers its reset at the highest it sent (sendRstFor;
    // Linux's tcp_acceptable_seq: SND.NXT, no further than the window's end), and when this end has SACKed all of
    // that but a hole, that number is the end of the right-most block, not RCV.NXT; with the ring out of room it is
    // the right edge of the window too, which the window of the challenge left out then: the reset was dropped
    // (tcp_rst_ignored) and this end's connection stayed open until its own retransmission limit or user timeout
    // (test_sim_tcp, 'scarce, ten clients', seeds 1 to 100: 17 of its 30 ignored resets). Only while SACK is agreed
    // (tcp_is_sack: no block is reported otherwise), and asked only of a reset inside the window (resetInWindow, as
    // Linux asks tcp_sequence first: RCV.NXT + RCV.WND itself is in it, beyond it nothing) - a block parked from a
    // segment that ran past the right edge moves the number nowhere outside the window. Judged by SEG.SEQ alone, as
    // the other two rules of the reset are. An off-path sender gains one exact number to hit beside RCV.NXT, and only
    // while out-of-order data is parked.
    [[NET_COLD]] bool atRightmostSackEdge(Conn const& connection,
                                          Seq         seq) const {
        if constexpr(Traits::tcpSack) {
            return connection.sack.ok && seq == ooo_.rightmostSackEdge(connection);
        } else {
            return false;
        }
    }

    // Whether `answeredAt` - one connection's (or one handshake's) last answer of the limited kind - lies less than
    // tcpOutOfWindowAckInterval back; if not, now is the answer's time. Linux's __tcp_oow_rate_limited with its
    // last_oow_ack_time (tcp_invalid_ratelimit, HZ/2 by default: tcp_ipv4.c, tcp_sk_init): an answer held back
    // leaves the time where it was, so a steady stream of segments draws one answer every interval.
    [[nodiscard]] static bool answeredLately(Instant<Clock>& answeredAt,
                                             time_point      now) {
        if(answeredAt.set() && now - answeredAt.at() < Traits::tcpOutOfWindowAckInterval) {
            return true;
        }
        answeredAt = now;
        return false;
    }

    // An ACK carrying our current sequence state, sent in response to something
    // that *might* be an attack. Only a peer that can actually see the reply
    // learns anything from it, which is what makes it a proof of on-path
    // presence rather than a free connection kill.
    //
    // Rate limited because the attacker chooses how often it fires (RFC 5961 section 7, ACK throttling): one a
    // connection every tcpOutOfWindowAckInterval, the limit the answer to a segment outside the window has, and the
    // same time with it (outOfWindowAckAt) - Linux's tcp_send_challenge_ack asks __tcp_oow_rate_limited with the
    // socket's last_oow_ack_time first. Never a budget the stack shares: that one was CVE-2016-5696 (Cao et al., "Off-
    // Path TCP Exploits: Global Rate Limit Considered Dangerous", USENIX Security 2016). A sender with a connection of
    // its own drained it with its own challenges, forged a segment into a connection it could not see and counted
    // the challenges its own connection then drew: one fewer, and the guess - the four-tuple, a sequence number in
    // the window, an acknowledgement in range, TS.Recent - was right. Linux keeps a stack-wide limit only per
    // network namespace, off by default and its count drawn at random each second when on, its documentation
    // saying it "can allow some side channel attacks and probably should not be enabled" (commit 79e3602caa6f,
    // tcp_challenge_ack_allowed; sysctl_tcp_challenge_ack_limit = INT_MAX in tcp_sk_init). This stack has none: what
    // all of it answers is bounded by its sizing instead - (tcpConnections + tcpBacklog) answers an interval -
    // which no sender moves.
    void sendChallengeAck(Conn&      connection,
                          time_point now) {
        if(answeredLately(connection.outOfWindowAckAt, now)) {
            ++host().stats.tcpChallengeAcksSkipped;
            return;
        }
        ++host().stats.tcpChallengeAcks;
        sendAck(connection, now);
    }

    TokenBucket<Clock> resetBudget_{Traits::tcpResetRate};

    // The frame packet for the segment being processed, when the driver gave
    // us ownership of it. Valid only for the duration of one onSegment call.
    Packet<Traits>* rxOwner_{nullptr};

    // False only when no connection can be accepted: no server connection is
    // established/CLOSE_WAIT and not yet handed out. Set where SYN-RCVD becomes
    // ESTABLISHED, cleared by an accept() sweep that found none on any port.
    bool acceptPending_{false};

    // A ring of two frames and the looks at it (noteLook): when the last one ended, what came since it, the last time
    // one of them came late or a datagram beside the segments, and that for the second time in a row. And whether the
    // driver has the turns told between two frames as well (tellTurns).
    struct Look {
        time_point     ended{};
        Instant<Clock> behindAt{};
        Instant<Clock> lateAt{};
        Instant<Clock> crowdedAt{};
        std::uint16_t  frames{0};
        std::uint16_t  segments{0};
        bool           leftUnread{false};
        bool           betweenFrames{false};
    };

    struct NoLook {};

    [[no_unique_address]] std::conditional_t<smallRing, Look, NoLook> look_{};

    struct NoneCounted {};

    // Of those that have a part of the link's ring, the ones that only take (countReceiver).
    [[no_unique_address]] std::conditional_t<Conn::ringOfThree, std::size_t, NoneCounted> silent_{};

    // The link MTU the connections were last cut down to (followLinkMtu), and the IPv4 address and the count of
    // IPv6 addresses lost they were last checked against (followAddress).
    std::uint16_t linkMtuSeen_{0};
    std::uint16_t pathMtuSeen_{0};   // followPathMtu
    std::size_t   receivers_{
      0};   // the connections that have a part of the link's ring (countReceivers)
    time_point countedAt_{};   // the start of the last pass (countReceivers)

    // How long the last two passes took (letsItStand): a short one behind a long one says nothing about the offers of
    // the long one.
    struct Passes {
        Millis32 last{0};
        Millis32 before{0};
    };

    [[no_unique_address]] std::conditional_t<sharesLinkRing, Passes, NoneCounted> passes_{};
    std::size_t   idle_{0};       // open connections that let their offers stand (countReceivers)
    std::size_t   messages_{0};   // octets those without one may send at any time (countReceivers)
    Conn const*   hasLess_{nullptr};       // chooseWhoHasLess
    Conn const*   nextHasLess_{nullptr};   // the same
    std::uint8_t  toldLess_{0};            // the offers hasLess_ was told since it took over
    bool          oneHasLess_{false};      // even parts are the whole ring
    std::uint32_t turnsGiven_{0};          // giveTurns
    // Where the next pass of service() begins: behind the last connection that sent data. The driver's staging ring
    // takes a few frames a pass, and what one connection stages the next finds taken: begun with the first of the
    // table every time, the passes gave that one what the link let go for as long as it had something to send, and
    // the last ones nothing, their acknowledgements included. Not one place further a pass: beside connections with
    // nothing to send, the one behind them would come first more often than the others.
    std::size_t  nextToSend_{0};
    std::uint8_t v6LostSeen_{0};
    Ipv4Address  addressSeen_{};

    // Try to hand the receive queue the packet this segment arrived in.
    // Returns the bytes accepted, or 0 to mean "copy it instead".
    std::size_t tryKeepSegment(Conn&                connection,
                               std::span<std::byte> fresh) {
        // Nor for a connection nobody reads (TcpConnection::queueReceived).
        if(rxOwner_ == nullptr || !*rxOwner_ || fresh.empty() || !connection.used) { return 0; }
        // The first of an empty queue whatever the arena can lend: it was asked for before the blocks went to others.
        // One frame a connection, until the application has read it. Not where it fills a hole: RCV.NXT would stop at
        // the data a SACK block reported behind it, which has no room either (TcpOutOfOrder::storable holds a segment
        // short of that only as far as the ring takes it).
        bool const first = connection.rx.canKeepFirst(fresh.size())
                        && ooo_.rightmostSackEdge(connection) == connection.rcvNxt;
        if(!first && fresh.size() > connection.rx.freeSpace()) { return 0; }

        auto const frame = rxOwner_->data();
        // spanContains, not raw pointer comparison: `fresh` may point into
        // the reassembly buffer rather than this packet, and ordering
        // pointers into different objects is unspecified - the very thing
        // Packet.hpp wrote spanContains to avoid.
        if(!spanContains(frame, fresh)) { return 0; }

        // Asked before the frame is taken: a refused frame stays exactly as it
        // was, so the copy path and anything after us still see the whole
        // thing (taking it first and restoring it on a refusal once restored
        // the window at 0 instead of the headroom and lost the tail).
        if(!first && !connection.rx.canKeepPacket(fresh.size())) { return 0; }
        // Nor when keeping it leaves fewer frame slots than out-of-order parking does (oooPoolReserve): a
        // connection the application does not read holds what it keeps for as long as that lasts - twenty of
        // Profile::Server's, three segments each, were more than its pool. Not merely the two the pool keeps for
        // answers (PacketPool::receiveReserve): the slots above them are the datagrams', and a kept segment gives
        // way to none (UdpDemux::makeRoom evicts datagrams only). Kept down to those two, the connections left a
        // DHCP server's ACK dropped at the reserve; kept down to three, given up for the next datagram to arrive -
        // and the lease ran out. Copied, the segment costs ring space only, which the window it came in already
        // promised (HybridRxQueue::freeSpace).
        static_assert(decltype(ooo_)::oooPoolReserve >= PacketPool<Traits>::receiveReserve + 2,
                      "the frame slots TCP leaves (oooPoolReserve) must include two for datagrams "
                      "above the answers' (PacketPool::receiveReserve)");
        if(host().pool != nullptr
           && host().pool->availableFor(Traits::ethMtu) < decltype(ooo_)::oooPoolReserve)
        {
            ++host().stats.tcpRxCopiedPoolReserve;
            return 0;
        }

        auto const     front = static_cast<std::size_t>(fresh.data() - frame.data());
        Packet<Traits> kept  = std::move(*rxOwner_);
        kept.remove_prefix(front);
        kept.shrink(fresh.size());
        connection.rx.keepPacket(std::move(kept), fresh.size());
        ++host().stats.tcpRxSegmentsKept;
        return fresh.size();
    }

    // RFC 6528 (see Isn.hpp). The 4-tuple goes into the hash so that observing
    // the ISN of one connection tells an attacker nothing about the next one.
    [[nodiscard]] std::uint32_t genIss(IpAddr        local,
                                       std::uint16_t localPort,
                                       IpAddr        remote,
                                       std::uint16_t remotePort,
                                       time_point    now) const {
        return IsnGenerator{host().secret}.generate(
          local,
          localPort,
          remote,
          remotePort,
          std::chrono::duration_cast<std::chrono::microseconds>(now.time_since_epoch()));
    }

    // The per-connection timestamp offset (RFC 7323 section 5.4): the ISN's
    // PRF over the same four-tuple with a tag in front (Isn.hpp), so neither
    // value reveals the other, and the offset of a reopened connection is the
    // old one.
    void initTimestampOffset(Conn& connection) const {
        if constexpr(Traits::tcpTimestamps) {
            connection.ts.offset
              = IsnGenerator{host().secret}.timestampOffset(connection.localIp(),
                                                            connection.localPort,
                                                            connection.remoteIp,
                                                            connection.remotePort);
        }
    }

    // Logging lives in its own functions so the log macro's expansion cannot
    // shadow the packet locals at the call site.
    void reportPoolFull() {
        // Edge triggered on purpose: a SYN flood would otherwise let a remote
        // peer dictate the log rate, one line per refused SYN.
        if(poolFullReported_) { return; }
        poolFullReported_ = true;
        NET_LOG_E("tcp: connection pool full, refusing inbound connections");
    }

    // COUNTED as well as logged, and the counter is the point.
    //
    // This is the failure the wired traits warn about - the staging ring
    // fills, the first casualty is a SYN-ACK, and connections stop
    // establishing rather than merely slowing down. It used to leave a log
    // line and nothing else, so the only way to see it was with a debug probe
    // attached, which is exactly the situation the admin port and the
    // diagnostics page exist to remove. From the outside a dropped SYN-ACK is
    // indistinguishable from a device that is not listening.
    void reportSynAckDropped() {
        ++host().stats.tcpSynAckDropped;
        NET_LOG_W("tcp: SYN-ACK could not be sent (link backpressure)");
    }

    // Detect a peer that stopped answering, and give its slot back.
    //
    // An established connection has no natural timeout: TCP is happy to sit
    // idle forever. That is fine on a workstation and not fine on a device
    // with a fixed, small connection pool - a peer that vanishes silently
    // (crashed, or walked out of radio range mid-session) holds its slot until
    // the device reboots, and an attacker who opens connections and then says
    // nothing holds *all* of them, which costs them almost nothing.
    //
    // The probe is the standard trick: an ACK one byte behind our sequence
    // number, which a live peer must answer with an ACK of its own and which
    // carries no data, so it cannot confuse the peer's stream.
    //
    // Returns false when the connection was given up on (the caller must stop
    // touching it this tick).
    bool keepalive([[maybe_unused]] Conn&      connection,
                   [[maybe_unused]] time_point now) {
        // `if constexpr`, not `if`. The value is a compile-time constant, so
        // with keepalive disabled the whole body below - the probe builder, the
        // give-up path, the counters - is DISCARDED rather than left for the
        // optimiser to notice. Every other feature gate in this stack is
        // written this way (TcpFeatures, FaultInjection, tcpDelayedAck); this
        // one was the exception.
        if constexpr(Traits::tcpKeepaliveIdle.count() == 0) {
            return true;
        } else {
            // With data in flight the retransmission timer is the liveness
            // check, and a probe - an ACK for a byte already sent - draws a
            // duplicate ACK from a live peer; three probes used to trigger
            // fast retransmit and halve cwnd with no loss at all. In flight past a rewound SND.NXT too (highestSent);
            // not the octet of a window probe, the one past SND.NXT while the window is shut (persisting): a peer
            // that answers none of those is the keepalive's.
            if(connection.sndNxt != connection.sndUna
               || (!persisting(connection) && highestSent(connection) != connection.sndUna))
            {
                return true;
            }

            // First probe after the idle time; each further probe one interval
            // later. Compared in the clock's own unit: chrono converts the
            // milliseconds up (a multiply), where casting the silence down to
            // milliseconds was a 64-bit division per connection per pass.
            auto const silentFor = now - connection.lastHeard;
            auto const due
              = Traits::tcpKeepaliveIdle + connection.keepalives * Traits::tcpKeepaliveInterval;
            if(silentFor < due) { return true; }
            // One probe an interval at most, the give-up too: a stall longer than the whole schedule made every
            // probe due at once.
            if(connection.keepalives != 0 && !connection.keepaliveNextAt.reached(now)) {
                return true;
            }

            if(connection.keepalives >= Traits::tcpKeepaliveProbes) {
                ++host().stats.tcpKeepaliveGiveups;
                abort(connection,
                      now,
                      /*tellPeer=*/true,
                      TcpCloseReason::keepalive);   // the peer is not there
                return false;
            }
            // The one before went unanswered: the next hop may have a new hardware address (doubtRetries).
            if(connection.keepalives != 0) { l3().doubtReachable(connection.remoteIp, now); }
            ++connection.keepalives;
            connection.keepaliveNextAt = Instant<Clock>{now + Traits::tcpKeepaliveInterval};
            ++host().stats.tcpKeepaliveProbes;
            sendKeepaliveProbe(connection, now);
            return true;
        }
    }

    // RFC 9293 section 3.8.3. Only a connection with something to deliver can
    // be stuck: unacknowledged data, or data queued behind a peer's zero
    // window. An idle connection is the keepalive's business. Returns false
    // when the connection was aborted.
    [[NET_WARM]]
    bool withinUserTimeout([[maybe_unused]] Conn&      connection,
                           [[maybe_unused]] time_point now) {
        if constexpr(Traits::tcpUserTimeout.count() == 0) {
            return true;
        } else {
            // By the highest octet sent, not by SND.NXT: a timeout after a path-MTU rewind sends from SND.UNA with
            // SND.NXT left there, and until the peer acknowledges that, nothing moves it. Taken for nothing owed,
            // each pass started the clock afresh, and only the retransmission limit ended the connection: nine
            // minutes at a timeout of tcpRtoMax.
            bool const inFlight = highestSent(connection) != connection.sndUna;
            bool const blocked  = connection.sndWnd == 0 && connection.tx.size() != 0;
            if(!inFlight && !blocked) {
                // Nothing owed: the clock starts here. Left at the last acknowledgement, a quiet spell longer than
                // the timeout counted against the next send, and reset the connection on the pass after it.
                connection.lastProgress = now;
                return true;
            }
            if(now - connection.lastProgress < Traits::tcpUserTimeout) { return true; }
            ++host().stats.tcpUserTimeouts;
            abort(connection, now, /*tellPeer=*/true, TcpCloseReason::userTimeout);
            return false;
        }
    }

    // An empty segment one byte behind snd_nxt: harmless to a live peer,
    // unanswerable by an absent one. SND.NXT - 1 (RFC 9293 section 3.8.4) is SND.UNA - 1 here (keepalive: nothing
    // in flight), the number BSD's tcp_keepalive and Linux's tcp_xmit_probe_skb send at - behind the peer's RCV.NXT
    // whatever was sent before, so that the peer's first step refuses it and answers (Tcp::refuse).
    void sendKeepaliveProbe(Conn&      connection,
                            time_point now) {
        emit(connection, tcp_flag::ack, connection.sndNxt - 1, {}, now);
    }

    // ---- out-of-order receive cache ---------------------------------------
    //
    // Segments that arrived while a hole was being repaired, and the SACK
    // blocks they let us report. See TcpOutOfOrder.hpp - it is a container with
    // an eviction policy, and it reads better away from the state machine.
    TcpOutOfOrder<Traits, Conn, maxSackBlocks> ooo_{};

    [[nodiscard]] std::size_t collectSackBlocks(Conn const&             connection,
                                                std::span<TcpSackBlock> out) const {
        return ooo_.collectSackBlocks(connection, out);
    }

    // ---- congestion control (RFC 5681) ------------------------------------
    //
    // Why there is a congestion window, and the arithmetic over it (window,
    // MSS, RTO), is in TcpCongestion.hpp. What an ACK covering new data does
    // to it stays here, because in recovery it also sends.

    // An ACK that covered new data.
    void onAckAdvanced(Conn&         connection,
                       std::uint32_t acked,
                       time_point    now) {
        if(connection.fastRecovery) {
            if(seqGeq(connection.sndUna, connection.recover)) {
                // Everything outstanding when the loss was detected is now
                // acknowledged: leave recovery and shrink back to ssthresh.
                connection.fastRecovery = false;
                connection.cwnd         = connection.ssthresh;
                // Without SACK the next three duplicates are taken for a loss, though a path that reorders can draw
                // them with copies the recovery sent for nothing; with it, a loss shows itself by blocks
                // (answersACopy) - where the peer keeps what comes out of order. From one that has no room for it no
                // block comes, and the loss probe or the timer finds the loss.
                if(!sackActive(connection)) { connection.recover = connection.sndUna - 1U; }
                if constexpr(Traits::tcpLossProbe) {
                    // "RACK persists using the inflated RACK.reo_wnd for up to 16 loss recoveries".
                    auto& rack = connection.probe;
                    if(rack.reorderPersist != 0) {
                        --rack.reorderPersist;
                        if(rack.reorderPersist == 0) { rack.reorderMultiplier = 1; }
                    }
                }
                if constexpr(Traits::tcpSack) {
                    connection.sack.retxPtr     = connection.sndUna;
                    connection.sack.rescueAfter = connection.sndUna;
                }
            } else if(sackActive(connection)) {
                // A partial ACK during SACK recovery needs no cwnd arithmetic:
                // cwnd never left ssthresh, and `pipe` has just fallen by what
                // was acknowledged. Send whatever that room allows.
                noteRepairArrived(connection, now);
                reduceInProportion(connection, acked, /*advances=*/true);
                sackRecovery(connection, now);
            } else {
                // A partial ACK means there is another hole behind this one
                // (NewReno). Send the next missing segment immediately rather
                // than waiting for a timeout, and deflate by what was acked.
                connection.cwnd = (connection.cwnd > acked)
                                  ? (connection.cwnd - acked + connection.mss)
                                  : connection.mss;
                resendOldest(connection, now);
            }
            return;
        }

        if(connection.rtoRecovery) {
            if(seqGt(connection.sndUna, connection.repairNext)) {
                connection.repairNext = connection.sndUna;
            }
            if(forwardRtoAcked(connection, acked, now)) { return; }
            // Everything that was in flight when the timer ran out is acknowledged.
            if(seqGeq(connection.sndUna, connection.recover)) { endTimeoutRepair(connection); }
        }

        if(connection.cwnd < connection.ssthresh) {
            // Slow start: one more segment's worth per acknowledged segment,
            // so the window doubles every round trip.
            connection.cwnd += std::min<std::uint32_t>(acked, connection.mss);
        } else {
            // Congestion avoidance: roughly one extra segment per round trip.
            connection.cwnd += std::max<std::uint32_t>(
              1U,
              (static_cast<std::uint32_t>(connection.mss) * connection.mss)
                / std::max<std::uint32_t>(connection.cwnd, 1U));
        }
        // Never grow past what the send buffer could ever put in flight.
        connection.cwnd = std::min<std::uint32_t>(connection.cwnd, 0xffff0000U);
    }

    // ---- SACK, sender side (RFC 6675) -------------------------------------
    //
    // The scoreboard - what the peer reported holding, `pipe`, the next hole -
    // is in TcpSack.hpp. Sending the repairs is here.

    // Send one hole. False when there is nothing to send or the frame could
    // not be handed to the driver.
    bool retransmitNextHole(Conn&      connection,
                            time_point now) {
        if constexpr(!Traits::tcpSack) {
            return false;
        } else {
            auto const hole = nextHole(connection, connection.sack.retxPtr);
            if(!hole) { return false; }
            Seq const         start  = hole->start;
            std::size_t const offset = start - connection.sndUna;
            // Only data the send ring still holds can be retransmitted. A hole that reaches past it ends in
            // the FIN's sequence number (the FIN goes out behind unacknowledged data): its data is sent, the
            // FIN itself is the timer's.
            if(offset >= connection.tx.size()) { return false; }
            std::size_t const seglen
              = std::min<std::size_t>({hole->length,
                                       static_cast<std::size_t>(effectiveMss(connection)),
                                       connection.tx.size() - offset});
            if(seglen == 0) { return false; }
            if(!handedOn(emit(connection,
                              tcp_flag::ack | tcp_flag::psh,
                              start,
                              {},
                              now,
                              RingSource{offset, seglen, true})))
            {
                connection.repairOwed = true;
                return false;
            }
            ++host().stats.tcpSackRetransmits;
            ++host().stats.tcpSegmentsSent;
            noteResent(connection, start, seglen, /*ofRecovery=*/true);
            // A retransmission makes any in-flight Karn measurement ambiguous.
            // With timestamps that no longer matters, but the flag has to go
            // either way.
            connection.rttTiming    = false;
            connection.sack.retxPtr = start + static_cast<std::uint32_t>(seglen);
            // The oldest octet sent again restarts the timer, as entering the recovery and fast retransmit do: it
            // waits for this copy now (Linux v6.12 tcp_output.c, tcp_xmit_retransmit_queue: "skb == rtx_head"
            // re-arms it at icsk_rto). Left running from the last partial acknowledgement, it ran out while the
            // repair was on its way - a timeout, and slow start from one segment, for a hole already repaired.
            if(start == connection.sndUna) { connection.rtoDeadline = now + connection.rto; }
            if constexpr(Traits::tcpLossProbe) {
                // What detectLostRetransmission goes by: when a hole last left again, what had been sent by then
                // and by the repair of the hole at SND.UNA; and which of the holes' retransmissions left after
                // that one.
                auto& rack         = connection.probe;
                rack.holeSentAt    = now;
                rack.lastSentAfter = highestSent(connection);
                if(start == connection.sndUna) {
                    rack.sentAfter     = rack.lastSentAfter;
                    rack.laterHoles    = connection.sack.retxPtr;
                    rack.laterHolesOut = 0;
                    rack.forgetVerdict();
                } else {
                    rack.laterHolesOut += static_cast<std::uint32_t>(seglen);
                }
            }
            return true;
        }
    }

    // RFC 6675, NextSeg rule (4): when no hole below what the peer holds is left to send and there is no new
    // data, "we provide the opportunity for a single 'rescue' retransmission per entry into loss recovery ...
    // one segment of up to SMSS octets that MUST include the highest outstanding unSACKed sequence number".
    // What lies above every block is not known to be lost and is no hole (nextHole) - but a lost TAIL draws no
    // further report, and without this one segment the recovery ends in the retransmission timer. "If HighACK is
    // greater than RescueRxt": not before the acknowledgement has passed the entry's first retransmission
    // (rescueAfter) - sent at the entry, the rescue went out beside the hole while the tail it repeated was still
    // on its way, and arrived twice. "HighRxt MUST NOT be updated": it is not counted as sent again, the tail was
    // in `pipe` already. The octets sent, 0 for none.
    std::uint32_t rescueRetransmission(Conn&      connection,
                                       time_point now) {
        if constexpr(!Traits::tcpSack) {
            return 0;
        } else {
            auto& sack = connection.sack;
            if(!seqGt(connection.sndUna, sack.rescueAfter)) { return 0; }
            // What a repair overtook is a hole up to `recover` (nextHole): the tail goes, or went, as one.
            if(Sack::overtaken(connection)) { return 0; }
            // The highest octet any SACK covers - without a block, nothing above SND.UNA is held.
            Seq const top
              = sack.count == 0 ? connection.sndUna : sack.blocks[sack.count - 1U].right;
            // The tail of the flight the recovery began with: what rule (2) sent since lies above `recover`, left
            // within the last round trip and is not "loss at the end of the window" (the RFC's section 9) - sent
            // again it reached the peer twice. The RFC's "highest outstanding" octet would be that new data's.
            Seq const tail = seqLt(connection.recover, connection.sndNxt) ? connection.recover
                                                                          : connection.sndNxt;
            if(!seqGt(tail, top)) { return 0; }   // the peer holds the tail
            std::size_t const flight = connection.sndNxt - connection.sndUna;
            // Rule (2) comes first: new data that waits goes out instead (the caller's flush sends it).
            if(connection.tx.size() > flight) { return 0; }
            std::size_t const seglen
              = std::min<std::size_t>(tail - top,
                                      static_cast<std::size_t>(effectiveMss(connection)));
            Seq const         start  = tail - static_cast<std::uint32_t>(seglen);
            std::size_t const offset = start - connection.sndUna;
            // A FIN in flight has the last sequence number and no octet in the ring: that tail is the timer's.
            if(offset + seglen > connection.tx.size()) { return 0; }
            if(!handedOn(emit(connection,
                              tcp_flag::ack | tcp_flag::psh,
                              start,
                              {},
                              now,
                              RingSource{offset, seglen, true})))
            {
                connection.repairOwed = true;
                return 0;
            }
            ++host().stats.tcpSegmentsSent;
            ++host().stats.tcpSackRetransmits;
            noteResent(connection, start, seglen, /*ofRecovery=*/true);
            connection.rttTiming = false;
            sack.rescueAfter     = connection.recover;
            return static_cast<std::uint32_t>(seglen);
        }
    }

    // Fill every hole the scoreboard shows, as fast as `pipe` allows.
    //
    // This is the loop that repairs a window with several losses in it without
    // waiting a round trip per hole: every hole is already known, so the only
    // thing rationing them is how much the congestion window says may be in
    // the network at once.
    //
    // RFC 6675 step (C) sends "If cwnd - pipe >= 1 SMSS"; here a segment goes while `pipe` is below cwnd - the window's
    // last fraction rounded up to a segment, as outside a recovery (usableWindow): at most one segment more in the
    // network than the window, the allowance a window counted in packets gives (Linux v6.12, tcp_output.c:
    // tcp_xmit_retransmit_queue and tcp_cwnd_test send while tcp_packets_in_flight is below it). Held to a whole
    // segment's room, a simulated megabyte at 5 % loss took 8 to 14 % longer (median, 90th percentile of 30 runs; a
    // send buffer of 16 KB), with 64 timeouts against 55. The price: a roomy window into a 1 Mbit/s bottleneck with a
    // queue of eight frames (test_sim_tcp) takes 2 to 7 % longer, with twice the timeouts. NextSeg's order: a hole
    // (rules 1 and 3), the rescue (4); with no octet SACKed neither rule (1) nor (3) has a hole below one: the rescue
    // goes - one per RescueRxt, the tail of the flight below `recover` - and nothing else; what is left waits for the
    // next acknowledgement or the timer, as in the RFC (filling the flight bottom-up instead repaired the tail a round
    // late and sent the rescue's segment twice). (C.4): what the rescue sent counts in `pipe` for the rest of this
    // acknowledgement - `pipe` itself does not see it, HighRxt is not moved.
    void sackRecovery(Conn&      connection,
                      time_point now) {
        if constexpr(Traits::tcpSack) {
            std::uint32_t rescued = 0;
            while(inTheNetwork(connection) + rescued < connection.cwnd) {
                if(connection.sack.count == 0 && !Sack::overtaken(connection)) {
                    std::uint32_t const sent
                      = rescued == 0 ? rescueRetransmission(connection, now) : 0U;
                    if(sent == 0) { break; }
                    rescued += sent;
                    continue;
                }
                if(retransmitNextHole(connection, now)) { continue; }
                std::uint32_t const sent = rescueRetransmission(connection, now);
                if(sent == 0) { break; }
                rescued += sent;
            }
        }
    }

    // A repair of the fast recovery was refused, by the driver or for want of a packet, and there is room again. The
    // acknowledgement that asked for it is gone, and where it was the last one under way nothing else sent the repair
    // before the retransmission timer ran out: with a full staging ring for a moment, a loss cost the timeout that fast
    // recovery is there to avoid. The hole at the front goes whatever `pipe` says, as at the entry (RFC 6675 step 4.3);
    // without a block nothing is known to be one, and the rescue goes (sackRecovery).
    [[NET_COLD]] void resumeRepair(Conn&      connection,
                                   time_point now) {
        connection.repairOwed = false;   // refused once more: owed once more
        if(!connection.fastRecovery) { return; }
        if(!sackActive(connection)) {
            resendOldest(connection, now);
            return;
        }
        if constexpr(Traits::tcpSack) {
            if((connection.sack.count != 0 || Sack::overtaken(connection))
               && !seqGt(connection.sack.retxPtr, connection.sndUna)
               && !retransmitNextHole(connection, now) && connection.repairOwed)
            {
                return;
            }
        }
        sackRecovery(connection, now);
    }

    // Entering loss recovery with a scoreboard: no cwnd inflation, because
    // `pipe` accounts for what left the network exactly rather than by
    // counting duplicate ACKs.
    void enterSackRecovery(Conn&      connection,
                           time_point now) {
        if constexpr(Traits::tcpSack) {
            connection.cwnd             = connection.ssthresh;
            connection.sack.retxPtr     = connection.sndUna;
            connection.sack.rescueAfter = connection.recover;   // no rescue beside the first hole
            beginProportion(connection);

            // RFC 6675 step (4.3): the first hole goes out whatever `pipe`
            // says. Recovery is entered with cwnd halved, so pipe is very often
            // already above it - and a recovery that sends nothing at all just
            // waits out the retransmission timeout, which is the single most
            // expensive outcome and precisely what fast recovery exists to
            // avoid.
            (void)retransmitNextHole(connection, now);
            // (4.3): "set both HighRxt and RescueRxt to the highest sequence number in the retransmitted segment".
            connection.sack.rescueAfter = connection.sack.retxPtr;
            sackRecovery(connection, now);

            // Keep the timer armed: if the repair is itself lost, the timeout
            // path is the only thing left.
            connection.rtoDeadline = now + connection.rto;
            connection.rtoRunning  = true;
        }
    }

    // The slots alloc() finds: free, or held by nobody and given up for a new connection.
    [[nodiscard]] std::size_t slotsToHave() const {
        return static_cast<std::size_t>(std::ranges::count_if(conns, [](Conn const& connection) {
            return !connection.used
                && (connection.state == TcpState::closed || connection.state == TcpState::finWait2
                    || (Traits::tcpTimeWaitGivesWay && connection.state == TcpState::timeWait));
        }));
    }

    // A free slot. Inbound handshakes do not compete for one until they
    // complete (the listen backlog, TcpBacklog.hpp), so a SYN flood leaves the
    // pool to the connections that exist and to the application's own
    // connect()s.
    //
    // Where a pair of blocks is the service class's (BufferArena::keepPair) the last slot is too, for who comes in at
    // one of its ports (`wayIn`; an open of the application's own is none): with blocks and no slot the port was shut
    // by as many clients that open and say nothing as there are slots. Whether a connection of the class is open makes
    // no difference: one let go of whose peer is gone keeps no more than what the peer has not acknowledged - the
    // pair is free for the next - but its slot until the last retransmission, and the client that comes back is let in
    // beside it.
    Conn* alloc(time_point now,
                bool       wayIn) {
        // An armed table_full (FaultInjection.hpp): as if every slot were held.
        if(FaultInjectorT<Traits::faultInjection>::instance().fire(FaultKind::tableFull)) {
            return nullptr;
        }
        if(!wayIn && arena_.keepsPair() && slotsToHave() < 2) { return nullptr; }
        Conn* lingering = nullptr;
        Conn* deserted  = nullptr;
        Conn* silent    = nullptr;
        for(auto& connection : conns) {
            if(connection.used) { continue; }
            if(connection.state == TcpState::closed) {
                // A slot can be free and not yet reset: a handshake nobody
                // accepted, closed (toClosed) earlier in the same receive batch,
                // before service() ran. Reset it here, or the new connection
                // starts with its predecessor's fields.
                if(!connection.pristine) { connection.resetState(); }
                connection.pristine = false;
                poolFullReported_   = false;   // arm the warning again
                connection.bindArena(arena_);
                return &connection;
            }
            // Nobody holds it and it is in TIME-WAIT: the one of those that has lingered longest.
            if(connection.state == TcpState::timeWait
               && (lingering == nullptr
                   || connection.timeWaitDeadline.at() < lingering->timeWaitDeadline.at()))
            {
                lingering = &connection;
            }
            // Nobody holds it and our side is done - every octet of ours and our FIN acknowledged (FIN-WAIT-2): the
            // one whose wait for the peer's FIN ends first. Nothing of the peer's moves that end (processSegment).
            if(connection.state == TcpState::finWait2
               && (deserted == nullptr
                   || connection.timeWaitDeadline.at() < deserted->timeWaitDeadline.at()))
            {
                deserted = &connection;
            }
            // For a client of the service class only, one of that class nobody holds whose peer does not answer: closed
            // by us, and timed out doubtRetries times in a row (any acknowledgement starts them again, and probes of a
            // shut window are none). The one heard of last the longest ago.
            if(wayIn && connection.portClass == PortClass::service
               && (connection.state == TcpState::finWait1 || connection.state == TcpState::closing
                   || connection.state == TcpState::lastAck)
               && connection.retries >= doubtRetries
               && (silent == nullptr || connection.lastHeard < silent->lastHeard))
            {
                silent = &connection;
            }
        }
        // None free. A connection in TIME-WAIT whose application has let go holds its slot for one thing only:
        // to acknowledge the peer's FIN again should our last acknowledgement have been lost. Refusing a new
        // connection for that is the worse trade - a client that closes first would get no more than
        // `tcpConnections / tcpTimeWait` connections a second - so the one that has lingered longest is given
        // up, as lwIP does (tcp_kill_timewait) and Linux beyond tcp_max_tw_buckets. RFC 9293 section 3.6.1 asks
        // for the full linger (MUST-13); this is a stated deviation, counted. Its cost: that peer's FIN, if it
        // is sent again, meets no connection and draws a reset. Traits::tcpTimeWaitGivesWay switches it off: the
        // linger is then always served out.
        //
        // Without one, a connection in FIN-WAIT-2 whose application has let go: it waits for the peer's FIN only,
        // and what the peer still sends is read by nobody. As many clients as there are slots, sending on behind
        // an answer that refused them, kept everybody else out for tcpFinWait2. The peer is told by the reset it
        // would have had at the end of that wait. A connection the application still holds, and one that still
        // has something to deliver, is never taken - but for the service class's (above). Its slots may be held by
        // others from before its first client came; then the client that lost its connection and comes back found
        // none until the last retransmission of the old one, two minutes. What the application had written and the
        // peer has not acknowledged is lost with it.
        Conn* taken = nullptr;
        if constexpr(Traits::tcpTimeWaitGivesWay) { taken = lingering; }
        if(taken != nullptr) {
            ++host().stats.tcpTimeWaitRecycled;
            toClosed(*taken);
        } else if(deserted != nullptr) {
            taken = deserted;
            ++host().stats.tcpFinWait2Recycled;
            abort(*taken, now, /*tellPeer=*/true, TcpCloseReason::finWait2);
        } else if(silent != nullptr) {
            taken = silent;
            ++host().stats.tcpSilentRecycled;
            abort(*taken, now, /*tellPeer=*/true, TcpCloseReason::retransmitLimit);
        } else {
            return nullptr;
        }
        taken->resetState();
        taken->pristine   = false;
        poolFullReported_ = false;
        taken->bindArena(arena_);
        return taken;
    }

    // Shared ring storage. Empty (and zero-sized) unless the traits ask for it.
    [[no_unique_address]] typename Conn::Arena arena_{};

    // Follows Traits::metrics like every other counter: absent, not merely
    // unread, in a build that does not report them.
    [[no_unique_address]] std::
      conditional_t<Traits::tcpArenaClassAccounting, std::size_t, AbsentMetric<1>> bulkPeak_{};
    [[no_unique_address]] std::
      conditional_t<Traits::tcpArenaClassAccounting, std::size_t, AbsentMetric<2>> servicePeak_{};

    // The connection a segment belongs to: by both addresses and both ports. Over IPv4 the host has one address
    // (the caller has checked that the segment came to it) and it is not compared - a connection opened before
    // the host had its address is still found. Over IPv6 it has several, and the same peer and ports to another
    // of them are another connection.
    [[NET_HOT]] Conn* find(IpAddr        localIp,
                           std::uint16_t localPort,
                           IpAddr        remoteIp,
                           std::uint16_t remotePort) {
        for(auto& connection : conns) {
            if(connection.state != TcpState::closed && connection.localPort == localPort
               && connection.remotePort == remotePort && connection.remoteIp == remoteIp
               && (remoteIp.isV4() || connection.localIp() == localIp))
            {
                return &connection;
            }
        }
        return nullptr;
    }

    // The connection to `remoteIp` on these ports, whichever of our addresses it has: for an ICMP error, which
    // quotes the segment it is about but is not handed up with the address that segment left from.
    Conn* findForPeer(std::uint16_t localPort,
                      IpAddr        remoteIp,
                      std::uint16_t remotePort) {
        for(auto& connection : conns) {
            if(connection.state != TcpState::closed && connection.localPort == localPort
               && connection.remotePort == remotePort && connection.remoteIp == remoteIp)
            {
                return &connection;
            }
        }
        return nullptr;
    }

    // The active listener on `port`, if any. Every question the engine asks
    // about a listener - is one there, what class does it give its connections,
    // may this port be listened on again - is this one scan, and asking it once
    // is what keeps "active" from being tested in three places that could
    // disagree.
    [[NET_WARM]] [[nodiscard]] Listener const* findListener(std::uint16_t port) const {
        for(auto const& listener : listeners) {
            if(listener.active && listener.port == port) { return &listener; }
        }
        return nullptr;
    }

    [[nodiscard]] bool hasListener(std::uint16_t port) const {
        return findListener(port) != nullptr;
    }

    // ---- the listen backlog (TcpBacklog.hpp) -------------------------------

    // A SYN on a listening port: a half-open in the backlog, and our SYN-ACK.
    // `issAtLeast`: when the SYN reopens a four-tuple in TIME-WAIT, one past the
    // old incarnation's FIN. RFC 9293 section 3.6.1 lets it reopen only if
    // the new ISS is "larger than the largest sequence number it used on the
    // previous connection incarnation"; M + F of the same four-tuple has moved
    // on by the 4 us ticks since, which after a transfer faster than 250 kB/s
    // is not far enough.
    // NET_COLD (Hot.hpp): the SYN path, out of the per-segment onSegment.
    [[NET_COLD]] void passiveOpen(IpAddr             local,
                                  IpAddr             src,
                                  Seg const&         segment,
                                  time_point         now,
                                  std::optional<Seq> issAtLeast = std::nullopt) {
        ++host().stats.tcpSynsReceived;
        // The SYN again of one that is not answered yet (sendOwedSynAcks): it may be another connection's by now, with
        // another ISN and other options.
        if(HalfOpen* waiting = backlog.find(local, segment.dport, src, segment.sport)) {
            if(!arenaTakesOneMore(classOfListener(segment.dport), now)) {
                ++host().stats.tcpArenaRefused;
            }
            waiting->active = false;
        }
        bool evicted = false;
        // An armed table_full (FaultInjection.hpp): as if the backlog were full of young handshakes.
        HalfOpen* half
          = FaultInjectorT<Traits::faultInjection>::instance().fire(FaultKind::tableFull)
            ? nullptr
            : backlog.take(now, Traits::tcpRtoMin, evicted);
        if(half == nullptr) {
            // No backlog at all (validateTraits: only without listeners).
            if constexpr(Traits::tcpBacklog == 0) {
                ++host().stats.tcpConnectionsRefused;
            } else {
                // Full of handshakes younger than the shortest retransmission timeout: their ACKs may be on the way
                // (TcpBacklog::take). The sender sends this SYN again.
                ++host().stats.tcpSynsBacklogFull;
            }
            return;
        }
        if(evicted) { ++host().stats.tcpHalfOpenRecycled; }
        *half          = HalfOpen{};
        half->active   = true;
        half->openedAt = now;
        half->remoteIp = src;
        half->setLocalIp(
          local);   // where the SYN was sent: where the SYN-ACK and all that follows come from
        half->localPort  = segment.dport;
        half->remotePort = segment.sport;
        half->irs        = segment.seq;
        // What the SYN offered - our SYN-ACK answers each option it carried
        // and nothing else. Its window is never scaled (RFC 7323 section 2.2).
        half->peerWindow = segment.window;
        half->peerMss    = segment.mss;
        half->peerWscale = segment.wscale;
        if constexpr(Traits::tcpTimestamps) {
            half->tsOk     = segment.tsPresent;
            half->tsRecent = segment.tsVal;
        }
        if constexpr(Traits::tcpSack) { half->sackOk = segment.sackPermitted; }
        Seq iss{genIss(local, segment.dport, src, segment.sport, now)};
        if(issAtLeast && !seqGeq(iss, *issAtLeast)) { iss = *issAtLeast; }
        half->iss          = iss;
        half->rto          = Millis32{Traits::tcpRtoStart};
        half->rtoDeadline  = now + half->rto;
        half->synAckOwed   = true;
        half->synAckUnsent = true;
        sendOwedSynAcks(now);
    }

    // The SYN-ACKs the driver's staging ring had no room for, as far as it has now, in the order their SYNs came: one
    // that just came goes behind those that wait. The time to send it again starts as it leaves.
    //
    // And the first ones of handshakes the arena has no blocks for (arenaTakesOneMore). A SYN-ACK would tell the peer
    // that it is connected; refused, its connect waited for its own SYN again, a second (RFC 6298 section 2), where the
    // blocks were gone for a pass: downloads grow until just the pair is left, and an upload's segment borrows of it
    // until it is read. A pair lets all in that wait, as it does those whose SYNs come while it is there: a SYN-ACK takes
    // no block, and whose request finds none waits in its frame (tryKeepSegment). So the arena is asked once a pass for
    // a class, not for each that waits, with its walk over the connections. The window is that of the moment.
    [[NET_COLD]] void sendOwedSynAcks(time_point now) {
        std::optional<bool> bulk;
        std::optional<bool> service;
        auto const          letsIn = [&](HalfOpen const& half) {
            PortClass const which = classOfListener(half.localPort);
            auto&           known = which == PortClass::service ? service : bulk;
            if(!known) { known = arenaTakesOneMore(which, now); }
            return *known;
        };
        while(!host().stagingFull()) {
            HalfOpen* first = nullptr;
            for(HalfOpen& half : backlog.entries) {
                if(half.active && half.synAckOwed
                   && (first == nullptr || half.openedAt < first->openedAt)
                   && (!half.synAckUnsent || letsIn(half)))
                {
                    first = &half;
                }
            }
            if(first == nullptr) { return; }
            first->rtoDeadline = now + first->rto;
            if(first->synAckUnsent) {
                first->synAckUnsent = false;
                first->window       = synAckWindow(*first);
            }
            sendSynAck(*first, now);
        }
    }

    // The backlog's SYN-ACK, the first or again; true when it was handed on. For a full staging ring none is built: it
    // is owed and goes when there is room (serviceBacklog) - left to the timer, a second passed first, and the peer's
    // SYN came again. One parked behind the peer's neighbour
    // resolution leaves with the timestamp it was built with and holds the wait in its round trip: the handshake
    // gives no RTT sample then (promote, sampleHandshake).
    bool sendSynAck(HalfOpen&  half,
                    time_point now) {
        half.synAckOwed = host().stagingFull();
        if(half.synAckOwed) { return false; }
        Dispatch const fate = sendHalfOpen(half, tcp_flag::syn | tcp_flag::ack, now);
        if(fate == Dispatch::refused) { reportSynAckDropped(); }
        if(fate == Dispatch::parked) { half.synAckParked = true; }
        return handedOn(fate);
    }

    // The window a SYN-ACK from the backlog offers: what a connection taken
    // from the pool now would (receiveWindow of a fresh one - the ring's byte
    // budget, and with a shared arena what it could borrow), at most 65535:
    // a SYN's window field is never scaled.
    [[nodiscard]] std::uint16_t synAckWindow(HalfOpen const& half) const {
        std::size_t room = Traits::tcpRxBytes;
        if constexpr(Traits::tcpSharedArena) {
            using Rx  = typename Conn::RxStorage;
            auto pair = Rx::PairGoes::nowhere;
            if constexpr(Traits::tcpArenaPromised != 0) {
                auto const ofService = [&](HalfOpen const& one) {
                    return classOfListener(one.localPort) == PortClass::service;
                };
                // As takePair() will ask; of the handshakes under way the one answered first is expected to end first.
                if(std::ranges::none_of(conns, &Conn::holdsPair)) {
                    bool const before
                      = std::ranges::any_of(backlog.entries, [&](HalfOpen const& other) {
                            return &other != &half && other.active && !other.synAckUnsent
                                && ofService(other);
                        });
                    pair = before          ? Rx::PairGoes::toOneBefore
                         : ofService(half) ? Rx::PairGoes::toIt
                                           : Rx::PairGoes::nowhere;
                }
            }
            room = std::min(room, Rx::freshFreeSpace(arena_, pair));
        }
        if constexpr(sharesLinkRing) {
            std::size_t const segment
              = linkMss(half.remoteIp) - (half.tsOk ? timestampSpace : std::size_t{0});
            // Several that open at once each send a first flight of ten segments: the handshakes under way count.
            auto const opening = static_cast<std::size_t>(
              std::ranges::count_if(backlog.entries, [](HalfOpen const& one) {
                  return one.active && !one.synAckUnsent;
              }));
            room = std::max(std::min(room, partAmong(receivers_ + opening, segment)),
                            handshakeRoom(room, segment));
        }
        return static_cast<std::uint16_t>(std::min<std::size_t>(room, 0xffffU));
    }

    // A segment of a half-open: our SYN-ACK, with the options its SYN offered
    // (TcpOptions::synOptions, the writer a connection's SYN uses too), or a
    // challenge ACK <SEQ=SND.NXT><ACK=RCV.NXT><CTL=ACK>.
    Dispatch sendHalfOpen(HalfOpen const& half,
                          std::uint8_t    flags,
                          time_point      now) {
        bool const                            syn = (flags & tcp_flag::syn) != 0;
        std::array<std::byte, maxOptionBytes> options{};
        std::size_t                           length = 0;
        [[maybe_unused]] Seq                  tsVal{};
        if constexpr(Traits::tcpTimestamps) {
            if(half.tsOk) {
                tsVal = Options::timestampWith(
                  IsnGenerator{host().secret}.timestampOffset(half.localIp(),
                                                              half.localPort,
                                                              half.remoteIp,
                                                              half.remotePort));
            }
        }
        if(syn) {
            typename Options::SynOffer offer{.mss = linkMss(half.remoteIp)};
            offer.sackPermitted = half.sackOk;
            offer.timestamps    = half.tsOk;
            offer.tsVal         = tsVal;
            offer.tsEcr         = half.tsRecent;
            offer.windowScale   = half.peerWscale != noWscale;
            length              = Options::synOptions(offer, options);
        } else if constexpr(Traits::tcpTimestamps) {
            if(half.tsOk) {
                options[0] = std::byte{tcp_option::nop};
                options[1] = std::byte{tcp_option::nop};
                options[2] = std::byte{tcp_option::timestamps};
                options[3] = std::byte{10};
                storeBigEndian<std::uint32_t>(options, 4, tsVal.value());
                storeBigEndian<std::uint32_t>(options, 8, half.tsRecent.value());
                length = 12;
            }
        }
        return sendRawSegment(half.localIp(),
                              half.remoteIp,
                              half.localPort,
                              half.remotePort,
                              syn ? half.iss : half.iss + 1U,
                              half.irs + 1U,
                              flags,
                              half.window,
                              std::span<std::byte const>{options}.first(length),
                              now);
    }

    // A segment for a handshake in the backlog: RFC 9293 section 3.10.7.4,
    // SYN-RECEIVED of a passive open.
    [[NET_COLD]] void processHalfOpen(HalfOpen&  half,
                                      Seg&       segment,
                                      time_point now) {
        Seq const rcvNxt = half.irs + 1U;
        if((segment.flags & tcp_flag::rst) != 0) {
            // By its sequence number alone, whatever its timestamp, as a connection's (process): RFC 7323 section
            // 5.2, "When an <RST> segment is received, it MUST NOT be subjected to the PAWS check".
            // The exact RCV.NXT ends the handshake (RFC 9293 section 3.10.7.4:
            // "return this connection to the LISTEN state"); elsewhere in the
            // window it is challenged, as RFC 5961 section 3.2 has it for a
            // synchronized connection and this engine did for SYN-RECEIVED -
            // one every tcpOutOfWindowAckInterval a handshake, as Linux's
            // tcp_reqsk_send_challenge_ack limits it with the request's own
            // last_oow_ack_time (sendChallengeAck says why never the stack's),
            // the time the answer to a segment outside the window keeps too.
            // The window is the one Linux's tcp_check_req asks (tcp_in_window,
            // tcp_minisocks.c): up to RCV.NXT + the window the SYN-ACK offered,
            // that right edge included for a reset that occupies no sequence
            // number - no octet, no FIN, no SYN ("seq == e_win && seq ==
            // end_seq", end_seq counting all three: tcp_v4_fill_cb). RFC 5961
            // section 3.2's RCV.NXT + RCV.WND left the edge out.
            Seq const  rightEdge = rcvNxt + std::uint32_t{half.window};
            bool const occupiesNone
              = segment.data.empty() && (segment.flags & (tcp_flag::fin | tcp_flag::syn)) == 0;
            if(segment.seq == rcvNxt) {
                half.active = false;
            } else if(seqGeq(segment.seq, rcvNxt)
                      && (seqLt(segment.seq, rightEdge)
                          || (segment.seq == rightEdge && occupiesNone)))
            {
                if(answeredLately(half.answeredAt, now)) {
                    ++host().stats.tcpChallengeAcksSkipped;
                } else {
                    ++host().stats.tcpChallengeAcks;
                    (void)sendHalfOpen(half, tcp_flag::ack, now);
                }
            } else {
                ++host().stats.tcpRstIgnored;
            }
            return;
        }
        // A SYN again: counted - with no counter here a handshake that never completed looks like a SYN never
        // received. At the peer's ISN, with a timestamp PAWS does not refuse, it is its SYN repeated (Linux's "pure
        // retransmitted SYN" of tcp_check_req, v6.12 tcp_minisocks.c: SEG.SEQ = rcv_isn, of RST, SYN and ACK only SYN,
        // and !paws_reject): our SYN-ACK is lost or late, and it goes again at once, as Linux re-sends it
        // (inet_rtx_syn_ack). Left to the handshake's own timer, which backs off as the client's does, one lost
        // SYN-ACK cost the client the next interval of its SYN's timer, and every SYN it repeated meanwhile was
        // wasted. Sent, it restarts that timer with the interval it waits now, the count of its firings as it was:
        // Linux's mod_timer_pending(&req->rsk_timer, jiffies + reqsk_timeout(req, TCP_RTO_MAX)), reqsk_timeout =
        // req->timeout << req->num_timeout (inet_connection_sock.h), num_timeout raised by the timer alone
        // (reqsk_timer_handler). Left on its deadline, the timer's own copy often followed the answer within
        // milliseconds, and a client the first one had established challenged the second. Two copies are out
        // then, and the ACK may be to either: the handshake is not timed by the clock any more (synAckRepeated;
        // Karn - Linux's inet_rtx_syn_ack bumps num_retrans, which tcp_synack_rtt_meas asks), its timestamp echo
        // still says which copy it was.
        // Any other SYN - at another ISN (a peer that started over, or a forger), or one PAWS refuses (an old
        // duplicate) - is answered as a segment outside the window is: <SEQ=ISS+1><ACK=RCV.NXT><CTL=ACK>, the
        // handshake and its timer left as they were. Linux sends that ACK to every such SYN outside the window and
        // to every one PAWS refuses (send_ack; PAWSESTABREJECTED), RFC 5961 section 4.2 to any SYN "irrespective of
        // the sequence number"; a peer that did start over answers it from SYN-SENT with a reset at RCV.NXT, which
        // ends the handshake (above), and its next SYN opens a new one. Linux resets and drops a request a SYN hits
        // inside the window (embryonic_reset), RFC 9293 section 3.10.7.4 returns it to LISTEN: here a forger who
        // hits the window ends nothing. Either answer is under the handshake's limit, one each
        // tcpOutOfWindowAckInterval on the time its other answers keep (tcp_oow_rate_limited with the request's
        // last_oow_ack_time: a SYN is never exempt; held back, tcp_out_of_window_limited).
        if((segment.flags & tcp_flag::syn) && !(segment.flags & tcp_flag::ack)) {
            ++host().stats.tcpDuplicateSyns;
            bool const refused = olderThanTheSyn(half, segment);
            if(refused) { ++host().stats.tcpPawsDropped; }
            bool const heldBack = outOfWindowAnswerHeldBack(half.answeredAt, segment, now);
            if(heldBack) { return; }
            if(refused || segment.seq != half.irs) {
                (void)sendHalfOpen(half, tcp_flag::ack, now);
                return;
            }
            if(sendSynAck(half, now)) {
                ++host().stats.tcpSynAcksRepeated;
                half.synAckRepeated = true;
                half.rtoDeadline    = now + half.rto;
            }
            // Owed, it leaves later (sendOwedSynAcks), and is a second one all the same.
            if(half.synAckOwed) { half.synAckRepeated = true; }
            return;
        }
        // An ACK outside (SND.UNA, SND.NXT] is answered <SEQ=SEG.ACK><CTL=RST>,
        // so a client whose third leg we lost is not left half-open.
        if((segment.flags & tcp_flag::ack) != 0 && segment.ack != half.iss + 1U) {
            sendRawRst(half.localIp(),
                       half.remoteIp,
                       half.localPort,
                       half.remotePort,
                       segment.ack,
                       Seq{},
                       tcp_flag::rst,
                       now);
            return;
        }
        // PAWS for every other segment, before the window and the ACK bit are asked (RFC 7323 section 5.3, R1: "Send
        // an acknowledgment in reply ... and drop the segment"), as Linux's tcp_check_req asks tcp_paws_reject of
        // the request's ts_recent behind the ACK number and answers a segment it refuses as one outside the window,
        // under tcp_oow_rate_limited with the request's last_oow_ack_time (PAWSESTABREJECTED). A third step older
        // than the SYN establishes nothing; the handshake and its timer stay as they were.
        if(olderThanTheSyn(half, segment)) {
            ++host().stats.tcpPawsDropped;
            if(!outOfWindowAnswerHeldBack(half.answeredAt, segment, now)) {
                (void)sendHalfOpen(half, tcp_flag::ack, now);
            }
            return;
        }
        // RFC 9293 section 3.10.7.4, first: the sequence number, before the acknowledgement establishes - against
        // the window the SYN-ACK offered. Asked only after, a third step from outside it took a pool slot and
        // established, and the segment was then refused there. Linux's tcp_check_req asks tcp_in_window before the
        // child socket is made, after the ACK number (as here), and answers with the RFC's ACK under
        // tcp_oow_rate_limited with the request's own last_oow_ack_time - the time its challenge above keeps too
        // (answeredAt). Unlimited, it drew a frame for every segment from a peer that had seen our SYN-ACK - two
        // ends whose handshake went wrong answering each other, or a sender after a reflector. And before the ACK bit
        // is asked, as tcp_check_req has it ("If ACK not set, just silently drop the packet" behind the window): the
        // first step's acknowledgement is owed to a segment without it too.
        if(acceptability(segment, rcvNxt, half.window, rcvNxt) == Acceptance::refused) {
            if(segment.data.empty()) {
                ++host().stats.tcpRxEmptyOutOfWindow;
            } else {
                ++host().stats.tcpRxOutOfWindow;
            }
            if(outOfWindowAnswerHeldBack(half.answeredAt, segment, now)) { return; }
            (void)sendHalfOpen(half, tcp_flag::ack, now);
            return;
        }
        if(!(segment.flags & tcp_flag::ack)) {
            ++host().stats.tcpBadFlagsDropped;
            return;
        }   // "if the ACK bit is off drop the segment"
        promote(half, segment, now);
    }

    // PAWS for a segment to a handshake whose SYN agreed timestamps (RFC 7323 section 5.3, R1), as Linux's
    // tcp_check_req asks tcp_paws_reject of the request's ts_recent: a TSval older than the first SYN's, modulo 2^32
    // (olderThan: one the SYN gave as 0 judges nothing), nor does a segment without the option. Not asked of a reset
    // (processHalfOpen; section 5.2), which Linux's request socket does judge. Only with PAWS on (features.paws), as
    // for a connection.
    [[nodiscard]] static bool olderThanTheSyn(HalfOpen const& half,
                                              Seg const&      segment) {
        if constexpr(!Traits::tcpPaws) {
            return false;
        } else {
            return half.tsOk && segment.tsPresent && olderThan(segment.tsVal, half.tsRecent);
        }
    }

    // The handshake is complete: the half-open takes a slot of the pool, as
    // the SYN-RECEIVED connection it describes, and the ACK - with any data
    // or FIN on it - is processed there as before. With no slot free the ACK
    // is dropped and the half-open kept: the peer's next segment, or the ACK
    // it gives our retransmitted SYN-ACK, tries again.
    //
    // Whether the arena has blocks for it was asked before its SYN was answered (sendOwedSynAcks), and is not asked
    // again: the peer knows itself connected. Several that open at once share the one pair that is there: dropped for
    // want of it, their third steps took the first requests behind them along, and each peer sent its own again after
    // its timeout, 200 ms and more.
    void promote(HalfOpen&  half,
                 Seg&       segment,
                 time_point now) {
        PortClass const which      = classOfListener(half.localPort);
        Conn*           connection = alloc(now, which == PortClass::service);
        if(connection == nullptr) {
            ++host().stats.tcpConnectionsRefused;
            reportPoolFull();
            return;
        }
        half.active           = false;
        connection->used      = true;
        connection->isServer  = true;
        connection->portClass = which;
        connection->accepted  = false;
        connection->openedAt  = half.openedAt;
        connection->lastHeard = now;
        noteReceiving(*connection, now);
        connection->lastProgress = now;
        connection->state        = TcpState::synReceived;
        connection->remoteIp     = half.remoteIp;
        connection->local        = half.local;
        connection->remotePort   = half.remotePort;
        connection->localPort    = half.localPort;
        connection->rcvNxt       = half.irs + 1U;
        // What the SYN negotiated: negotiateWscale and negotiateOptions
        // (TcpOptions.hpp), from the half-open's copy of it.
        connection->wscaleOk = half.peerWscale != noWscale;
        connection->sndShift = connection->wscaleOk ? half.peerWscale : std::uint8_t{0};
        connection->rcvShift = connection->wscaleOk ? Options::ourWscale() : std::uint8_t{0};
        if constexpr(Traits::tcpTimestamps) {
            connection->ts.ok = half.tsOk;
            // The SYN's: the third step's own TSval follows once the segment is taken, below (process:
            // recordTimestamp), as Linux's child has it from the request (tcp_check_req writes the segment's
            // rcv_tsval to req->ts_recent once PAWS and the window took it, unless it lies ahead of RCV.NXT;
            // tcp_create_openreq_child reads it).
            if(half.tsOk) {
                connection->ts.recent     = half.tsRecent;
                connection->ts.haveRecent = true;
            }
        }
        if constexpr(Traits::tcpSack) { connection->sack.ok = half.sackOk; }
        takeWindow(*connection, half.peerWindow);
        connection->sndWl1      = half.irs;   // the SYN set it; it acknowledged nothing of ours
        connection->sndWl2      = half.iss;
        connection->mssFromPeer = half.peerMss != 0;
        // The peer's offer, capped by ours - and by what this link and the path carry (pathMss).
        connection->mss
          = std::min(negotiatedMss(*connection, half.peerMss), pathMss(connection->remoteIp, now));
        connection->iss    = half.iss;
        connection->sndUna = half.iss;
        connection->sndNxt = half.iss + 1U;   // the SYN-ACK's SYN
        connection->sndMax = half.iss;
        initTimestampOffset(*connection);
        // What the SYN-ACK promised (emit records this for what it sends).
        connection->lastAdvWnd = half.window;
        connection->rcvAdv     = connection->rcvNxt + half.window;
        connection->rcvWup     = connection->rcvNxt;
        // As if its SYN-ACK had just left: should the ACK below not complete
        // the handshake, the connection resends the SYN-ACK itself.
        armRtoFresh(*connection, now);
        // It has staged nothing yet (takeOlderAcksPlace; an active open's SYN says so there). The 0 a slot starts with
        // is a frame's number again after 2^32 of them: its first acknowledgement took that one's place.
        if constexpr(Traits::txStagingReserve != 0) {
            if(host().staging != nullptr) { connection->stagedAck = host().staging->left(); }
        }
        // The SYN-ACK is timed from when the backlog sent it - once only, so its ACK is no ambiguous one (Karn; Linux
        // v6.12 tcp_synack_rtt_meas: "!req->num_retrans"): neither the timer nor a repeated SYN sent it again - and
        // its echo of the timestamp says which copy it was.
        connection->handshakeParked = half.synAckParked;
        // Its SYN-ACK went again on the timer: RFC 6298 (5.7), the timeout starts at 3 s (RttEstimator).
        if(half.retries != 0) { connection->rtt.handshakeTimedOut(); }
        if(half.retries == 0 && !half.synAckRepeated) {
            connection->rttTiming = true;
            connection->rttSeq    = half.iss + 1U;
            connection->rttSentAt = half.lastSynAckAt();
        }
        process(*connection, segment, now);
    }

    // The backlog's retransmission timers: each half-open resends its SYN-ACK
    // with the RTO backed off, and after tcpMaxRetries gives up with the RST
    // an abort from SYN-RECEIVED sends (RFC 9293 section 3.10.7). While the
    // driver's staging ring is full nothing would leave: no try is counted.
    void serviceBacklog(time_point now) {
        bool owed = false;
        for(HalfOpen& half : backlog.entries) {
            if(!half.active) { continue; }
            if(half.synAckOwed) {
                owed = true;
            } else if(now >= half.rtoDeadline && !host().stagingFull()) {
                retransmitHalfOpen(half, now);
            }
        }
        if(!owed) { return; }
        sendOwedSynAcks(now);
        // Still no blocks: a SYN waits for them for a second, as long as its sender does before it sends the first one
        // again (RFC 6298 section 2), and that one begins anew. The sender waits longer for each after it, and nobody
        // waits here for the rest of that.
        if(host().stagingFull()) { return; }
        for(HalfOpen& half : backlog.entries) {
            if(half.active && half.synAckUnsent && now >= half.rtoDeadline) {
                ++host().stats.tcpArenaRefused;
                half.active = false;
            }
        }
    }

    // NET_COLD: service() runs inside the driver's NET_HOT poll; a timer that
    // expired is the rare path, kept out of line.
    [[NET_COLD]] void retransmitHalfOpen(HalfOpen&  half,
                                         time_point now) {
        if(++half.retries > Traits::tcpMaxRetries) {
            sendRawRst(half.localIp(),
                       half.remoteIp,
                       half.localPort,
                       half.remotePort,
                       half.iss + 1U,
                       half.irs + 1U,
                       tcp_flag::rst | tcp_flag::ack,
                       now);
            ++host().stats.tcpHalfOpenTimeouts;
            half.active = false;
            return;
        }
        ++host().stats.tcpRetransmitTimeouts;
        if(half.retries >= doubtRetries) { l3().doubtReachable(half.remoteIp, now); }
        half.rto         = std::min<Millis32>(half.rto * 2U, Traits::tcpRtoMax);
        half.rtoDeadline = now + half.rto;
        // A copy still waits behind the neighbour's resolution: not a second one beside it (retransmit).
        if(half.synAckParked && l3().waitsForNeighbour(half.remoteIp)) {
            ++host().stats.tcpRetransmitsStillParked;
            return;
        }
        sendSynAck(half, now);
    }

    // RFC 6191 section 2: may a SYN for a four-tuple in TIME-WAIT open its
    // next incarnation? Only when it is provably newer than the old one: a
    // higher timestamp when both incarnations use them, an equal one and a
    // higher sequence number, or - without timestamps on either side - a
    // sequence number above the old incarnation's "last sequence number ...
    // corresponding to the FIN flag", RCV.NXT - 1. A new incarnation that
    // brings timestamps where the old had none is honoured.
    [[nodiscard]] static bool mayReopen(Conn const& connection,
                                        Seg const&  segment) {
        bool const sequenceAbove = seqGeq(segment.seq, connection.rcvNxt);
        if constexpr(Traits::tcpTimestamps) {
            // "TCP Timestamps would be enabled for the new incarnation": the
            // SYN carries the option, and our SYN-ACK answers it in kind.
            bool const timestampsNow = segment.tsPresent;
            if(connection.ts.ok) {
                if(!timestampsNow) { return sequenceAbove; }
                if(seqGt(segment.tsVal, connection.ts.recent)) { return true; }
                return segment.tsVal == connection.ts.recent && sequenceAbove;
            }
            if(timestampsNow) { return true; }
        }
        return sequenceAbove;
    }

    // ---- state machine -----------------------------------------------------

    // NET_HOT: the per-segment state machine. It was in RAM by being inlined
    // into onSegment; with promote() as its second caller it is a function of
    // its own, and has to say where it lives.
    [[NET_HOT]] void process(Conn&      connection,
                             Seg&       segment,
                             time_point now) {
        // When the peer was last heard, for PAWS (RFC 7323 section 5.5). Heard now only once the segment is taken
        // (heard): one the first step refuses, or one whose acknowledgement nobody sent, says nothing of the peer -
        // a sender who knows the four-tuple and nothing else kept a dead connection from its keepalive that way.
        time_point const heardBefore = connection.lastHeard;

        // ---- RFC 5961: blind in-window attacks -----------------------------
        // A reset is the cheapest possible attack on someone else's connection:
        // one forged packet ends it. Accepting any RST that merely lands in the
        // receive window means an off-path attacker only has to guess a window
        // full of sequence numbers, not an exact one - thousands of times
        // easier. RFC 5961 narrows that to a single value.
        if(segment.flags & tcp_flag::rst) {
            // RFC 1337 section 3, fix (F1): "Ignore RST segments in TIME-WAIT
            // state." TIME-WAIT is there to let the old incarnation's segments
            // die; a RST ending it early - an old duplicate's reply, or a
            // forged one at RCV.NXT - is TIME-WAIT assassination, which reopens
            // the four-tuple to exactly those segments.
            if(connection.state == TcpState::timeWait) {
                ++host().stats.tcpTimeWaitRstIgnored;
                return;
            }
            if(connection.state == TcpState::synSent) {
                // RFC 793: in SYN-SENT the only meaningful reset is one that
                // acknowledges the SYN we just sent.
                if((segment.flags & tcp_flag::ack) && segment.ack == connection.sndNxt) {
                    abort(connection, now, /*tellPeer=*/false, TcpCloseReason::refused);
                } else {
                    ++host().stats.tcpRstIgnored;
                }
                return;
            }
            if(!resetInWindow(connection, segment.seq)) {
                ++host().stats.tcpRstIgnored;   // out of window: not our problem
            } else if(segment.seq == connection.rcvNxt
                      || (Traits::tcpSack && atRightmostSackEdge(connection, segment.seq)))
            {
                // exactly where we are, or where the peer's data ends (atRightmostSackEdge)
                abort(connection, now, /*tellPeer=*/false, TcpCloseReason::peerRst);
            } else {
                // plausible but unproven: make the sender prove it is on path
                sendChallengeAck(connection, now);
            }
            return;
        }

        // A SYN for a four-tuple in TIME-WAIT, on a port that still listens:
        // the client reusing its port inside 2*MSL. RFC 9293 section 3.6.1
        // (MAY-2) and RFC 6191 section 2: it opens the next incarnation only
        // when provably newer (mayReopen), and otherwise is "silently
        // drop[ped] ..., thus leaving the previous incarnation of the
        // connection in the TIME-WAIT state". Before PAWS: RFC 9293 section
        // 3.10.7.4 takes such a SYN out of the sequence check when timestamps
        // decide, and a SYN with an older TSval is dropped here, not
        // challenged.
        if(connection.state == TcpState::timeWait && (segment.flags & tcp_flag::syn)
           && !(segment.flags & (tcp_flag::ack | tcp_flag::fin))
           && hasListener(connection.localPort))
        {
            if(!mayReopen(connection, segment)) {
                ++host().stats.tcpTimeWaitSynDropped;
                return;
            }
            IpAddr const peer     = connection.remoteIp;
            IpAddr const local    = connection.localIp();
            Seq const    previous = highestSent(connection);   // past our FIN
            toClosed(connection);
            passiveOpen(local, peer, segment, now, previous);
            return;
        }

        // PAWS (RFC 7323 section 5). Checked after RST - a reset is never
        // discarded on timestamp grounds - and before anything that changes
        // state, because the point is that this segment does not belong to
        // this incarnation of the connection whatever its sequence number
        // claims.
        if(pawsReject(connection, segment, now, heardBefore)) { return; }

        // RFC 5961 section 4: a SYN arriving on a synchronized connection is
        // either a stale duplicate or a blind reset attempt wearing a different
        // hat - the old behaviour of tearing the connection down is exactly
        // what the attacker wants. Challenge instead.
        if((segment.flags & tcp_flag::syn) && connection.state != TcpState::synSent
           && connection.state != TcpState::synReceived)
        {
            sendChallengeAck(connection, now);
            return;
        }

        switch(connection.state) {
        case TcpState::synSent: processSynSent(connection, segment, now); break;
        case TcpState::synReceived:
            // The peer repeated its SYN: our SYN-ACK is lost or late. Left to
            // the retransmission timer armed in passiveOpen(), but counted -
            // with no counter on this path, a handshake that never completed
            // looks like a SYN never received.
            //
            // After an active open - a simultaneous open, RFC 9293 section 3.5, figure 7 - the fourth step of section
            // 3.10.7.4 handles a SYN "per the directions for synchronized states": a challenge ACK, whatever its
            // sequence number (RFC 5961 section 4.2), as Linux's tcp_validate_incoming sends for a SYN in SYN_RECV.
            // One at another ISS was counted as a repeat and dropped unanswered. Of a passive open (promote()'s slot,
            // whose handshake's third step was taken) the SYN is left alone: its SYN-ACK resends on the connection's
            // timer (the backlog answers a SYN repeated at once: processHalfOpen).
            if((segment.flags & tcp_flag::syn) && !(segment.flags & tcp_flag::ack)) {
                ++host().stats.tcpDuplicateSyns;
                if(!connection.isServer) { sendChallengeAck(connection, now); }
                return;
            }
            // The peer's SYN-ACK of a simultaneous open (RFC 9293 section 3.5, figure 7): its SYN is the one this
            // state began with, at RCV.NXT - 1, and what it carries begins at RCV.NXT - so it goes on numbered from
            // there. Handed on as it was, its first octet was cut off as one already received. Its SYN bit stays:
            // its window is a SYN's, never scaled (scaledWindow), and nothing behind this reads the bit but that and
            // the duplicate-ACK tests, which a SYN-ACK is none of. A SYN-ACK at another ISS, or acknowledging
            // anything but our SYN, is handled "per the directions for synchronized states" (section 3.10.7.4,
            // fourth): challenged (RFC 5961 section 4.2) - not reset as the fifth step would an ACK alone, with a
            // sequence number the SYN-ACK chose - and it establishes nothing, as in Linux's tcp_validate_incoming.
            if((segment.flags & tcp_flag::syn) && (segment.flags & tcp_flag::ack)) {
                if(segment.seq + 1U != connection.rcvNxt || segment.ack != connection.sndNxt) {
                    sendChallengeAck(connection, now);
                    return;
                }
                segment.seq += 1U;
            }
            // RFC 9293 section 3.10.7.4, first: the sequence number before the acknowledgement establishes, as in
            // the backlog (processHalfOpen) - a simultaneous open's SYN-RECEIVED, where Linux's
            // tcp_validate_incoming asks tcp_sequence before tcp_ack.
            if(acceptability(connection, segment) == Acceptance::refused) {
                refuse(connection, segment, now);
                return;
            }
            // RFC 9293 section 3.10.7.4, SYN-RECEIVED: an ACK outside
            // (SND.UNA, SND.NXT] is answered <SEQ=SEG.ACK><CTL=RST>. Nothing
            // was sent before, so a client whose third leg we lost sat in a
            // half-open handshake until its own timeout.
            if((segment.flags & tcp_flag::ack) && segment.ack != connection.sndNxt) {
                sendRawRst(connection.localIp(),
                           connection.remoteIp,
                           connection.localPort,
                           connection.remotePort,
                           segment.ack,
                           Seq{},
                           tcp_flag::rst,
                           now);
                return;
            }
            if((segment.flags & tcp_flag::ack) && segment.ack == connection.sndNxt) {
                connection.sndUna = segment.ack;
                sampleHandshake(connection, segment, now);
                takeWindow(connection, scaledWindow(connection, segment));
                connection.sndWl1 = segment.seq;   // RFC 9293 section 3.10.7.4, SYN-RECEIVED
                connection.sndWl2 = segment.ack;
                connection.state  = TcpState::established;
                acceptPending_    = true;   // the one way into accept()'s set
                ++host().stats.tcpConnectionsAccepted;
                // Take the class from the listener before reserving, not
                // after: reserveBuffers() reads it.
                connection.portClass = classOfListener(connection.localPort);
                reserveAtOpening(connection);
                startCongestionControl(connection);
                stopRto(connection);
            }
            if(connection.state == TcpState::established) {
                processSynchronized(connection, segment, now);
            }
            break;
        case TcpState::established:
        case TcpState::finWait1:
        case TcpState::finWait2:
        case TcpState::closeWait:
        case TcpState::closing:
        case TcpState::lastAck:     processSynchronized(connection, segment, now); break;
        case TcpState::timeWait:
            if(segment.flags & tcp_flag::fin) {
                sendAck(connection, now);
                connection.timeWaitDeadline = now + Traits::tcpTimeWait;
            } else if(segment.seq != connection.rcvNxt || !segment.data.empty()) {
                // RFC 9293 section 3.10.7.4, first, which TIME-WAIT is among: what is not acceptable is answered with
                // an acknowledgement - octets after the peer's FIN take no place in a window, a segment at another
                // number is a peer that lost ours (its keepalive, a probe). Unanswered, the peer probed a connection
                // that had long ended. As Linux's tcp_timewait_state_process answers every segment but a bare
                // acknowledgement or RST at RCV.NXT (TCP_TW_ACK), the answer to an empty one rate limited (refuse).
                // TIME-WAIT's timer restarts on the FIN only, as section 3.10.7.4 has it.
                refuse(connection, segment, now);
            }
            break;
        default: break;
        }
    }

    // The blocks of a connection just established, counted where its receive queue is lent less than a segment
    // (tcpOpenedShort).
    [[NET_COLD]] void reserveAtOpening(Conn& connection) {
        connection.reserveBuffers(mayReserve());
        takePair(connection);
        if constexpr(Traits::tcpSharedArena) {
            if(connection.rx.freeSpace() < std::min(fullSegment(connection), Traits::tcpRxBytes)) {
                ++host().stats.tcpOpenedShort;
            }
        }
    }

    void processSynSent(Conn&      connection,
                        Seg const& segment,
                        time_point now) {
        // RFC 9293 section 3.10.7.3, SYN-SENT: "If SEG.ACK =< ISS or SEG.ACK > SND.NXT, send a reset (unless the RST
        // bit is set, if so drop the segment and return) <SEQ=SEG.ACK><CTL=RST> and discard the segment" - a RST was
        // judged in process(). It is how a peer that still holds an old connection on this four-tuple, and answers
        // our SYN with that one's acknowledgement, learns that it is gone (section 3.5.1, figure 9): dropped
        // unanswered, the peer kept answering every SYN so, and the open gave up. One reset a segment, through the
        // budget of the reset for no connection (tcpResetRate), as FreeBSD's tcp_dropwithreset (badport_bandlim) takes
        // each; Linux's tcp_rcv_synsent_state_process answers it so too (reset_and_undo).
        //
        // And then the SYN goes again soon, not a whole initial RTO later: the peer the reset rids of its old
        // connection answers the next SYN, and nothing else would send it before the timer (tcpRtoStart, a second).
        // Linux re-arms the retransmission at TCP_TIMEOUT_MIN when nothing was retransmitted yet ("Previous FIN/ACK
        // or RST/ACK might be ignored", tcp_rcv_synsent_state_process: two jiffies); here at tcpRtoMin, the least
        // this stack's retransmission timer ever waits. Once only: the retransmission it brings counts, and a peer
        // that answers that one the same way waits out the backed-off timer.
        if(segment.flags & tcp_flag::ack) {
            if(!(seqGt(segment.ack, connection.iss) && seqLeq(segment.ack, connection.sndNxt))) {
                ++host().stats.tcpBadAckDropped;
                if(connection.rtoRunning && connection.retries == 0) {
                    connection.rtoDeadline
                      = std::min<time_point>(connection.rtoDeadline, now + Traits::tcpRtoMin);
                }
                if(!resetBudgeted(connection.localIp(), connection.remoteIp, now)) { return; }
                sendRawRst(connection.localIp(),
                           connection.remoteIp,
                           connection.localPort,
                           connection.remotePort,
                           segment.ack,
                           Seq{},
                           tcp_flag::rst,
                           now);
                return;
            }
        }
        if(!(segment.flags & tcp_flag::syn)) {
            ++host().stats.tcpBadFlagsDropped;
            return;
        }

        heard(connection, now);
        connection.rcvNxt = segment.seq + 1;
        // What our SYN promised, placed now that the peer's sequence numbers are known: its window, from
        // here on. emit() recorded that edge when the SYN left - with RCV.NXT still zero, so at "window", a point
        // that means nothing in the peer's space. For every peer whose ISS lies before it, half of all, the
        // floor in receiveWindow() then stood up to 2^31 octets ahead and the window offered was 65535 (times
        // the scale) whatever the buffer, until RCV.NXT had passed zero.
        connection.rcvAdv = connection.rcvNxt + connection.lastAdvWnd;
        connection.rcvWup = connection.rcvNxt;
        if(segment.mss != 0) {
            // Until the peer has spoken, our MSS is the RFC default and the
            // peer's option is capped only by ours. The flag, not the value,
            // says which case this is: an MSS equal to the default must not
            // look like "never negotiated". A second SYN (simultaneous open
            // followed by the SYN-ACK) can only lower it further.
            std::uint16_t const offered = negotiatedMss(connection, segment.mss);
            connection.mss = connection.mssFromPeer ? std::min(connection.mss, offered) : offered;
            // And no more than this link and the path carry, whatever the peer takes (pathMss).
            connection.mss         = std::min(connection.mss, pathMss(connection.remoteIp, now));
            connection.mssFromPeer = true;
        }

        if(segment.flags & tcp_flag::ack) {
            // The SYN-ACK tells us whether the peer accepted scaling, and its
            // own window field is unscaled (RFC 7323 section 2.2).
            negotiateWscale(connection, segment);
            negotiateOptions(connection, segment);
            connection.sndUna = segment.ack;
            sampleHandshake(connection, segment, now);
            takeWindow(connection, segment.window);
            connection.sndWl1 = segment.seq;
            connection.sndWl2 = segment.ack;
            connection.state  = TcpState::established;
            reserveAtOpening(connection);
            startCongestionControl(connection);
            stopRto(connection);
            sendAck(connection, now);
        } else {
            // simultaneous open
            negotiateWscale(connection, segment);
            negotiateOptions(connection, segment);
            takeWindow(connection, segment.window);   // unscaled: it rode on a SYN
            connection.sndWl1 = segment.seq;   // RFC 9293 section 3.10.7.4, SYN-SENT: a SYN alone
            connection.sndWl2 = connection.iss;   // acknowledges nothing of ours
            connection.state  = TcpState::synReceived;
            // Our SYN again, as a SYN-ACK: an acknowledgement of ISS + 1 may be for either copy (Karn).
            connection.rttTiming = false;
            emit(connection, tcp_flag::syn | tcp_flag::ack, connection.iss, {}, now);
            armRtoFresh(connection, now);
        }
    }

    // The handshake's round trip, the connection's first sample (RFC 6298 section 2.2: SRTT = R, RTTVAR = R/2, so
    // RTO = 3R until the next), taken where Linux v6.12 takes it: in SYN-SENT from the SYN-ACK (tcp_ack ->
    // tcp_clean_rtx_queue, FLAG_SYN_ACKED), in SYN-RECEIVED from the ACK of our SYN-ACK (tcp_rcv_state_process ->
    // tcp_synack_rtt_meas). By the echoed timestamp (RFC 7323 section 4), else timed - from connect() or the
    // backlog's SYN-ACK, and not across a retransmission (Karn: the timeout clears the timing, promote() starts
    // none after one). Not at all when a copy of the SYN or SYN-ACK waited behind neighbour resolution
    // (handshakeParked): it left with the time it was built at, so either measure holds the wait - a SYN parked
    // 3 s gave an RTO of 9 s. Linux takes that sample (its skb and TSval are stamped by tcp_transmit_skb, before
    // the neighbour queue). Without any, the first sample was the first data echo, taken whole.
    void sampleHandshake(Conn&      connection,
                         Seg const& segment,
                         time_point now) {
        if(connection.handshakeParked || echoBeforeTheLastSyn(connection, segment)) {
            connection.rttTiming = false;
            return;
        }
        if(!collectTimestampRtt(connection, segment, now)) { collectRttSample(connection, now); }
    }

    // In SYN-SENT after the SYN went again, the SYN-ACK's echo need not name the copy it answers: a server keeps the
    // TSval of the first SYN it took and echoes it in every SYN-ACK of that handshake - Linux v6.12 tcp_check_req
    // returns on a "pure retransmitted SYN" before it writes req->ts_recent, and this stack's backlog answers a
    // repeated SYN the same way (processHalfOpen). An echo older than our last copy then holds our own
    // retransmission waits: a SYN sent three times and answered after the third measured 3 s on a path of 2 ms, its
    // RTO of 9 s stretched the peer's first sample to 9 s in turn (the third step lost, the data that carried it
    // sent again on that RTO and echoing the SYN-ACK), and the peer's FIN, lost, came again past our FIN-WAIT-2
    // (test_sim_addresses 'loss 20 %' seed 58, when it was found). No sample from it - the first acknowledgement of
    // data gives one - where Linux takes it (tcp_ack_update_rtt falls back on the echo when the SYN was
    // retransmitted). The timer was armed as the last copy left (retransmit), so that copy's TSval is the clock's
    // then.
    [[nodiscard]] bool echoBeforeTheLastSyn(Conn const& connection,
                                            Seg const&  segment) const {
        if constexpr(!Traits::tcpTimestamps) {
            return false;
        } else {
            if(connection.state != TcpState::synSent || connection.retries == 0 || !connection.ts.ok
               || !segment.tsPresent)
            {
                return false;
            }
            auto const lastCopyAt
              = connection.rtoDeadline - std::chrono::milliseconds{connection.rto};
            Seq const lastCopy = Seq{static_cast<std::uint32_t>(
                                   std::chrono::duration_cast<std::chrono::milliseconds>(
                                     lastCopyAt.time_since_epoch())
                                     .count())}
                               + connection.ts.offset;
            return seqLt(segment.tsEcr, lastCopy);
        }
    }

    // ---- why the phase functions here are [[gnu::always_inline]] ------------
    //
    // processSynchronized was 192 lines and sendData 113. Splitting them into
    // named phases is a readability change and was meant to be free: each
    // helper is private, in one translation unit, and called from exactly one
    // place - the textbook case for the inliner.
    //
    // It was not free. MEASURED on the wired board, one variable at a time:
    //
    //   original                    upload 21.95 Mbit/s   download 17.12
    //   split, compiler's choice    upload 20.46 (-6.8%)  download 16.84
    //   split, always_inline        upload 21.52 (-2.0%)  download 17.03
    //
    // The compiler was not inlining them, and forcing it recovered two thirds
    // of the loss. The residual ~2 % on upload is the layout sensitivity this
    // board has shown before - padding alone has swung it 12 % - which no
    // arrangement of source reliably controls.
    //
    // So the attribute is load-bearing, not decoration: dropping it while
    // tidying costs about 5 % of upload throughput, silently, and nothing in
    // the test suite will say so. Anything added here that is called once from
    // this path should carry it too, and any change to these functions wants
    // re-measuring rather than assuming.
    //
    // ---- the receive path ---------------------------------------------------
    //
    // The established-state receive path, in the steps RFC 9293 section 3.10.7.4 processes a segment in: whether it
    // is acceptable at all, what it acknowledges, what data it carries, and whether it closes the connection.
    //
    // Each phase is a function below rather than a numbered comment in one long
    // one. The order between them is not incidental and must not be shuffled:
    // the segment is judged against the receive window before anything it carries is used, the acknowledgement is
    // classified against the window as it was when the segment arrived, the data phase moves rcv_nxt, and the FIN is
    // only in sequence once the data before it has been taken.
    [[NET_HOT]] void processSynchronized(Conn&      connection,
                                         Seg&       segment,
                                         time_point now) {
        // RFC 9293 section 3.10.7.4, first: a segment outside the receive window is answered and dropped, all it
        // carries with it - its acknowledgement too. Asked second, after the acknowledgement had been taken, a
        // segment from far outside the window moved SND.UNA and set the send window: a sender who knew the
        // four-tuple needed an acknowledgement within RFC 5961's range of a window, nothing of RCV.NXT. Linux asks
        // before tcp_ack too (tcp_validate_incoming: tcp_sequence).
        Acceptance const acceptance = acceptability(connection, segment);
        if(acceptance == Acceptance::refused) {
            recordRepeat(connection, segment);
            refuse(connection, segment, now);
            return;
        }
        // Fifth: "if the ACK bit is off, drop the segment and return" - before its timestamp, its text and its FIN.
        // Taken, a segment without one was the blind injection RFC 5961 section 5.2 closes for one with an
        // acknowledgement: a sender who guessed RCV.NXT within a window, and no acknowledgement at all, put its
        // octets into the stream, closed it with a FIN, or set TS.Recent to its own TSval (PAWS then dropped the
        // peer's real segments as old). Linux drops it before tcp_validate_incoming (tcp_rcv_established,
        // tcp_rcv_state_process: "!th->ack && !th->rst && !th->syn"); a RST and a SYN were judged in process().
        if((segment.flags & tcp_flag::ack) == 0) {
            ++host().stats.tcpBadFlagsDropped;
            return;
        }
        // An acknowledgement of data never sent, or from more than a window ago, ends the segment: RFC 9293
        // section 3.10.7.4, "send an ACK, drop the segment, and return"; RFC 5961 section 5.2, "MUST be discarded
        // and an ACK sent back". It is the check a sender who cannot see the connection does not pass - it has
        // to guess SND.NXT as well as RCV.NXT - and it protected nothing: the challenge ACK went out, and then
        // the data and the FIN of the same segment were taken as if nothing had been found. Before the SACK
        // blocks of the segment are read as well (Linux's tcp_ack: its range checks before tcp_sacktag_write_queue).
        // Under the connection's limit of challenge ACKs (sendChallengeAck): a sender off the path can forge it.
        if(acknowledgesTheUnacceptable(connection, segment)) {
            ++host().stats.tcpBadAckDropped;
            sendChallengeAck(connection, now);
            return;
        }
        heard(connection, now);
        // RFC 7323 section 4.3: remember the peer's timestamp before anything else moves rcv_nxt, because the rule
        // is expressed against what we had already acknowledged when the segment arrived. PAWS (section 5.3, R1)
        // ran in process(), the window (R2) just above; and only now that the acknowledgement is found acceptable,
        // as in Linux (tcp_ack, then tcp_replace_ts_recent: "ts_recent update must be made after we are sure that
        // the packet is in window"). Recorded first, a segment at RCV.NXT that RFC 5961 section 5.2 then dropped
        // whole for an acknowledgement nobody sent had set TS.Recent to its own TSval, and PAWS dropped the peer's
        // real segments as old.
        recordTimestamp(connection, segment);

        bool const shutBefore = connection.sndWnd == 0;
        processAcknowledgement(connection, segment, now);
        // LAST-ACK: "If our FIN is now acknowledged, delete the TCB, enter the CLOSED state, and return" (RFC 9293
        // section 3.10.7.4, fifth). A repeat in the same segment was answered from the closed slot.
        if(connection.state == TcpState::closed) { return; }
        // "or if new data is received after CLOSE is called": the other half of section 3.6.1's SHLD-3 (release). Octets
        // past RCV.NXT, the one of a zero-window probe among them; a FIN alone is none, nor what came before. The peer
        // has the whole answer and our FIN in FIN-WAIT-2; until then what arrives is taken and not kept
        // (TcpConnection::queueReceived).
        if(!connection.used) {
            bool const unread = !segment.data.empty()
                             && seqGt(segment.seq + static_cast<std::uint32_t>(segment.data.size()),
                                      connection.rcvNxt);
            if(unread) { connection.resetOwed = true; }
            // (A peer that closes with the same segment has read to our FIN: in order.)
            if(connection.resetOwed && connection.state == TcpState::finWait2
               && (unread || (segment.flags & tcp_flag::fin) == 0))
            {
                ++host().stats.tcpUnreadResets;
                abort(connection, now, /*tellPeer=*/true, TcpCloseReason::userAbort);
                return;
            }
        }
        // FIN_WAIT_2's deadline is for a peer that went silent (onFinAcked). One that still sends - the half-close
        // of RFC 9293 section 3.6, read to its end by the application - starts the wait again with every segment:
        // a fixed deadline from our FIN reset it after sixty seconds of data still flowing. With the handle gone
        // nobody reads that: the wait is not started again, or a segment a minute would hold the slot for good.
        if(connection.state == TcpState::finWait2 && connection.used) {
            connection.timeWaitDeadline = now + Traits::tcpFinWait2;
        }
        // Into a shut window: its acknowledgement and window are taken (above), what it carries is not - unless that
        // acknowledgement opened the window. The rings share one arena (Traits::tcpSharedArena): the blocks the
        // send ring gave back for it are room for the probe's octet, and refused, nothing told the peer the window
        // was open (a window update goes out when the application reads) - it waited for its next probe, the
        // persist timer backing off. Asked after the acknowledgement as Linux asks it, in tcp_data_queue behind
        // tcp_ack; with rings of their own the window is what it was.
        if(acceptance == Acceptance::acknowledgementOnly && receiveWindow(connection) == 0) {
            noteWindowReopened(connection, shutBefore, now);
            refuse(connection, segment, now);
            return;
        }

        // Both phases run, and each says whether it owes the peer an
        // acknowledgement. Deliberately not `a || b`: a FIN that arrives with
        // data must still be processed when the data phase has already decided
        // to acknowledge.
        if(!segment.data.empty()) { noteOctets(connection, now, segment.data.size()); }
        bool const dataArrived = processIncomingData(connection, segment, now);
        bool const finArrived  = processFin(connection, segment, now);

        noteWindowReopened(connection, shutBefore, now);

        if(dataArrived || finArrived) {
            // Octets are progress where somebody reads them. Behind a released handle they are not: the peer that
            // sent them into a connection whose answer it does not take put the user timeout off for good.
            if(connection.used) { connection.lastProgress = now; }
            acknowledge(connection, segment, finArrived, now);
        }
    }

    // The peer is there: a segment of it was taken - past the first step and with an acceptable acknowledgement,
    // or the SYN of the handshake. Where the keepalive counts silence from (keepalive) and PAWS idleness (pawsReject).
    // Not from every segment of the four-tuple: Linux sets rcv_tstamp, from which its keepalive counts, in tcp_ack
    // only (behind tcp_validate_incoming), and icsk_ack.lrcvtime for data it takes.
    [[gnu::always_inline]] static void heard(Conn&      connection,
                                             time_point now) {
        connection.lastHeard  = now;
        connection.keepalives = 0;
    }

    // A window that was shut and has now reopened: the persist timer
    // backed rto off to the ceiling, and a pure window update (ack ==
    // SND.UNA, nothing acknowledged) is the only way it comes back - so
    // nothing re-armed the estimate and the next real loss cost 8 s.
    // Fresh from the estimate, as an advancing ACK would do.
    //
    // And off, unless octets are out: "When all outstanding data has been acknowledged, turn off the retransmission
    // timer" (RFC 6298 section 5.2), as an advancing ACK does too. What waited behind the window has not left, and the
    // timer starts as it does (sendData). Left running, it ran out where a staging ring had no room for new data all
    // that time: a loss was counted, the window cut to a segment and the timeout doubled, with nothing in flight; and
    // data that left just before had only the rest of it. Out is not the octet of a window probe the peer had no room
    // for (SND.MAX one past SND.NXT): it goes again with what waits.
    [[gnu::always_inline]] void noteWindowReopened(Conn&      connection,
                                                   bool       shutBefore,
                                                   time_point now) {
        if(shutBefore && connection.sndWnd != 0) {
            connection.lastProgress = now;
            if(connection.rtoRunning) {
                armRtoFresh(connection, now);
                connection.rtoRunning = connection.sndNxt != connection.sndUna
                                     || seqGt(connection.sndMax, connection.sndUna + 1U);
            }
        }
    }

    // What the first step of RFC 9293 section 3.10.7.4 makes of a segment.
    enum class Acceptance : std::uint8_t {
        taken,                 // acceptable: processed in full
        acknowledgementOnly,   // into a shut window: its acknowledgement is, what it carries is not
        refused,               // not acceptable: answered and dropped
    };

    // RFC 9293 section 3.10.7.4, first: "There are four cases for the acceptability test for an incoming
    // segment" (table 6), by SEG.LEN - its octets and its FIN; a SYN never gets here (process() challenges it, and
    // a simultaneous open's SYN-ACK is numbered past its SYN) - and RCV.WND, the window this end offers
    // (receiveWindow: never left of the edge it last put on the wire). A segment with octets is acceptable where
    // any of them falls into the window: table 6 asks of its first and its last, and a segment that overlaps the
    // window on both sides has neither in it - "trimming off any portions that lie outside the window" (the same
    // step) is what the section does with it, and Linux's tcp_sequence asks the same overlap.
    //
    // The left edge for what a segment says besides its octets is Linux's (tcp_sequence): RCV.WUP (rcvWup), the
    // RCV.NXT of the last acknowledgement sent. A segment that ends there or after it (SEG.SEQ + SEG.LEN, its FIN
    // counted) is taken for its acknowledgement, its window and its FIN; what it repeats of the stream is trimmed and
    // acknowledged at once, as a duplicate (processIncomingData, processFin), never taken twice. Table 6 refuses it
    // whole, and with it the acknowledgement on a retransmission that ends at RCV.NXT, and the peer's FIN sent again
    // in a simultaneous close that acknowledges ours: CLOSING waited for our FIN's retransmission timer. Linux takes
    // from RCV.WUP on (tcp_sequence: "before(end_seq, tp->rcv_wup)" drops); BSD trims any duplicate and goes on to
    // the acknowledgement (tcp_do_segment: todrop, TF_ACKNOW). RCV.NXT in its place refused what the peer sent
    // before its data that arrived first - reordered, its duplicate acknowledgements: answered, but not counted, and
    // the loss the fast retransmit repairs waited for the retransmission timer (test_sim_tcp's roomy nodes on the
    // worst wire, a tenth more timeouts; test_tcp_requirements). A segment without octets that starts behind RCV.WUP
    // is still refused and answered: the keepalive and the zero-window probe of sections 3.8.4 and 3.8.6.1, sent at
    // SND.UNA - 1 so that they draw exactly this once what they repeat was acknowledged.
    //
    // "If the RCV.WND is zero, no segments will be acceptable, but special allowance should be made to accept valid
    // ACKs, URGs, and RSTs": a segment whose octets reach past RCV.NXT - the zero-window probe of section 3.8.6.1, a
    // retransmission across RCV.NXT - is taken for its acknowledgement and its window, and answered (refuse) for
    // what it carries, unless its acknowledgement gave a shared arena's blocks back (processSynchronized); a RST
    // was judged in process(). One that brings no octet past RCV.NXT takes no room and is taken: a FIN alone at
    // RCV.NXT goes into the shut window, as in Linux's tcp_data_queue ("Some stacks are known to send bare FIN
    // packets in a loop even if we send RWIN 0 in our ACK"), refused it is sent again for as long as the window
    // stays shut.
    //
    // A segment without octets may stand at the right edge itself, RCV.NXT + RCV.WND, as in BSD's tcp_input and
    // Linux's tcp_sequence: it takes no sequence number, and a sender whose octets filled the window sends its
    // acknowledgements from there - refused while an octet before them was missing, they were lost to the send
    // side. With the window shut that edge is RCV.NXT: table 6's "SEG.SEQ = RCV.NXT".
    //
    // Static, with the edge and the window as arguments: the backlog asks it of the third step of a handshake with
    // what its SYN-ACK offered (processHalfOpen).
    [[gnu::always_inline]] [[nodiscard]] static Acceptance acceptability(Seg const&    segment,
                                                                         Seq           next,
                                                                         std::uint32_t window,
                                                                         Seq           leftEdge) {
        std::uint32_t const octets = static_cast<std::uint32_t>(segment.data.size());
        Seq const end = segment.seq + octets + ((segment.flags & tcp_flag::fin) ? 1U : 0U);
        if(seqLt(end, leftEdge)) { return Acceptance::refused; }
        // From here on the segment ends at RCV.WUP or after it.
        if(window == 0) {
            // No octet past RCV.NXT: an acknowledgement at RCV.NXT, a FIN alone there or one sent again, a duplicate
            // that ends between RCV.WUP and RCV.NXT.
            if(!seqGt(segment.seq + octets, next)) { return Acceptance::taken; }
            // The allowance is for an acknowledgement: without the ACK bit the octets are all there is to it.
            return seqLeq(segment.seq, next) && (segment.flags & tcp_flag::ack) != 0
                   ? Acceptance::acknowledgementOnly
                   : Acceptance::refused;
        }
        bool const inWindow = end == segment.seq ? seqLeq(segment.seq, next + window)
                                                 : seqLt(segment.seq, next + window);
        return inWindow ? Acceptance::taken : Acceptance::refused;
    }

    [[gnu::always_inline]] [[nodiscard]] Acceptance acceptability(Conn const& connection,
                                                                  Seg const&  segment) const {
        return acceptability(segment,
                             connection.rcvNxt,
                             static_cast<std::uint32_t>(receiveWindow(connection)),
                             connection.rcvWup);
    }

    // RFC 9293 section 3.10.7.4, first: "If an incoming segment is not acceptable, an acknowledgment should be sent
    // in reply (unless the RST bit is set, if so drop the segment and return): <SEQ=SND.NXT><ACK=RCV.NXT><CTL=ACK>.
    // After sending the acknowledgment, drop the unacceptable segment and return." The keepalive and the
    // zero-window probe of a peer (sections 3.8.4, 3.8.6.1) are sent at SND.NXT - 1 so that they are not acceptable
    // and draw exactly this; unanswered, a lost window update is never repaired. TIME-WAIT answers so too
    // (process()). An octet received twice is reported (RFC 2883).
    //
    // The answer to a segment that carries nothing - no octet, no FIN - is rate limited (answerUnacceptable).
    [[NET_COLD]] void refuse(Conn&      connection,
                             Seg const& segment,
                             time_point now) {
        noteDuplicate(connection, segment);
        if(!segment.data.empty()) {
            // All of it received before (its FIN too, if it has one), or beyond the window or into a shut one.
            std::uint32_t const length = static_cast<std::uint32_t>(segment.data.size())
                                       + ((segment.flags & tcp_flag::fin) ? 1U : 0U);
            if(seqLeq(segment.seq + length, connection.rcvNxt)) {
                ++host().stats.tcpRxDuplicateSegments;
            } else {
                ++host().stats.tcpRxOutOfWindow;
            }
        } else {
            ++host().stats.tcpRxEmptyOutOfWindow;
        }
        answerUnacceptable(connection, segment, now);
    }

    // Whether the acknowledgement owed `segment`, which is not acceptable, is held back: Linux's
    // tcp_oow_rate_limited, over a connection's time (answerUnacceptable) or a handshake's in the backlog
    // (processHalfOpen). One that carries octets or a FIN and no SYN is always answered and spends nothing ("Data
    // packets without SYNs are not likely part of an ACK loop"); any other is held back, and counted, within
    // tcpOutOfWindowAckInterval of the last answer of the limited kind (answeredLately).
    [[nodiscard]] bool outOfWindowAnswerHeldBack(Instant<Clock>& answeredAt,
                                                 Seg const&      segment,
                                                 time_point      now) {
        bool const carries = (!segment.data.empty() || (segment.flags & tcp_flag::fin) != 0)
                          && (segment.flags & tcp_flag::syn) == 0;
        if(carries || !answeredLately(answeredAt, now)) { return false; }
        ++host().stats.tcpOutOfWindowLimited;
        return true;
    }

    // The acknowledgement owed a segment that is not acceptable - outside the window (refuse), or older than
    // TS.Recent (pawsReject; RFC 7323 section 5.3, R1). For one that carries nothing - no octet, no FIN - or a SYN,
    // at most one a connection every tcpOutOfWindowAckInterval, as Linux's tcp_oow_rate_limited (tcp_invalid_ratelimit,
    // 500 ms by default): two ends that each find the other's acknowledgement unacceptable - desynchronised, or
    // behind a box that rewrites sequence numbers - would answer each other for ever, and a sender who knows the
    // four-tuple gets one frame sent for each it forges. Not the answer to octets or a FIN (tcp_oow_rate_limited:
    // "Data packets without SYNs are not likely part of an ACK loop"): the peer sends them again until it has it. A
    // probe of a shut window that carries nothing (Linux's: the first after its retransmission timeout, from 200 ms
    // on) is held back too when it comes that early after an answer: a window that opens is told without being asked
    // (service). The time is the connection's, shared with its challenge ACKs (sendChallengeAck), as Linux shares
    // last_oow_ack_time - never the stack's: what one connection is answered then tells nothing of another.
    void answerUnacceptable(Conn&      connection,
                            Seg const& segment,
                            time_point now) {
        if(outOfWindowAnswerHeldBack(connection.outOfWindowAckAt, segment, now)) { return; }
        sendAck(connection, now);
    }

    // RFC 2883 section 4 (1): the octets of the most recent segment behind RCV.NXT are here twice, and the next
    // acknowledgement's first SACK block says so. One ahead of it that is parked already is found when it is to be
    // parked (TcpOutOfOrder::park).
    [[gnu::always_inline]] static void noteDuplicate([[maybe_unused]] Conn&      connection,
                                                     [[maybe_unused]] Seg const& segment) {
        if constexpr(Traits::tcpDuplicateSack) {
            if(segment.data.empty()) { return; }
            Seq const segEnd = segment.seq + static_cast<std::uint32_t>(segment.data.size());
            Seq const end    = seqLt(segEnd, connection.rcvNxt) ? segEnd : connection.rcvNxt;
            connection.recovery.duplicate
              = seqGt(end, segment.seq) ? SackBlock{segment.seq, end} : SackBlock{};
        }
    }

    // Now, or shortly? RFC 1122 section 4.2.3.2.
    //
    // An ACK held for a few tens of milliseconds often costs nothing and saves a
    // whole frame - it rides out with data we were going to send anyway, or
    // covers the next segment too. On this part that is a pool packet and a
    // burst of SPI transactions to the chip that is already the bottleneck.
    //
    // Everything below decides when holding it would be WRONG rather than
    // merely late, and each case is a way this optimisation classically breaks:
    //
    //   * out-of-order data - the peer is waiting for duplicate ACKs to trigger
    //     fast retransmit (RFC 5681 section 3.2). Delaying them turns a
    //     one-RTT repair into an RTO, which is the single worst outcome here.
    //   * a FIN - the peer is closing and has nothing left to send, so nothing
    //     will carry the ACK and the delay is pure teardown latency.
    //   * every second full-sized segment, which the specification requires
    //     outright. Without it a bulk sender stalls waiting for a window that
    //     is only advertised on a timer.
    //   * a zero or newly-opened window: the peer cannot send until it hears
    //     about it, so an ACK it is blocked on must not be held.
    [[gnu::always_inline]] void acknowledge(Conn&      connection,
                                            Seg const& segment,
                                            bool       finArrived,
                                            time_point now) {
        if constexpr(Traits::tcpDelayedAck.count() == 0) {
            sendAck(connection, now);
            return;
        } else {
            connection.unackedBytes += static_cast<std::uint32_t>(segment.data.size());

            // `ackImmediately` is set by the data phase when the stream is not
            // contiguous - a segment parked ahead of a hole, or one that just
            // filled it. Asking the out-of-order pool here instead would mean
            // walking it on every segment for an answer the phase that parked
            // the data already knew.
            // RFC 9293 section 3.8.6.3 asks for one "for at least every second
            // full-sized segment or 2*RMSS bytes of new data" (SHLD-19): bytes,
            // however they were segmented, because a sender that never fills a
            // segment is exactly the one a size-based rule starves. Of the two,
            // the earlier: two full segments as they come, the MSS less the
            // options on each (section 3.8.6.2.2: the receiver takes its own
            // Eff.snd.MSS for the sender's, effectiveMss), as Linux v6.12 counts
            // payload (tcp_input.c: __tcp_ack_snd_check against rcv_mss,
            // tcp_measure_rcv_mss). Counted against 2*RMSS, which the RFC allows
            // too, two segments with timestamps were 24 octets short: the
            // acknowledgement came with every third, and a sender whose queue or
            // window holds less than three waited out the delay.
            // The options added on the left, not taken off on the right: 20
            // octets less of the per-segment path, which runs from RAM.
            // Data into a window the peer knows shut (a probe, RFC 9293 section 3.8.6.1, or one sent before it
            // knew) found room: the peer sends nothing more until it hears of it. Where the connections take turns
            // on the link's ring, the turn's window update tells it (below).
            // The second full segment's waits for the application's turn (below) where it used the part up, on a
            // connection that answers: sent at once, each pair drew a frame of its own ahead of its answer, and the
            // peer's next pair came before the answer had left. The part has no room for a third, and it waits once
            // for each answer: what a long request brings before its answer goes on at once. Only beside others that
            // receive: their parts keep the ring busy meanwhile. A part that is used up alone was all the ring
            // offers, which stands empty until the peer hears of it. So is a part of two on a ring of two frames
            // (smallRing), whoever receives by now: it was offered when nobody else did. And only while all of them
            // answer: one that waits has one pair under way where it had two. Among echoes each gives up as much and
            // the frames saved are more; beside three uploads, whose acknowledgements go on at once, one echo lost a
            // sixth of what it moved to them.
            static_assert(Conn::ringOfThree == (sharesLinkRing && !smallRing));
            bool atOnce = true;
            if constexpr(Conn::ringOfThree) {
                atOnce = !(secondSegmentCame(connection) && partUsedUp(connection) && receivers_ > 1
                           && silent_ == 0 && std::exchange(connection.sentSinceAckWaited, false));
            }
            if(finArrived || connection.ackImmediately || (secondSegmentCame(connection) && atOnce)
               || connection.rx.freeSpace() == 0 || (!sharesLinkRing && connection.lastAdvWnd == 0))
            {
                sendAck(connection, now);
                return;
            }
            // The peer has no room left in its part of the link's ring: it waits for this acknowledgement - but not
            // longer than the application's next turn, whose answer (an echo, a reply) takes it along. Sent at once,
            // it was a frame of its own ahead of every segment such a connection sent back. Only where something
            // answers (answers): held on an upload, the sender waited for it - on a board four uploads beside four
            // downloads moved a third less, and of sixteen uploads taking turns, one had a turn in two.
            // Taking turns (takesTurns), an upload's sender waits for its next turn, not for this acknowledgement:
            // the window it carried was shut. The turn's window update takes it along (or the delayed one's timer,
            // should the turn be later); sent at once, every segment drew two frames, this and the turn's - twelve
            // uploads moved a fifth less than eight over a W5500, a tenth less over a CH390.
            if(partUsedUp(connection)) {
                if(!answers(connection)) {
                    if(!takesTurns(connection)) {
                        sendAck(connection, now);
                        return;
                    }
                } else {
                    connection.ackAfterPasses = 2;
                }
            } else if(lastSegmentOfPart(connection) && !answers(connection)) {
                sendAck(connection, now);
                return;
            }

            // Already owed: leave the earlier deadline standing rather than
            // pushing it back. Re-arming on every segment is how a delayed ACK
            // becomes an indefinitely deferred one under a steady trickle.
            if(!connection.ackDueAt.set()) { connection.ackDueAt = now + Traits::tcpDelayedAck; }
        }
    }

    // ---- phase 1: what the segment acknowledges -----------------------------

    // The peer's window, SND.WND, and with it the largest it has offered: MAX.SND.WND, how far behind SND.UNA an
    // acknowledgement may lie and still be acceptable (RFC 9293 section 3.10.7.4 for an RFC 5961 stack). Bounded by
    // the window offered now, a peer that had shut its window had every older acknowledgement refused - and the data
    // of its own segments that the network delivered late with it.
    static void takeWindow(Conn&         connection,
                           std::uint32_t window) {
        connection.sndWnd    = window;
        connection.sndWndMax = std::max(connection.sndWndMax, window);
    }

    // The highest sequence number sent: snd_nxt, or above it after a path-MTU
    // rewind until the resend catches up (TcpConnectionState::sndMax).
    [[gnu::always_inline]] [[nodiscard]] static Seq highestSent(Conn const& connection) {
        return seqGt(connection.sndMax, connection.sndNxt) ? connection.sndMax : connection.sndNxt;
    }

    // Does this ACK cover data we sent and had not yet seen acknowledged?
    [[gnu::always_inline]] [[nodiscard]] static bool ackAdvancesWindow(Conn const& connection,
                                                                       Seg const&  segment) {
        return seqGt(segment.ack, connection.sndUna)
            && seqLeq(segment.ack, highestSent(connection));
    }

    // RFC 5681 section 3.2: a duplicate ACK is one that acknowledges nothing
    // new, carries no data, is not a SYN or FIN, arrives while data is
    // outstanding, AND does not change the advertised window.
    //
    // That last requirement is the one it is tempting to leave out, and it is
    // not a technicality. A pure ACK that merely updates the window is an
    // entirely normal thing for a peer to send; without this test every one of
    // them counts as a duplicate while we have data outstanding, and three then
    // trigger fast retransmit and halve the congestion window for no loss
    // whatsoever.
    //
    // It only bites when the peer's window actually moves, which is exactly
    // when the peer is ALSO receiving from us - so a one-way transfer never
    // meets it and a bidirectional one meets it continuously. Measured on TCP
    // echo: 403 "duplicate" ACKs and 95 fast retransmits in eleven seconds,
    // while the peer's own counters showed it had barely retransmitted
    // anything, with cwnd pinned at two segments so the peer's 40 ms
    // delayed-ACK timer set the pace.
    //
    // `connection.sndWnd` still holds the PREVIOUS window here: it is updated
    // by the caller, after classification.
    [[gnu::always_inline]] [[nodiscard]] static bool isDuplicateAck(Conn const& connection,
                                                                    Seg const&  segment) {
        return segment.ack == connection.sndUna && seqGt(connection.sndNxt, connection.sndUna)
            && segment.data.empty() && (segment.flags & (tcp_flag::syn | tcp_flag::fin)) == 0
            && scaledWindow(connection, segment) == connection.sndWnd;
    }

    // RFC 9293 section 3.10.7.4, fifth, for a stack with RFC 5961 section 5.2: an acknowledgement is acceptable in
    // SND.UNA - MAX.SND.WND =< SEG.ACK =< SND.NXT (SND.NXT the highest sent: SND.MAX after a path-MTU rewind). One
    // for something not yet sent, or from more than the largest window the peer offered ago, is no peer's of this
    // connection: both used to be silently ignored. The range holds what advances SND.UNA and the duplicate
    // (ackAdvancesWindow, isDuplicateAck) and what is merely old.
    [[gnu::always_inline]] [[nodiscard]] static bool
    acknowledgesTheUnacceptable(Conn const& connection,
                                Seg const&  segment) {
        return seqGt(segment.ack, highestSent(connection))
            || seqLt(segment.ack,
                     connection.sndUna - std::max<std::uint32_t>(connection.sndWndMax, 1U));
    }

    // An acceptable acknowledgement (acknowledgesTheUnacceptable asked first).
    [[gnu::always_inline]] void processAcknowledgement(Conn&      connection,
                                                       Seg&       segment,
                                                       time_point now) {
        if constexpr(Traits::tcpRecoveryExtras) {
            connection.recovery.sackedBefore = Sack::sackedBytes(connection);
        }
        // What the peer reported holding, folded in before the ACK is
        // classified: a duplicate ACK carrying a new SACK block is the signal
        // that a *further* segment was lost, and recovery reads the scoreboard
        // to decide what to send.
        if constexpr(Traits::tcpSack) {
            for(std::size_t i = 0; i < segment.sackN; ++i) {
                if(seqGt(segment.sack[i].right, highestSent(connection))) {
                    ++host().stats.tcpSackBlocksRejected;
                }
            }
        }
        updateScoreboard(connection, segment);
        if constexpr(Traits::tcpSack) {
            if(connection.mssProbing && segment.sackN != 0) [[unlikely]] {
                fullSizeSacked(connection, segment, now);
            }
        }
        noteSackedStep(connection);
        duplicateHeardOf(connection, segment, now);

        // An acknowledgement that repeats the last one - the same number, no data, the same window - whether or
        // not anything is outstanding. With nothing outstanding it is no "duplicate ACK" for fast retransmit,
        // and it is how a peer without DSACK says that a probe arrived twice.
        [[maybe_unused]] bool const repeats
          = segment.ack == connection.sndUna && segment.data.empty()
         && (segment.flags & (tcp_flag::syn | tcp_flag::fin)) == 0
         && scaledWindow(connection, segment) == connection.sndWnd;

        // Asked of the window as it was: whether the acknowledgement is a duplicate (RFC 5681 section 2, (e)) and,
        // above, whether it repeats the last one.
        bool const advances  = ackAdvancesWindow(connection, segment);
        bool const duplicate = !advances && isDuplicateAck(connection, segment);
        // RFC 9293 section 3.10.7.4: "If SND.UNA =< SEG.ACK =< SND.NXT, the send window should be updated. If
        // (SND.WL1 < SEG.SEQ or (SND.WL1 = SEG.SEQ and SND.WL2 =< SEG.ACK)), set SND.WND <- SEG.WND". Taken from
        // every acceptable ACK, an acknowledgement the network held back shut an open window, and the data behind a
        // window update, arriving late, opened a shut one.
        //
        // And from an acknowledgement that moved SND.UNA, whatever its SEG.SEQ - Linux's tcp_may_update_window
        // ("after(ack, tp->snd_una)"). Such a segment is no old one, the kind the check is there to keep out: the
        // segment that set the window acknowledged less, and a peer's acknowledgement only grows, so it was sent
        // after that one - a segment that fills a hole late, sent again behind the one that set SND.WL1, and
        // offering the window of its time. Not taken, "SND.WND is an offset from SND.UNA" (the same step): left as it
        // was, the right edge moved on by what was acknowledged, past the edge the peer offered, and the stack sent
        // there - octets the peer's first step refuses, acknowledgements numbered behind them refused too (on the
        // simulated wire the scarce nodes took twice as long). Lowered by what was acknowledged instead, as BSD's
        // tcp_do_segment (snd_wnd -= acked), the edge stayed where the older segment had put it: behind the one the
        // peer offered with the acknowledgement, the stack waited for a window it had been given and probed for it
        // (test_sim_tcp's twelve loss and reorder cells: a quarter more window probes, 45 connections given up
        // against 38). SND.WL1 and SND.WL2 are its own then, as tcp_update_wl sets them: a copy of an older segment
        // delivered again acknowledges less than SND.UNA and is not taken.
        //
        // Taken before anything the acknowledgement sets off is sent - NewReno's next repair (onAckAdvanced), the
        // repair after a timeout, SACK recovery, fast retransmit, RACK, the loss probe: they send into SND.UNA +
        // SND.WND, and with SND.UNA moved and SND.WND still the window of the segment before, that edge lay on by
        // what was acknowledged - a repair, a full segment, reached past the edge the peer offered with it
        // (test_sim_options_board, timestamps only, scarce, on a clean wire). Linux's tcp_ack takes the window
        // (tcp_ack_update_window) before tcp_fastretrans_alert sends.
        if(seqLeq(connection.sndUna, segment.ack)
           && (advances || seqLt(connection.sndWl1, segment.seq)
               || (connection.sndWl1 == segment.seq && seqLeq(connection.sndWl2, segment.ack))))
        {
            takeWindow(connection, scaledWindow(connection, segment));
            connection.sndWl1 = segment.seq;
            connection.sndWl2 = segment.ack;
        }
        if(advances) {
            applyAdvancingAck(connection, segment, now);
        } else if(duplicate) {
            applyDuplicateAck(connection, segment, now);
        } else if(Traits::tcpForwardRto && connection.rtoRecovery) {
            forwardRtoReported(connection, now);
        }
        lossProbeAcked(connection, segment, repeats, now);
        adaptReorderingWindow(connection, segment);
        (void)detectLossByTime(connection, now);
        (void)detectLostRetransmission(connection, now);
        if constexpr(Traits::tcpRecoveryExtras) {
            // What follows until the next acknowledgement is the timers' and knows of none.
            connection.recovery.sackedStep = 0;
            connection.recovery.ackedStep  = 0;
        }
    }

    // The peer acknowledged something new: retire it from the send queue, take
    // a round-trip sample, and re-arm or stop the retransmission timer.
    [[gnu::always_inline]] void applyAdvancingAck(Conn&      connection,
                                                  Seg&       segment,
                                                  time_point now) {
        std::uint32_t const acked = segment.ack - connection.sndUna;
        std::uint32_t const dataAcked
          = std::min<std::uint32_t>(acked, static_cast<std::uint32_t>(connection.tx.size()));
        connection.tx.consume(dataAcked);
        connection.sndUna = segment.ack;
        // More than a small segment's worth past where the full-size segments began: one of them got through.
        if(connection.mssProbing
           && seqGt(segment.ack, connection.mssProbeSeq + connection.mssProbeFallback))
        {
            fullSizeCarried(connection, now);
        }
        // The peer has what was sent: the next hop towards it carried it, and the neighbour cache need not ask
        // (RFC 4861 section 7.3.1: "receipt of a (new) acknowledgment indicates that previously sent data
        // reached the peer"). Told once a second a connection, not with every acknowledgement.
        if constexpr(Traits::neighborReachability) {
            if(!connection.reachabilityTold.set()
               || now - connection.reachabilityTold.at() >= std::chrono::seconds{1})
            {
                connection.reachabilityTold = now;
                l3().confirmReachable(connection.remoteIp, now);
            }
        }
        // Past a rewound snd_nxt: that data arrived after all - do not send it
        // again. And keep snd_max from going stale behind snd_una (a value
        // 2^31 behind would read as ahead).
        if(seqGt(connection.sndUna, connection.sndNxt)) { connection.sndNxt = connection.sndUna; }
        if(seqGt(connection.sndUna, connection.sndMax)) { connection.sndMax = connection.sndUna; }
        if constexpr(Traits::tcpRecoveryExtras) { connection.recovery.ackedStep = acked; }
        connection.lastProgress = now;
        connection.dupAcks      = 0;   // the window moved: this is not a duplicate
        if constexpr(Traits::tcpSack) {
            // What was sent again and is acknowledged now leaves `pipe` by itself: it counts what was sent
            // again of what the peer still does NOT hold (TcpSack.hpp).
            updateScoreboard(connection, segment);   // re-clip now that sndUna moved
        }
        noteSackedStep(connection);
        onAckAdvanced(connection, acked, now);
        // A timestamp echo measures the round trip even across a
        // retransmission; the Karn-limited sampler is the fallback for a peer
        // that does not carry the option.
        [[maybe_unused]] bool const timing  = connection.rttTiming;
        bool const                  sampled = collectTimestampRtt(connection, segment, now);
        if(!sampled) { collectRttSample(connection, now); }
        if constexpr(Traits::tcpLossProbe) {
            // RFC 8985 section 7.3: a probe is sent only when a round trip was measured since the last one.
            if(sampled || (timing && !connection.rttTiming)) { connection.probe.rttSince = true; }
        }
        if(connection.finSent && seqGeq(connection.sndUna, connection.finSeq + 1)) {
            onFinAcked(connection, now);
        }
        // RFC 6298 (5.2): off "when all outstanding data has been acknowledged" - up to snd_max: after a path-MTU
        // rewind or a probe, octets past SND.NXT are out, and stopped here nothing else woke the connection
        // (fuzz_tcp_board, regression no_timer_after_a_path_mtu_rewind). Linux's tcp_rearm_rto asks packets_out.
        if(connection.sndUna == highestSent(connection)) {
            stopRto(connection);
        } else {
            armRtoFresh(connection, now);
        }
        // Section 7.2: "upon receiving an ACK that cumulatively acknowledges new data".
        scheduleLossProbe(connection, now);
    }

    // Outside a repair: whether a duplicate may only answer what this end sent twice - after a timeout that a delay
    // caused, the whole flight - and tells of no loss. A block above the acknowledgement speaks for one, also where it
    // was reported before (RFC 6675 section 2 would count new octets only) - asked of the segment, not of the
    // scoreboard, which takes no block from a peer that did not permit SACK, nor one above SND.NXT after a path-MTU
    // rewind. Blocks below it, not further back than the largest window, report what came twice (RFC 2883); others are
    // of nothing this end sent - a box on the path shifts the sequence numbers and not the blocks -, and the duplicate
    // counts. Without any block, RFC 6582 section 3.2, step 2, decides: no fast retransmit unless the acknowledgement
    // "covers more than recover". Towards a peer without SACK behind a timeout's repair only; section 4 leaves
    // exceptions to the sender. Linux holds back behind a fast recovery as well (v6.12 tcp_input.c,
    // tcp_try_undo_recovery): there a loss of the first new segment waited for the timer, against a window halved once
    // more where the path had reordered. Equal, not at most: long after a repair `recover` is 2^31 behind.
    [[nodiscard]] static bool answersACopy(Conn const& connection,
                                           Seg const&  segment) {
        if(connection.fastRecovery || connection.rtoRecovery) { return false; }
        if constexpr(Traits::tcpSack) {
            if(segment.sackN != 0) {
                auto const sentLately = [&](auto const& block) {
                    return segment.ack - block.right <= connection.sndWndMax;
                };
                return std::ranges::all_of(std::span{segment.sack}.first(segment.sackN),
                                           sentLately);
            }
        }
        return connection.sndUna == connection.recover;
    }

    // A duplicate ACK is the receiver telling us it got a segment out of order,
    // i.e. that something before it was lost. RFC 5681 fast retransmit: after
    // the threshold, resend the oldest unacknowledged segment immediately
    // instead of waiting out the retransmission timeout, which on a local link
    // is hundreds of times the round trip.
    [[gnu::always_inline]] void applyDuplicateAck(Conn&      connection,
                                                  Seg const& segment,
                                                  time_point now) {
        ++host().stats.tcpDupAcks;
        if(answersACopy(connection, segment)) { return; }
        if(connection.dupAcks < 255) { ++connection.dupAcks; }
        if(connection.rtoRecovery && forwardRtoAcked(connection, 0, now)) { return; }

        // RFC 8985 section 6.2, step 4: "if some reordering has been observed, then RACK does not trigger fast
        // recovery based on DupThresh" - three duplicates are then what reordering looks like, and time decides.
        // Not inside a recovery: one that time began (detectLossByTime, after ONE duplicate) is met by its third
        // duplicate here, and starting over sent every hole a second time and forgot what was already out again.
        // Nor while what a timeout found in flight is being sent again: the duplicates are the answers to that, as
        // those that follow the last of it are (answersACopy).
        if(connection.dupAcks == Traits::tcpDupAckThreshold && !connection.fastRecovery
           && !connection.rtoRecovery && !reorderingDefers(connection))
        {
            // RFC 5681: three duplicates mean a segment was lost while later
            // ones arrived, so the path is still delivering. Halve the window
            // rather than collapsing it.
            ++host().stats.tcpFastRetransmits;
            beginEpisode(connection, /*byTime=*/false);
            enterLoss(connection);
            connection.recover      = connection.sndNxt;
            connection.fastRecovery = true;
            if constexpr(Traits::tcpLossProbe) { connection.probe.close(); }
            if(sackActive(connection)) {
                // With a scoreboard, cwnd stays at ssthresh and `pipe` does the
                // accounting. Inflating by three MSS here is NewReno's way of
                // estimating what left the network, and estimating a number we
                // can compute exactly would only make recovery burstier.
                enterSackRecovery(connection, now);
            } else {
                // Inflate by the duplicates as evidence that those segments
                // left the network.
                connection.cwnd = connection.ssthresh + 3U * connection.mss;
                fastRetransmit(connection, now);
            }
        } else if(connection.fastRecovery) {
            if(sackActive(connection)) {
                // A later duplicate usually carries a new SACK block, which
                // means another hole just became visible. `pipe` has already
                // dropped by the newly reported bytes, so this immediately
                // sends the next repair.
                reduceInProportion(connection, 0, /*advances=*/false);
                sackRecovery(connection, now);
            } else {
                connection.cwnd += connection.mss;   // another segment left the network
            }
        }
    }

    // ---- phase 2: the data the segment carries ------------------------------

    // Whether a segment that would be held back (processIncomingData) ends the hold instead. Only a resend counts:
    // the peer, told where rcvNxt is (rxHeldBackTold), sends the held octet again - a copy that arrives while the
    // holding acknowledgement waits in the staging ring, or in the instant it was made, was on its way before. And not
    // every resend. One within a few round trips is the peer's ordinary repair - fast retransmit or RACK answering the
    // hold's own duplicate acknowledgements - and the room may still come; each give-in is reneging the peer sees. A
    // scarce node against a peer with room (test_sim_tcp, thirty seeds of its three scenarios) gave in 1459 times when
    // any resend ended the hold, 941 times with this bound. So the hold ends at once only when no ring of the arena can
    // grow - down to its floor and what it owes, the blocks the reported run waits for are held by rings that may wait for this very
    // connection - and otherwise on a resend at least four smoothed round trips after the holding acknowledgement.
    // Before the first round-trip sample the smoothed round trip is zero: then any resend ends it. Asked on a held
    // segment only, never of one that goes in whole.
    [[gnu::always_inline]] [[nodiscard]] bool holdEnds(Conn const& connection,
                                                       time_point  now) const {
        if(!connection.rxHeldBackTold.set() || now <= connection.rxHeldBackTold.at()
           || !host().stagedHasLeft(connection.rxHeldBackFrame))
        {
            return false;
        }
        if constexpr(Traits::tcpSharedArena) {
            if(arena_.available() <= Traits::tcpArenaFloor + arena_.owed()) { return true; }
        }
        constexpr std::uint32_t roundTrips = 4;
        return now - connection.rxHeldBackTold.at() >= roundTrips * connection.rtt.smoothed();
    }

    // Take what the segment carries, into the receive queue if it is the next
    // thing we need or into the out-of-order cache if it is ahead of it.
    // Returns whether the peer is owed an acknowledgement.
    [[gnu::always_inline]] [[nodiscard]] bool processIncomingData(Conn&      connection,
                                                                  Seg&       segment,
                                                                  time_point now) {
        if(segment.data.empty()) { return false; }

        Seq const segEnd = segment.seq + static_cast<std::uint32_t>(segment.data.size());
        noteDuplicate(connection, segment);
        if(!canReceive(connection.state)) {
            // The peer's FIN is in. What repeats data from before it is a duplicate like any other; what lies
            // behind it is data after the end of the stream.
            if(seqGt(segEnd, connection.rcvNxt)) {
                ++host().stats.tcpRxAfterFin;
            } else {
                ++host().stats.tcpRxDuplicateSegments;
                // It ends at RCV.WUP or after it (acceptability refused one that ends before): answered at once, as
                // a repeat before the FIN is (below) - Linux's tcp_data_queue acknowledges a retransmit at once in
                // CLOSE-WAIT too, BSD's tcp_do_segment trims it with TF_ACKNOW. Without it, data repeated up to
                // RCV.NXT after the FIN went unanswered.
                connection.ackImmediately = true;
                return true;
            }
            return false;
        }

        if(seqLeq(segment.seq, connection.rcvNxt) && seqGt(segEnd, connection.rcvNxt)) {
            // Starts at or before what we need and carries something new. The
            // "before" case is a retransmission that overlaps data we already
            // have - common whenever an ACK was lost - and the overlap has to
            // be trimmed rather than the whole segment dropped, or the sender
            // can only ever make progress by resending on an exact boundary.
            std::uint32_t const skip  = connection.rcvNxt - segment.seq;
            auto                fresh = segment.data.subspan(skip);
            if(skip != 0) { ++host().stats.tcpRxOverlapTrimmed; }
            // Not to the first octet of data a SACK block reported, nor into it, unless all of it fits behind
            // (TcpOutOfOrder::storable), and the peer is told at once - until the hold ends (holdEnds): the room the
            // reported data waits for may never come, the arena's blocks held by rings that wait for this very
            // connection (two nodes with 16 KiB windows over 1 KiB arena blocks, echoing to six clients, held them so
            // until their connections gave up). What fits goes in then, the rest of the reported data stays parked,
            // and the acknowledgement stops inside it this once - RFC 6675 section 5.1: "In order to avoid memory
            // deadlocks, the TCP receiver is allowed to discard data that has already been selectively
            // acknowledged"; nothing is discarded here.
            bool              heldBack = false;
            Seq const         heldFrom = connection.rcvNxt;
            std::size_t const whole    = fresh.size();
            auto const limit = ooo_.storable(connection, fresh.size(), connection.rx.freeSpace());
            if(limit.heldBack && limit.octets < fresh.size()) {
                if(holdEnds(connection, now)) {
                    // Acknowledged at once all the same: the drain takes the parked rest as far as there is room, or
                    // the copy fills the ring (acknowledge: a zero window is not held).
                    ++host().stats.tcpRxHoldAbandoned;
                } else {
                    heldBack = true;
                    fresh    = fresh.first(limit.octets);
                }
            }

            std::size_t const accepted = acceptInOrderData(connection, fresh);
            connection.rcvNxt += static_cast<std::uint32_t>(accepted);
            // What was held back up to the reported data waits parked at rcvNxt, reported by no SACK block: the drain
            // takes it, and the run behind it, when the ring has room for all - the application's read or another
            // ring's block may come before the peer resends it.
            if(heldBack) {
                std::size_t const upTo = std::min(whole, limit.octets + 1);
                if(upTo > accepted) {
                    ooo_.park(host(),
                              connection,
                              connection.rcvNxt,
                              segment.data.subspan(skip + accepted, upTo - accepted));
                }
            }
            // If the drain moves rcvNxt, a hole was just filled and blocks
            // parked behind it became contiguous - a large jump the peer is
            // very likely still repairing. Acknowledge that at once rather than
            // on a timer, so it stops retransmitting.
            //
            // Measured against the drain rather than asked of the out-of-order
            // pool: the pool has no per-connection emptiness query, and adding
            // one would walk it on every in-order segment to learn something
            // this comparison already shows.
            //
            // Not behind this segment's FIN, in sequence now: the stream ends there (RFC 9293 section 3.10.7.4, eighth
            // step), and what is parked lies behind it - processFin takes the FIN and gives that up (takeFin), as
            // Linux's tcp_data_queue takes the FIN before its out-of-order queue. Drained first, it went to the
            // application as data, and the FIN, behind rcvNxt then, was never taken.
            Seq const  beforeDrain = connection.rcvNxt;
            bool const endsHere
              = (segment.flags & tcp_flag::fin) != 0 && connection.rcvNxt == segEnd;
            auto const drained
              = endsHere ? typename decltype(ooo_)::Drained{} : ooo_.drain(host(), connection);
            // Held back still: by the drain, or by this segment with nothing drained since (what it held back may
            // have gone in with the run behind it). Asked before a FIN the drain handed on moves rcvNxt.
            bool const held = drained.heldBack || (heldBack && connection.rcvNxt == beforeDrain);
            heldBack        = drained.heldBack || heldBack;
            if(drained.fin) { takeFin(connection, now); }
            // Data parked behind a hole still: this segment filled part of a gap (RFC 5681 section 4.2, "the receiver
            // SHOULD send an immediate ACK when it receives a data segment that fills in all or part of a gap"), as
            // Linux's __tcp_ack_snd_check acknowledges at once while its out-of-order queue holds data. Delayed, the
            // peer in recovery learnt of its resend a delay later. Not where the link's ring is shared: there the
            // acknowledgement keeps the turn's rules (acknowledge), a deviation (Tcp.md). Measured in
            // test_sim_shared_ring (its checks, and --table over ten seeds): at once, the same timeouts, a longest
            // pause no longer (202 against 241 ms at three uploads), and a few more pure ACKs into the ring (32845
            // against 32821 at eight uploads).
            // Or carried the parked data itself, which the drain let go of (Linux: tcp_data_queue acknowledges now
            // once tcp_ofo_queue has emptied its out-of-order queue): the hole is closed as when the drain moves on.
            if(connection.rcvNxt != beforeDrain || drained.covered
               || (drained.parked && !sharesLinkRing))
            {
                connection.ackImmediately = true;
            }
            if(heldBack) {
                ++host().stats.tcpRxHeldBack;
                connection.ackImmediately = true;
            }
            if(!held || connection.rcvNxt != heldFrom) { connection.rxHeldBackTold.clear(); }
            connection.rxHeldBack = held;
        } else if(seqGt(segment.seq, connection.rcvNxt)) {
            // Ahead of what we need, and in the window (the first step refused what begins beyond it). Everything
            // after a lost segment looks like this, and dropping it means the sender has to send all of it
            // again once the hole is repaired - the single biggest avoidable
            // cost of a lossy link.
            // RFC 5681 section 3.2: out-of-order data must produce an
            // IMMEDIATE duplicate ACK, because that is the only signal driving
            // the peer's fast retransmit. Delaying it costs an RTO.
            connection.ackImmediately = true;
            ooo_.park(host(), connection, segment.seq, segment.data);
        } else {
            // Every octet lies behind RCV.NXT, and the segment ends at RCV.WUP or after it (acceptability: its
            // acknowledgement and its FIN are taken): its data is a duplicate, acknowledged now - the peer sent it
            // again because it had not seen our ACK.
            ++host().stats.tcpRxDuplicateSegments;
            connection.ackImmediately = true;
        }
        return true;   // ack new data, or dup-ack what was out of order or old
    }

    // Hand `fresh` to the receive queue and report how much it actually took.
    //
    // "Actually" is the whole point: advancing by what the queue SAID it could
    // take rather than by what it took would turn a queue that over-reports its
    // room into silent stream corruption, because the receiver would
    // acknowledge bytes it never stored.
    [[gnu::always_inline]] [[nodiscard]] std::size_t acceptInOrderData(Conn& connection,
                                                                       std::span<std::byte> fresh) {
        // Zero-copy path first: a segment big enough to be worth a packet slot
        // is kept in the frame it arrived in. Any doubt falls through to the
        // copy, so this can only be a win.
        std::size_t accepted = tryKeepSegment(connection, fresh);
        if(accepted == 0) {
            accepted = connection.queueReceived(fresh);
            if(accepted > 0) {
                if(connection.used) { ++host().stats.tcpRxSegmentsCopied; }
            }
            // The queue could describe nothing at all. Silent before, and the
            // fault it hides is a receiver that advertises a window it cannot
            // honour - see HybridRxQueue::free_space.
            else if(!fresh.empty())
            {
                ++host().stats.tcpRxNoChunk;
            }
        }
        if(accepted > 0) { ++host().stats.tcpSegmentsReceived; }
        // Took some, but less than the peer sent: the rest has to be
        // retransmitted, so it belongs in the numbers.
        if(accepted > 0 && accepted < fresh.size()) { ++host().stats.tcpRxShortAccept; }
        return accepted;
    }

    // ---- phase 3: the FIN ---------------------------------------------------

    // A FIN only counts once we are in order up to it: a FIN riding on a
    // segment that landed ahead of a hole is not the end of the stream yet.
    // Returns whether the peer is owed an acknowledgement.
    [[gnu::always_inline]] [[nodiscard]] bool processFin(Conn&      connection,
                                                         Seg&       segment,
                                                         time_point now) {
        if((segment.flags & tcp_flag::fin) == 0) { return false; }
        Seq const finSeq = segment.seq + static_cast<std::uint32_t>(segment.data.size());
        if(connection.peerClosed) {
            // The first FIN once more, behind RCV.NXT: the peer has not heard our acknowledgement of it. Taken for
            // its acknowledgement (acceptability: it ends at RCV.NXT) - in a simultaneous close the one of our FIN,
            // which ends CLOSING - and answered at once, as a segment table 6 refuses is (Linux's tcp_sequence
            // takes it from RCV.WUP on, BSD's tcp_do_segment trims it with TF_ACKNOW). Counted as the empty
            // segment outside the window the table makes it; with data the data phase counted the segment.
            if(seqLt(finSeq, connection.rcvNxt)) {
                if(segment.data.empty()) { ++host().stats.tcpRxEmptyOutOfWindow; }
                return true;
            }
            // The stream has ended: a FIN past the first ends nothing (RFC 9293 section 3.10.7.4: CLOSE-WAIT, CLOSING,
            // LAST-ACK and TIME-WAIT remain). Taken, it moved RCV.NXT over a sequence number the stream has not got.
            // Counted alone; with data the data phase counted the segment.
            if(segment.data.empty()) { ++host().stats.tcpRxAfterFin; }
            return false;
        }
        if(finSeq != connection.rcvNxt) {
            // Ahead of data still missing: not the end of the stream yet. Behind a parked block - the data of its
            // own segment, parked whole, or data parked before - it waits there and is taken when the drain delivers
            // the block's last octet (TcpOutOfOrder::keepFin, takeFin); with no block ending at it, it is not kept
            // and the peer sends it again.
            //
            // Either way it is a segment out of order, owed an immediate duplicate ACK (RFC 5681 section 3.2) - or,
            // beyond the window, the acknowledgement of a segment that is not acceptable (RFC 9293 section 3.10.7.4).
            // A FIN alone drew none: the data phase answers only data, and this phase only the FIN it takes. One per
            // segment, as for out-of-order data: acknowledge() sends it at once, and with data the two phases' ACK is
            // the same one.
            if(seqGt(finSeq, connection.rcvNxt)) {
                ++host().stats.tcpRxFinOutOfOrder;
                ooo_.keepFin(connection, finSeq);
                return true;
            }
            // Behind RCV.NXT, at RCV.WUP or after it (acceptability refused a FIN further back): where the
            // stream has data, it ends nothing - a FIN out of sequence, which BSD's tcp_do_segment drops with
            // TF_ACKNOW ("the FIN must be a duplicate or out of sequence") and Linux's tcp_data_queue acknowledges
            // at once as a retransmit. Answered at once too, and counted as the first FIN once more is (above).
            if(segment.data.empty()) { ++host().stats.tcpRxEmptyOutOfWindow; }
            return true;
        }
        takeFin(connection, now);
        return true;
    }

    // RCV.NXT over the FIN: the peer's stream has ended (RFC 9293 section 3.10.7.4, eighth step) - the FIN of
    // this segment, or of one that waited in the out-of-order table until the drain delivered the data before it;
    // the caller acknowledges it at once. What is still parked lies behind the end of the stream and is no data
    // of it: given up, as Linux's tcp_fin() purges its out-of-order queue, rather than held in blocks a SACK block
    // may have reported (those are never evicted) until the application closes.
    void takeFin(Conn&      connection,
                 time_point now) {
        // Drained, what is parked would go into the receive queue behind the FIN's sequence number, one octet out of
        // place, with RCV.NXT past the end: dropped, and what reaches the FIN's number or past it counted - asked
        // while RCV.NXT is the FIN's, so a block whose data came again in order before it is not.
        host().stats.tcpRxAfterFin += static_cast<std::uint32_t>(ooo_.release(connection));
        connection.rcvNxt += 1;
        connection.peerClosed = true;
        connection.finishReservations();
        advanceOnFin(connection, now);
    }

    void advanceOnFin(Conn&      connection,
                      time_point now) {
        switch(connection.state) {
        case TcpState::established: connection.state = TcpState::closeWait; break;
        case TcpState::finWait1:    connection.state = TcpState::closing; break;
        case TcpState::finWait2:
            connection.state            = TcpState::timeWait;
            connection.timeWaitDeadline = now + Traits::tcpTimeWait;
            stopRto(connection);
            break;
        default: break;
        }
    }

    void onFinAcked(Conn&      connection,
                    time_point now) {
        switch(connection.state) {
        case TcpState::finWait1:
            connection.state = TcpState::finWait2;
            // Arm a deadline. FIN_WAIT_2 had NO timer of any kind: the RTO is
            // stopped once everything is acknowledged, keepalive is gated on
            // Established/CloseWait, and maybeSendFin returns immediately
            // because the FIN is already sent. So a peer that ACKed our FIN
            // and then vanished - a crash, a radio drop, exactly what the
            // keepalive path exists for - held its slot, its arena blocks and
            // its out-of-order blocks until the device rebooted. Eight such
            // peers disable TCP entirely. Linux calls this tcp_fin_timeout and
            // defaults it to 60 seconds; the same field TIME_WAIT uses is free here.
            connection.timeWaitDeadline = now + Traits::tcpFinWait2;
            break;
        case TcpState::closing:
            connection.state            = TcpState::timeWait;
            connection.timeWaitDeadline = now + Traits::tcpTimeWait;
            break;
        case TcpState::lastAck:
            connection.closeReason = TcpCloseReason::peerFin;
            toClosed(connection);
            break;
        default: break;
        }
    }

    // ---- transmit helpers --------------------------------------------------

    // A shut peer window means nothing new goes out. Probing it is the persist
    // timer's job (retransmit -> resendOldest), which sends one byte from
    // sndUna WITHOUT advancing snd_nxt.
    //
    // That distinction is the whole bug: a probe sent from the send loop
    // advances snd_nxt, leaving a byte outstanding that the peer will never
    // acknowledge while its window is shut - and a short segment is then held
    // behind it, after the window reopens too, until the retransmission timer
    // sends the byte again. A slow reader is enough to trigger it.
    [[gnu::always_inline]] [[nodiscard]] bool holdForShutWindow(Conn&      connection,
                                                                time_point now) {
        if(connection.sndWnd != 0) { return false; }
        if(connection.tx.size() > 0 && !connection.rtoRunning) { armRtoFresh(connection, now); }
        return true;
    }

    // How many bytes may go out right now, given the two limits - which measure
    // different things. The peer's window bounds how far snd_nxt may run ahead
    // of sndUna: that is about the peer's buffer. The congestion window bounds
    // what may be in the network.
    //
    // Reports through `cwndLimited` whether it was the PATH that stopped us
    // while the peer still had room, because that is the interesting case and
    // the one the counter exists for.
    [[gnu::always_inline]] [[nodiscard]] static std::uint32_t usableWindow(Conn const&   connection,
                                                                           std::uint32_t inFlight,
                                                                           std::uint32_t occupied,
                                                                           std::uint32_t cwnd,
                                                                           std::uint16_t mss,
                                                                           bool& cwndLimited) {
        // Plain comparison: both are byte COUNTS, not sequence numbers. This
        // used seq_gt, a modular test, which happens to agree while windows
        // stay below 2^31 and would silently invert past it.
        std::uint32_t const peerRoom
          = connection.sndWnd > inFlight ? (connection.sndWnd - inFlight) : 0U;

        // The congestion window is granted in whole segments, the way Linux
        // counts it in packets. `cwnd` is kept in bytes and is rarely an exact
        // multiple of MSS, so its last fraction could only ever buy a partial
        // segment - which Nagle then rightly holds. Measured on TCP echo before
        // this rounding: the send path was stopped by that fraction 36 times
        // for every segment it shipped (tcp_cwnd_limited +42873 vs
        // tcp_segments_sent +1173 in 10 seconds), with the flight pinned at
        // exactly 2 MSS. Rounding the remainder up to one segment is at most
        // one MSS of extra flight, the same allowance packet counting gives
        // implicitly. In a SACK recovery too, against `pipe` (sackRecovery: RFC 6675 step (C) asks for a whole
        // segment's room there; held to it, a simulated transfer at 5 % loss took 8 to 14 % longer).
        std::uint32_t pathRoom = (cwnd > occupied) ? (cwnd - occupied) : 0U;
        if(pathRoom > 0 && pathRoom < mss) { pathRoom = mss; }

        cwndLimited = pathRoom == 0 && peerRoom > 0;
        return std::min(peerRoom, pathRoom);
    }

    // The override timeout of the sender's silly window avoidance: RFC 9293 section 3.8.6.2.1 wants 0.1 to 1.0 s.
    static constexpr std::chrono::milliseconds cutSegmentOverride{200};

    // Silly window avoidance of the sender (RFC 9293 section 3.8.6.2.1, MUST-38) for a segment that the peer's window
    // cuts short: below half a segment it waits for more window, for the override timeout at most. Sent at once, every
    // crumb of window drew a crumb of data, and its acknowledgement the next: a reader of single octets was sent segments
    // of a few octets for as long as it read. From half a segment on it goes, whatever is in flight: held, a peer with a
    // window of a few segments had less in flight than it offers.
    //
    // Less than half a segment is enough where there cannot be more: half of what is left of a window of one segment and
    // not two. Held there, the peer had one segment, and its delay timer acknowledged it: 35,040 octets a second out of
    // a window of 2048 instead of 1,024,000. And half the largest window of a peer that never offered a segment.
    //
    // The section recommends half of the largest window the peer has offered instead, "as an estimate" of its buffer, and
    // names what is wrong with it: the receiver may reduce its buffer at any time. A peer that offered 64 KiB in its
    // handshake and has 1000 octets then gets one segment in every override timeout. Half a segment asks for no estimate.
    [[NET_COLD]] bool windowCutHolds(Conn&         connection,
                                     std::size_t   seglen,
                                     std::uint16_t mss,
                                     time_point    now) {
        std::uint32_t const most
          = connection.sndWnd > mss ? connection.sndWnd - mss : connection.sndWndMax;
        if(2U * seglen < std::min<std::uint32_t>(mss, most)) {
            if(!connection.cutSegmentDueAt.set()) {
                connection.cutSegmentDueAt = now + cutSegmentOverride;
            }
            if(!connection.cutSegmentDueAt.reached(now)) {
                ++host().stats.tcpSndWndHeld;
                return true;
            }
        }
        // The time stays until the segment is away and the window full (sendData): refused by the link, it goes in the
        // next pass.
        return false;
    }

    // Is a segment of new data shorter than a full one held back? For one of two reasons, counted apart.
    //
    // The peer's window cut it short, and more is queued: windowCutHolds. It can only have been that window, for
    // usableWindow grants the congestion window in whole segments. Held behind data in flight without a timeout, a
    // window of less than two segments was acknowledged by the peer's delay timer alone; and beside a probe of a shut
    // window that the send loop counted as sent (see holdForShutWindow), a slow reader's transfer moved on with the
    // retransmission timer only.
    //
    // Or it is all that is queued: Nagle (RFC 896) holds it while unacknowledged data is in flight, so that it
    // coalesces into a full one or goes once the flight is acknowledged. Without this a bulk source emits a full
    // segment and a half-empty one, and each half-empty frame still pays a full MACRAW SEND_OK wait.
    [[gnu::always_inline]] [[nodiscard]] bool shortSegmentHolds(Conn&         connection,
                                                                std::size_t   seglen,
                                                                std::uint16_t mss,
                                                                std::size_t   unsent,
                                                                std::uint32_t inFlight,
                                                                time_point    now) {
        bool const full = seglen >= mss;
        // F-RTO's new data (RFC 5682 section 3.1, step 2b): held, step 3 waited for an acknowledgement that nothing
        // drew, and the repair for the next timeout. Linux's tcp_xmit_recovery sends it with TCP_NAGLE_OFF.
        if(!full && !forwardRtoProbes(connection) && unsent > seglen) {
            return windowCutHolds(connection, seglen, mss, now);
        }
        connection.cutSegmentDueAt.clear();
        if(full || inFlight == 0 || forwardRtoProbes(connection)) { return false; }
        if(connection.nodelay) { return false; }   // TCP_NODELAY
        // The application has closed: no more data will come to fill this segment, so holding it for the
        // acknowledgement of the one before only delays the end (and the FIN behind it).
        if(connection.closeRequested) { return false; }
        ++host().stats.tcpNagleHeld;
        return true;
    }

    [[NET_HOT]] void sendData(Conn&      connection,
                              time_point now) {
        if(holdForShutWindow(connection, now)) {
            connection.cutSegmentDueAt.clear();
            return;
        }
        if(connection.waitsForNeighbour && stillWaitsForNeighbour(connection)) { return; }
        [[maybe_unused]] Seq const nextBefore = connection.sndNxt;

        std::uint32_t inFlight = connection.sndNxt - connection.sndUna;
        // RFC 5681 section 4.1: a connection idle for longer than an RTO
        // restarts from the initial window. The cwnd it grew during the last
        // burst says nothing about the path now, and dumping all of it into
        // the first segment after a quiet minute is a line-rate burst on a
        // link with a 24-frame staging ring (also RFC 2861).
        if(inFlight == 0 && connection.tx.size() != 0 && connection.lastDataSent.set()
           && now - connection.lastDataSent.at() > connection.rto)
        {
            std::uint32_t const initial = Traits::tcpInitialCwndSegments * connection.mss;
            if(connection.cwnd > initial) {
                connection.cwnd = initial;
                ++host().stats.tcpCwndRestarts;
            }
        }
        std::uint32_t dataInFlight
          = std::min<std::uint32_t>(inFlight, static_cast<std::uint32_t>(connection.tx.size()));
        std::size_t unsent = connection.tx.size() - dataInFlight;

        std::uint32_t const cwnd = effectiveCwnd(connection);
        // During SACK recovery what occupies the path is `pipe` rather than the
        // raw flight: bytes the peer has already reported holding are not in
        // the network any more, and counting them would stall the repair.
        std::uint32_t occupied
          = sackActive(connection) && connection.fastRecovery ? inTheNetwork(connection) : inFlight;
        // Options come out of the payload budget, not out of the advertised
        // MSS (RFC 6691).
        std::uint16_t const mss = effectiveMss(connection);
        if(connection.rtoRecovery) {
            // What the timeout found in flight goes first; new data behind it, as far as the window that slow
            // start opened reaches.
            if(!forwardRtoProbes(connection) && !repairAfterTimeout(connection, now)) { return; }
            occupied = outSinceTimeout(connection);
        }

        while(unsent > 0) {
            bool                cwndLimited = false;
            std::uint32_t const usable
              = usableWindow(connection, inFlight, occupied, cwnd, mss, cwndLimited);
            if(usable == 0) {
                connection.cutSegmentDueAt.clear();
                if(cwndLimited) { ++host().stats.tcpCwndLimited; }
                break;
            }

            std::size_t const seglen
              = std::min({unsent, static_cast<std::size_t>(mss), static_cast<std::size_t>(usable)});
            if(shortSegmentHolds(connection, seglen, mss, unsent, inFlight, now)) { break; }
            // The link's staging ring keeps its last frames for what cannot wait (Traits::txStagingReserve): new data
            // waits here, unbuilt, as it would for a refusal - and counted as one.
            if(!host().roomForNewData()) {
                ++host().stats.tcpSendBackpressure;
                break;
            }

            // Backpressure: if the driver can't take the frame yet (staging
            // full, no packet) leave snd_nxt put and retry next service tick,
            // rather than advancing into a dropped segment and waiting for RTO.
            // Time this segment if no measurement is in flight (RFC 6298 asks
            // for one sample per round trip, no more).
            startRttTiming(connection, connection.sndNxt + static_cast<std::uint32_t>(seglen), now);
            // The payload is copied once, by emit(), straight out of the send
            // ring into its final position in the frame.
            Dispatch const fate = emit(connection,
                                       tcp_flag::ack | tcp_flag::psh,
                                       connection.sndNxt,
                                       {},
                                       now,
                                       RingSource{dataInFlight, seglen, true});
            if(!handedOn(fate)) {
                ++host().stats.tcpSendBackpressure;
                break;
            }

            ++host().stats.tcpSegmentsSent;
            connection.sndNxt += static_cast<std::uint32_t>(seglen);
            if constexpr(Traits::tcpProportionalRate) {
                if(connection.fastRecovery) {
                    connection.recovery.out += static_cast<std::uint32_t>(seglen);
                }
            }
            if(!connection.rtoRunning) { armRtoFresh(connection, now); }
            dataInFlight += static_cast<std::uint32_t>(seglen);
            inFlight += static_cast<std::uint32_t>(seglen);
            occupied += static_cast<std::uint32_t>(seglen);
            unsent -= seglen;
            // Parked behind the next hop's resolution (Dispatch; emit notes it): sent, as far as this connection
            // goes - its timer covers it - and the rest waits until the next hop is known (stillWaitsForNeighbour).
            // Every segment more would wait beside it, and a full parking area drops the frame that has waited
            // longest (NeighborCache::freeSlot): the first of the flight.
            if(fate == Dispatch::parked) { break; }
        }
        if constexpr(Traits::tcpForwardRto) {
            if(forwardRtoProbes(connection)) { forwardRtoUnlessSent(connection, now); }
        }
        if constexpr(Traits::tcpLossProbe) {
            // RFC 8985 section 7.2: "after transmitting new data".
            if(connection.sndNxt != nextBefore) { scheduleLossProbe(connection, now); }
        }
    }

    // A segment of ours waits behind the next hop's resolution (emit: Dispatch::parked). A SYN or SYN-ACK leaves with
    // the timestamp it was built with, and its round trip holds the wait: the handshake gives no RTT sample
    // (sampleHandshake). And one the timer covers - SYN, data, FIN - holds back new data and its own repetition until
    // it left (sendData, retransmit).
    [[NET_COLD]] static void noteParked(Conn&        connection,
                                        std::uint8_t flags,
                                        std::size_t  payload) {
        bool const syn = (flags & tcp_flag::syn) != 0;
        if(syn) { connection.handshakeParked = true; }
        if(syn || payload != 0 || (flags & tcp_flag::fin) != 0) {
            connection.waitsForNeighbour = true;
        }
    }

    // New data parked behind the next hop's resolution (sendData): does a frame still wait there? Until none does
    // - the answer came and let it go, or the cache gave it up (its timer sends it again) - new data stays here:
    // one segment more a pass filled the parking area and pushed the first of the flight out.
    [[NET_COLD]] bool stillWaitsForNeighbour(Conn& connection) {
        connection.waitsForNeighbour = l3().waitsForNeighbour(connection.remoteIp);
        return connection.waitsForNeighbour;
    }

    // Claim, or re-claim, what this connection is guaranteed from the arena.
    //
    // Both halves of the guarantee could be missed exactly once and never
    // revisited: a connection that established while the reserving cap was
    // full was given a reservation of zero, and one that established while the
    // slab itself was empty was given a reservation it could not take. Either
    // way it then held nothing, could not queue a byte, and stayed that way
    // long after the arena had drained - the device accepting a download and
    // sourcing nothing. Asking again each pass costs a comparison; mayReserve()
    // is the only walk here and it runs only for a connection still without a
    // reservation.
    //
    // With every place taken, one without a reservation takes the place of a connection whose peer has stopped
    // delivering (yieldPlace). Not one with both directions ended, its FIN waiting behind octets it could not send
    // yet: no ring of it can hold a reservation (TcpConnection::reserveBuffers), and asking, it took a place for
    // nothing in every pass (test_tcp_reserving).
    void restoreReservation([[maybe_unused]] Conn&      connection,
                            [[maybe_unused]] time_point now) {
        if constexpr(Traits::tcpSharedArena) {
            if(connection.reservationInHand()) { return; }
            if(!connection.sendsMore() && !connection.receivesMore()) { return; }
            if(connection.portClass == PortClass::service) {
                if(connection.holdsPair()) {
                    connection.topUpBuffers();
                } else if(arena_.kept() != 0) {   // none: one of them holds the pair
                    takePair(connection);
                }
                return;
            }
            if(!connection.holdsReservation()) {
                if(mayReserve() || yieldPlace(connection, now)) { connection.reserveBuffers(true); }
                return;
            }
            connection.topUpBuffers();
        }
    }

    // The pair the arena keeps for the service class goes to one of its connections at a time, a peer's: an open of
    // the application's own is no way in.
    void takePair([[maybe_unused]] Conn& connection) {
        if constexpr(Traits::tcpArenaPromised != 0) {
            if(connection.portClass == PortClass::service && connection.isServer
               && (connection.sendsMore() || connection.receivesMore())
               && std::ranges::none_of(conns, &Conn::holdsPair))
            {
                connection.reservePair();
            }
        }
    }

    // Every place among the reserving connections is taken and `wanting` has none: a connection whose peer has
    // stopped delivering (peerStopped) gives its reservation back (TcpConnection::idleReservations), and `wanting`
    // takes its place and, in the same pass, the blocks it gave back. Kept, four uploads whose sender had stopped
    // held four of the six places of an arena reserving 2 blocks a ring for 6 connections for as long as they stayed
    // open, and two of the uploads opened next got no reservation at all (test_sim_arena_close). Only on demand:
    // a reservation given back with nobody to take it went to the rings of connections whose application reads
    // nothing - they grow down to the floor - and the connection, sending again, found the arena at its floor and
    // four of six such woke to move nothing for 10 s beside two that took the floor (test_sim_arena_close).
    // Not without a floor (arenaFloorBlocks 0): there the reservation is all that lets a connection move its next
    // octet once another has queued into every other block (test_tcp_reserving).
    [[NET_COLD]] bool yieldPlace(Conn const& wanting,
                                 time_point  now) {
        if constexpr(Traits::tcpArenaFloor == 0) {
            return false;
        } else {
            // Not for a stopped one: two of them would trade the place every pass.
            if(peerStopped(wanting, now)) { return false; }
            for(auto& connection : conns) {
                if(&connection == &wanting || !connection.holdsReservation()
                   || !peerStopped(connection, now))
                {
                    continue;
                }
                connection.idleReservations();
                return true;
            }
            return false;
        }
    }

    // A connection whose peer has stopped delivering: nothing heard from it for a retransmission timeout (RFC 6298,
    // the connection's RTO), nothing of ours unacknowledged or queued, nothing unread - it has no octet to move.
    // Linux keeps no memory for an idle socket (include/net/sock.h, sk_mem_uncharge -> sk_mem_reclaim), but under
    // pressure guarantees every socket tcp_rmem[0] whether idle or not (net/core/sock.c, __sk_mem_raise_allocated):
    // here the place goes only to a connection that needs one (yieldPlace). What the stopped one then receives or
    // queues first takes an empty ring's first block from the floor (ArenaRing, starvationFloor), as a service
    // connection's does, and it reserves again once a place is free.
    [[nodiscard]] static bool peerStopped(Conn const& connection,
                                          time_point  now) {
        return connection.rx.empty() && connection.tx.empty()
            && now - connection.lastHeard >= connection.rto;
    }

    // The FIN leaves as soon as everything before it has been SENT (RFC 9293 section 3.10.4: "until all
    // preceding SENDs have been segmentized") - not acknowledged. It used to wait for the acknowledgement: a peer
    // with nothing to send back delays that (Linux: up to 200 ms), the retransmission timer then sent the last
    // segment again, and only the answer to that let the FIN go - every close with data in flight 200 ms late,
    // with one needless retransmission. Behind the last data, the FIN draws the acknowledgement of both at once.
    //
    // Data and the FIN are then outstanding together. The timer resends the oldest of them (resendOldest: data
    // while the ring holds any, then the FIN); an acknowledgement covers the FIN when it reaches finSeq + 1.
    void maybeSendFin(Conn&      connection,
                      time_point now) {
        if(!connection.closeRequested) { return; }
        bool const first = !connection.finSent;
        if(first) {
            if(connection.state != TcpState::established && connection.state != TcpState::closeWait)
            {
                return;
            }
        } else {
            // Out already, and counted in SND.NXT: done. Not counted any more after SND.NXT was taken back (a
            // path-MTU report rewinds it to SND.UNA): then it goes again, behind the data that goes again.
            if(connection.sndNxt != connection.finSeq
               || (connection.state != TcpState::finWait1 && connection.state != TcpState::closing
                   && connection.state != TcpState::lastAck))
            {
                return;
            }
        }
        // Everything queued has been sent: what is in flight is all the ring holds.
        if(static_cast<std::size_t>(connection.sndNxt - connection.sndUna) != connection.tx.size())
        {
            return;
        }

        emit(connection, tcp_flag::fin | tcp_flag::ack, connection.sndNxt, {}, now);
        connection.finSeq = connection.sndNxt;
        connection.sndNxt += 1;
        connection.finSent = true;
        // The timer already runs for data in flight, and is theirs: restarting it would put their
        // retransmission off.
        if(!connection.rtoRunning) { armRtoFresh(connection, now); }
        if(first) {
            connection.state = (connection.state == TcpState::established) ? TcpState::finWait1
                                                                           : TcpState::lastAck;
        }
    }

    // Our SYN, or the FIN behind the last data, found the staging ring full (stillOwed) - the first copy or one the
    // timer sent - and goes with the first room, as the SYN-ACK does (retransmitHalfOpen). That copy never was on the
    // wire: nothing says that the path lost it, so sending it counts no try and doubles nothing, and the timer, and a
    // first copy's round trip, start as it leaves. (A ring full until the timer runs out: that try counts.) Left to the
    // timer, a ring that was full for a millisecond cost a SYN a second and a FIN its timeout, doubled. (Linux,
    // tcp_retransmit_timer, v6.12: "Retransmission failed because of local congestion, Let senders fight for local
    // resources conservatively" - TCP_RESOURCE_PROBE_INTERVAL, no backing off.)
    //
    // Data refused is not among it: sendData and repairAfterTimeout ask again every pass. The latter for a FIN it
    // repairs too, the one out when the timer ran out (below `recover`) - sent here as well, that went twice; one made
    // since is not the repair's, and left to it waited for the timer, nor is one the repair has sent already
    // (`repairNext` behind it) and the ring then refused the timer. And maybeSendFin for one behind data that goes
    // again (SND.NXT taken back by a path-MTU report): here it would leave ahead of that. True when it was sent.
    [[NET_COLD]] bool sendOwedControl(Conn&      connection,
                                      time_point now) {
        // Our SYN, the first copy or one the timer sends, towards a next hop whose hardware address is not known yet:
        // it does not wait in the neighbour cache, as other segments do. A cache with every place taken lets the
        // frame go that has waited longest - of six connections opened at once to one host two, or any beside a
        // source of datagrams - and that SYN's second try came a second later. It stays owed here instead, the
        // address asked for since its timer was set, and is built when the answer is there, with the time stamp and
        // the round trip of then.
        if(connection.state == TcpState::synSent
           && !l3().neighbourKnown(connection.remoteIp,
                                   std::chrono::duration_cast<std::chrono::milliseconds>(
                                     now - (connection.rtoDeadline - connection.rto)),
                                   now))
        {
            connection.controlOwed = true;
            return false;
        }
        connection.controlOwed = false;   // refused once more: owed once more
        bool const opening
          = connection.state == TcpState::synSent || connection.state == TcpState::synReceived;
        bool const closing
          = connection.finSent && connection.sndNxt == connection.finSeq + 1U
         && seqLeq(connection.sndUna, connection.finSeq)
         && !(connection.rtoRecovery && seqGt(connection.recover, connection.finSeq)
              && seqLeq(connection.repairNext, connection.finSeq));
        if(!opening && !closing) { return false; }
        std::uint8_t const flags = connection.state == TcpState::synSent ? tcp_flag::syn
                                 : opening
                                   ? static_cast<std::uint8_t>(tcp_flag::syn | tcp_flag::ack)
                                   : static_cast<std::uint8_t>(tcp_flag::fin | tcp_flag::ack);
        if(!handedOn(
             emit(connection, flags, opening ? connection.iss : connection.finSeq, {}, now)))
        {
            return false;
        }
        if(connection.rttTiming && opening) { connection.rttSentAt = now; }
        // With data in flight before the FIN the timer is the data's.
        if(connection.tx.size() == 0) {
            connection.rtoDeadline = now + connection.rto;
            connection.rtoRunning  = true;
        }
        return true;
    }

    // Resend the oldest unacknowledged segment without touching the retries
    // counter or backing the RTO off: this is a recovery from a single lost
    // segment inferred from duplicate ACKs, not evidence that the path has
    // failed. The retransmission timer is restarted so that if this copy is
    // lost too, the normal timeout path still fires.
    void fastRetransmit(Conn&      connection,
                        time_point now) {
        // Karn's algorithm: a retransmitted segment can no longer produce a
        // usable round-trip sample, because an ACK for it is ambiguous.
        connection.rttTiming = false;
        resendOldest(connection, now);
        connection.rtoDeadline = now + connection.rto;
        connection.rtoRunning  = true;
    }

    // Put the oldest unacknowledged thing back on the wire: the SYN, the
    // first unacked data segment, the FIN, or a bare ACK. Shared by the
    // timeout path and by fast retransmit, which differ only in how they
    // treat the timer and the retry counter.
    void resendOldest(Conn&      connection,
                      time_point now) {
        switch(connection.state) {
        case TcpState::synSent:
            // Owed for the whole of the try before, and not for want of room: nobody answered for the address.
            if(connection.controlOwed && !host().stagingFull()) {
                ++host().stats.neighborResolutionFailed;
            }
            (void)sendOwedControl(connection, now);
            break;
        case TcpState::synReceived:
            emit(connection, tcp_flag::syn | tcp_flag::ack, connection.iss, {}, now);
            break;
        default:
            if(connection.tx.size() > 0) {
                // A retransmission has to FIT IN THE RECEIVER'S WINDOW. Resending
                // a full segment to a peer that has advertised room for less is
                // not a retransmission, it is a packet the peer must discard as
                // out of window - so nothing is acknowledged, the timer fires
                // again, and the same oversized segment goes out forever. A
                // slow reader deadlocks the transfer permanently.
                //
                // When the window is shut entirely, one byte still goes: that
                // is the zero-window probe, and it is what eventually pulls a
                // window update out of a peer whose earlier one was lost. The
                // retransmission timer is the persist timer here.
                std::uint32_t const win = (connection.sndWnd == 0) ? 1U : connection.sndWnd;
                std::size_t const   seglen
                  = std::min<std::size_t>({connection.tx.size(),
                                           static_cast<std::size_t>(effectiveMss(connection)),
                                           static_cast<std::size_t>(win)});
                if(handedOn(emit(connection,
                                 tcp_flag::ack | tcp_flag::psh,
                                 connection.sndUna,
                                 {},
                                 now,
                                 RingSource{0, seglen, true})))
                {
                    ++host().stats.tcpSegmentsSent;   // "retransmits included"
                    noteResent(connection, connection.sndUna, seglen, /*ofRecovery=*/false);
                    if(connection.rtoRecovery) {
                        connection.repairNext
                          = connection.sndUna + static_cast<std::uint32_t>(seglen);
                    }
                } else {
                    connection.repairOwed = connection.fastRecovery;
                }
                // That is sent now, whatever SND.NXT says. A zero-window probe goes out with SND.NXT at
                // SND.UNA - nothing new may be sent, so nothing was - and it carries an octet of NEW data
                // (RFC 9293 section 3.8.6.1). A peer whose window had in fact opened takes that octet and
                // acknowledges it; judged against SND.NXT alone that is "an ACK for something not yet sent":
                // challenged and dropped, window and all, so the connection never learned that the window was
                // open and probed until the user timeout reset it. snd_max is what an ACK is judged against
                // (highestSent), and applyAdvancingAck moves SND.NXT up behind an acknowledgement above it.
                if(seqGt(connection.sndUna + static_cast<std::uint32_t>(seglen), connection.sndMax))
                {
                    connection.sndMax = connection.sndUna + static_cast<std::uint32_t>(seglen);
                }
            } else if(connection.finSent && seqLt(connection.sndUna, connection.finSeq + 1)) {
                // As the data above: what goes here the repair does not send once more with the next pass. (The timeout
                // before had found data in front of the FIN, and the ring no room for the FIN until this one.)
                if(handedOn(
                     emit(connection, tcp_flag::fin | tcp_flag::ack, connection.finSeq, {}, now))
                   && connection.rtoRecovery)
                {
                    connection.repairNext = connection.finSeq + 1U;
                }
            } else {
                sendAck(connection, now);   // keepalive-ish
            }
            break;
        }
    }

    // ---- the tail loss probe (RFC 8985 section 7) --------------------------------------------------------------
    //
    // A flight whose LAST segments are lost draws no duplicate acknowledgement - nothing arrives behind the hole
    // to make the peer send one - and waits for the retransmission timer: tcpRtoMin at least, a hundred round
    // trips of a wired link. With a small window that is every loss, because two or three segments in flight
    // never draw three duplicates. The probe sends the last segment again after about two round trips. What
    // comes back completes the flight, or reports what is missing by SACK.
    //
    // Three places: scheduleLossProbe when new data leaves or an acknowledgement advances (7.2), sendLossProbe
    // when its time comes (7.3), lossProbeAcked for what the answer says (7.4). One part of RFC 8985's RACK is
    // here because the probe is of little use without it (7.4.1): a segment that is SACKed after data sent
    // before it shows that data lost at once, by the time that has passed - no three duplicates are waited
    // for. The rest of RACK (a send time for every segment, the reordering window) is not implemented.

    // Section 7.2: when the next probe is due - or that none is.
    [[NET_WARM]]
    void scheduleLossProbe([[maybe_unused]] Conn&      connection,
                           [[maybe_unused]] time_point now) {
        if constexpr(Traits::tcpLossProbe) {
            connection.probe.at.clear();
            if(!mayProbeForLoss(connection) || !connection.rtoRunning) { return; }
            std::chrono::milliseconds timeout{1000};   // "when there is no SRTT estimate available"
            if(connection.rtt.valid()) {
                timeout = std::max<std::chrono::milliseconds>(2 * connection.rtt.smoothed(),
                                                              Traits::tcpLossProbeMin);
                // Less than two full segments in flight: the peer may be holding its acknowledgement back - it
                // owes one at once only "for at least every second full-sized segment" (RFC 9293 section
                // 3.8.6.3). RFC 8985 says "one segment"; a segment and a half is delayed just the same.
                if(Congestion::flightSize(connection) < 2U * effectiveMss(connection)) {
                    timeout += Traits::tcpLossProbeAckDelay;
                }
            }
            // "if the time at which an RTO would fire ... is sooner than the computed time for the PTO, then
            // the sender schedules a TLP to be sent at that RTO time."
            connection.probe.at = std::min(now + timeout, connection.rtoDeadline);
        }
    }

    // "unless it is already in fast recovery, RTO recovery, or segments have been SACKed" - those have their
    // own mechanisms - and only with SACK at all (section 4). A shut window is the persist timer's; with
    // nothing in flight there is nothing to probe for.
    [[nodiscard]] bool mayProbeForLoss([[maybe_unused]] Conn const& connection) const {
        if constexpr(!Traits::tcpLossProbe) {
            return false;
        } else {
            return sackActive(connection) && !connection.fastRecovery && !connection.rtoRecovery
                && connection.retries == 0 && connection.sack.count == 0 && connection.sndWnd != 0
                && connection.sndNxt != connection.sndUna;
        }
    }

    // Section 7.3: the probe timeout has come. True when a probe went out - the retransmission timer then runs
    // afresh from now ("MUST re-arm the RTO timer, not the PTO timer"), so that it stays the last resort.
    // False: none was sent, and the retransmission timer stands as it was.
    bool sendLossProbe([[maybe_unused]] Conn&      connection,
                       [[maybe_unused]] time_point now) {
        if constexpr(!Traits::tcpLossProbe) {
            return false;
        } else {
            connection.probe.at.clear();
            // "no other previous loss probe still in flight", and "an RTT measurement since the last loss probe
            // transmission or the start of the connection".
            if(connection.probe.out || !connection.probe.rttSince || !mayProbeForLoss(connection)) {
                return false;
            }
            // "retransmit the highest-sequence segment sent so far": the last segment's worth of the data in
            // flight - or the FIN, when that is all there is. (A new segment, where one waits, would do as well
            // and "SHOULD" be preferred; this sends what it has sent before, which needs no room in the
            // peer's window.)
            std::size_t const data
              = std::min<std::size_t>(Congestion::flightSize(connection), connection.tx.size());
            bool sent = false;
            if(data != 0) {
                std::size_t const seglen
                  = std::min<std::size_t>(data, static_cast<std::size_t>(effectiveMss(connection)));
                std::size_t const offset = data - seglen;
                sent = handedOn(emit(connection,
                                     tcp_flag::ack | tcp_flag::psh,
                                     connection.sndUna + static_cast<std::uint32_t>(offset),
                                     {},
                                     now,
                                     RingSource{offset, seglen, true}));
                if(sent) {
                    ++host().stats.tcpSegmentsSent;
                    noteResent(connection,
                               connection.sndUna + static_cast<std::uint32_t>(offset),
                               seglen,
                               /*ofRecovery=*/false);
                }
            } else if(connection.finSent) {
                sent = handedOn(
                  emit(connection, tcp_flag::fin | tcp_flag::ack, connection.finSeq, {}, now));
            }
            if(!sent) { return false; }
            ++host().stats.tcpLossProbes;
            connection.probe.out            = true;
            connection.probe.end            = connection.sndNxt;
            connection.probe.retransmission = true;
            connection.probe.rttSince       = false;
            connection.rttTiming            = false;   // Karn: no sample across a retransmission
            armRtoFresh(connection, now);
            return true;
        }
    }

    // Section 7.4: what an acknowledgement says of a probe that is out. `repeats`: it repeats the last one.
    void lossProbeAcked([[maybe_unused]] Conn&      connection,
                        [[maybe_unused]] Seg const& segment,
                        [[maybe_unused]] bool       repeats,
                        [[maybe_unused]] time_point now) {
        if constexpr(Traits::tcpLossProbe) {
            auto& probe = connection.probe;
            if(!probe.out) { return; }
            if(seqGeq(segment.ack, probe.end)) {
                // Section 7.4.2, TLP_process_ack. A DSACK (RFC 2883: a first block that lies below the
                // acknowledgement number) of the probe's last octets: both the segment and its probe arrived.
                bool const reportedTwice = segment.sackN != 0
                                        && seqLeq(segment.sack[0].right, segment.ack)
                                        && segment.sack[0].right == probe.end;
                bool const bothArrived   = !probe.retransmission || reportedTwice;
                // Later data is acknowledged and nobody said that both arrived: the segment or its probe was
                // lost, and the probe repaired it.
                bool const repaired = !bothArrived && seqGt(segment.ack, probe.end);
                // A duplicate ACK without a SACK option says "both arrived" as well.
                bool const plainDuplicate = repeats && segment.sackN == 0;
                if(bothArrived || repaired || plainDuplicate) { probe.out = false; }
                if(repaired) {
                    ++host().stats.tcpLossProbeRepairs;
                    // For the window that is a loss like any other ("congestion control response equivalent to
                    // a fast recovery").
                    connection.ssthresh
                      = std::max<std::uint32_t>(connection.cwnd / 2, 2U * connection.mss);
                    connection.cwnd = connection.ssthresh;
                }
                return;
            }
            // Section 7.4.1. The probe's octets are SACKed and older data is not acknowledged. That data was
            // sent a probe timeout and a round trip before what has now arrived: lost. RACK would mark it so
            // by its send time; here the one case a probe produces is taken directly - recovery begins now,
            // not after three duplicates that a short flight never draws.
            if(connection.fastRecovery || connection.rtoRecovery || !sackActive(connection)) {
                return;
            }
            for(std::size_t index = 0; index < connection.sack.count; ++index) {
                auto const& block = connection.sack.blocks[index];
                if(block.right == probe.end && seqGt(block.left, connection.sndUna)) {
                    ++host().stats.tcpLossProbeRecoveries;
                    ++host().stats.tcpFastRetransmits;
                    beginEpisode(connection, /*byTime=*/true);
                    enterLoss(connection);
                    connection.recover      = connection.sndNxt;
                    connection.fastRecovery = true;
                    probe.close();
                    enterSackRecovery(connection, now);
                    return;
                }
            }
        }
    }

    // ---- loss detection by time (RFC 8985 section 6) ----------------------------------------------------------
    //
    // RACK: "a segment is lost if another segment that was sent later has been delivered and the reordering
    // window has passed". The RFC keeps a send time for every segment. This engine keeps a byte ring and no
    // segments, and takes the part that needs none: of data sent ONCE, what has the lower sequence number was
    // sent earlier. So everything below what the peer reports holding (a SACK block) was sent before what it
    // holds, and a reordering window after that report arrived it has had its time - the report itself came a
    // round trip after the later segment left, which is the RFC's RACK.rtt. One timer for the lowest hole
    // (reorderAt), no table. A RETRANSMISSION that was lost is detectLostRetransmission's, below, for the one
    // hole that matters most.
    //
    // What it is for: a flight of two or three segments never draws three duplicate acknowledgements, so a loss
    // in its middle cost a retransmission timeout - and the other way round, three duplicates on a path that
    // reorders are no loss, and each of them halved the window.

    // "If some reordering has been observed, then RACK does not trigger fast recovery based on DupThresh."
    [[nodiscard]] bool reorderingDefers([[maybe_unused]] Conn const& connection) const {
        if constexpr(!Traits::tcpLossProbe) {
            return false;
        } else {
            return sackActive(connection) && connection.probe.reorderingSeen;
        }
    }

    // Step 4, RACK_update_reo_wnd: how long a hole is given.
    [[nodiscard]] std::chrono::milliseconds
    reorderingWindow([[maybe_unused]] Conn const& connection) const {
        if constexpr(!Traits::tcpLossProbe) {
            return std::chrono::milliseconds{0};
        } else {
            auto const& rack = connection.probe;
            // "when no reordering has been observed ... the sender can enter fast recovery ... when the number of
            // SACKed segments matches or exceeds DupThresh": no wait at all then.
            if(!rack.reorderingSeen
               && Sack::sackedBytes(connection)
                    >= Traits::tcpDupAckThreshold
                         * static_cast<std::uint32_t>(effectiveMss(connection)))
            {
                return std::chrono::milliseconds{0};
            }
            if(!connection.rtt.valid()) { return std::chrono::milliseconds{0}; }
            // "RACK.reo_wnd_mult * RACK.min_RTT / 4", at most SRTT. The smoothed round trip stands in for the
            // minimum: it is what the connection keeps, and it errs on the side of waiting.
            std::chrono::milliseconds const roundTrip = connection.rtt.smoothed();
            auto                            window
              = std::min<std::chrono::milliseconds>(rack.reorderMultiplier * roundTrip / 4,
                                                    roundTrip);
            // The estimate is in milliseconds: a quarter of a short round trip is nothing. Where reordering was
            // seen or the window was widened, it is at least one.
            if(rack.reorderingSeen || rack.reorderMultiplier > 1) {
                window = std::max(window, std::chrono::milliseconds{1});
            }
            return window;
        }
    }

    // Step 4, the adaptation: "Receiving an ACK with a DSACK option indicates a possible spurious
    // retransmission, suggesting that RACK.reo_wnd may be too small." Once a round trip.
    void adaptReorderingWindow([[maybe_unused]] Conn&      connection,
                               [[maybe_unused]] Seg const& segment) {
        if constexpr(Traits::tcpLossProbe) {
            auto& rack = connection.probe;
            if(rack.dsackRoundOpen && seqGeq(connection.sndUna, rack.dsackRound)) {
                rack.dsackRoundOpen = false;
            }
            // RFC 2883 section 4: a first block that lies below the acknowledgement number reports a segment
            // that arrived twice.
            bool const reportedTwice
              = segment.sackN != 0 && seqLeq(segment.sack[0].right, segment.ack);
            if(!rack.dsackRoundOpen && reportedTwice) {
                rack.dsackRoundOpen = true;
                rack.dsackRound     = connection.sndNxt;
                if(rack.reorderMultiplier < 255) { ++rack.reorderMultiplier; }
                rack.reorderPersist = 16;
            }
        }
    }

    // Steps 3 and 5: is there data below what the peer holds - and has it had its time? Whether a segment left for it.
    bool detectLossByTime([[maybe_unused]] Conn&      connection,
                          [[maybe_unused]] time_point now) {
        if constexpr(Traits::tcpLossProbe) {
            auto& rack = connection.probe;
            if(connection.rtoRecovery) {
                // After a timeout the moment the flight's most recent sending is old enough to be taken as lost
                // (markLostOnTimeout): it has come, and the repair goes on (repairAfterTimeout).
                if(rack.reorderAt.reached(now)) { rack.reorderAt.clear(); }
                return false;
            }
            if(!sackActive(connection) || connection.fastRecovery || connection.retries != 0) {
                rack.reorderAt.clear();   // recovery has it, or nothing reports
                return false;
            }
            // The scoreboard is ordered and clipped to SND.UNA: its first block is the lowest the peer holds.
            bool const hole = connection.sack.count != 0
                           && seqGt(connection.sack.blocks[0].left, connection.sndUna);
            if(!hole) {
                // Step 3. A hole that stood is gone, and nothing of it was sent again: what was missing was
                // only late. "The sender sets RACK.reordering_seen to TRUE".
                if(rack.reorderAt.set()) {
                    rack.reorderingSeen = true;
                    rack.reorderAt.clear();
                }
                return false;
            }
            // From the first report on; a later one can only bring the moment forward (three segments SACKed:
            // no wait is left).
            auto const at = now + reorderingWindow(connection);
            if(!rack.reorderAt.set() || at < rack.reorderAt.at()) { rack.reorderAt = at; }
            if(!rack.reorderAt.reached(now)) { return false; }
            ++host().stats.tcpRackRecoveries;
            ++host().stats.tcpFastRetransmits;
            beginEpisode(connection, /*byTime=*/true);
            enterLoss(connection);
            connection.recover      = connection.sndNxt;
            connection.fastRecovery = true;
            rack.close();
            enterSackRecovery(connection, now);
            return seqGt(connection.sack.retxPtr, connection.sndUna);
        } else {
            return false;
        }
    }

    // Steps 2 and 5 for what has no block above it. A partial acknowledgement says that the repair of the hole at
    // SND.UNA has arrived, and a segment is lost "if another segment that was sent later has been delivered": all that
    // was in flight when the recovery began (up to `recover`) left before any repair. A burst took it with the hole, or
    // a receiver without memory dropped it for being out of order. RFC 6675 counts it as in the network until enough is
    // reported above it - never, for a tail: `pipe` stood above the halved window, and the timer ran out. No reordering
    // window: "is set to 0 [...] during fast recovery" where no reordering was seen, and where it was, step 2's bound
    // is the whole round trip. That bound (as detectLostRetransmission's): an acknowledgement sooner than half a round
    // trip after the last repair answers a late original. New data of the recovery left behind the first repair and
    // stays in the network.
    static void noteRepairArrived([[maybe_unused]] Conn&      connection,
                                  [[maybe_unused]] time_point now) {
        if constexpr(Traits::tcpLossProbe) {
            auto& rack = connection.probe;
            if(!rack.holeSentAt.set()) { return; }
            std::chrono::milliseconds roundTrip{0};
            if(connection.rtt.valid()) { roundTrip = connection.rtt.smoothed(); }
            if(now - rack.holeSentAt.at() >= (rack.reorderingSeen ? roundTrip : roundTrip / 2)) {
                rack.overtaken = true;
            }
        }
    }

    // Figure 1 of RFC 8985, events 5c-7b: "the retransmission of P1 is lost again. However, the delivery of
    // the retransmission of P2 allows RACK to infer that the retransmission of P1 was likely lost; hence, P1
    // should be retransmitted." RFC 6675 alone sends a hole once in a recovery and leaves the rest to the
    // retransmission timer.
    //
    // Without a send time for every segment this is known of ONE hole, the one at SND.UNA - which is the one
    // that holds the acknowledgement back. RACK's proof (step 2) is the delivery of a segment sent AFTER the
    // retransmission, and of the data above that hole only two kinds of octets are known to have left after it:
    //
    //   - data above SND.MAX as it stood when that hole was sent again (sentAfter): it was sent for the first
    //     time after its repair. A report of it is unambiguous: the reordering window is all it waits for. (Not
    //     SND.MAX at the LAST repair of any hole: new data that leaves between the first hole's repair and a
    //     later one's is as good a proof, and when both repairs are lost it is the only one there is.)
    //   - the holes sent again after it - holes are sent again in rising order, so those from the end of its
    //     own retransmission up to retxPtr (laterHoles), less what the peer already held when they left
    //     (laterHolesOut counts what it did not). A report of one is the retransmission or a late ORIGINAL
    //     (step 2: "if rtt < RACK.min_RTT ... skip"); the guard is a round trip's lower bound since the last
    //     retransmission of this recovery - half the smoothed one, the whole of it once reordering was seen on
    //     the path. A report sooner than that is taken for the original, and not counted later either.
    //
    // Not proof: the rest of the ORIGINAL flight above the hole. It left before the retransmission, and its
    // reports keep coming for up to a round trip after it (the acknowledgement clock spread that flight over
    // the round trip before). Counting every octet the scoreboard gained, as this did, sent the hole a third
    // time while its retransmission was on its way - on every report at a round trip under a millisecond, where
    // half of it is nothing - and halved the window again each time.
    //
    // A partial acknowledgement makes another hole the first one, and ends a verdict that waits for the
    // reordering window: it was about the old first hole, whose retransmission has arrived. The new first hole
    // was sent again at or before the last repair, so `sentAfter` becomes SND.MAX as it stood then
    // (lastSentAfter) - what left between the two repairs proves nothing about the later one; of the later
    // holes only those above it still count, and what the peer holds of them now is the new base. A later hole
    // delivered before the partial acknowledgement may lie below the new first one - sent again BEFORE it - and
    // proves nothing about it.
    //
    // "The loss of a retransmission must be taken as two indications of congestion" (the RFC, of RFC 5681):
    // the window is halved again - from where it is, FlightSize has not changed since the first time.
    //
    // What it does not see: a second loss of a hole further up (it shows once that hole is the first one), and
    // any of it where nothing is sent after the retransmission - a window of two or three segments. Those are
    // the timer's, as before.
    //
    // Whether the hole left again.
    bool detectLostRetransmission([[maybe_unused]] Conn&      connection,
                                  [[maybe_unused]] time_point now) {
        if constexpr(Traits::tcpLossProbe) {
            auto& rack = connection.probe;
            // In a SACK recovery, with the hole at SND.UNA sent again and still below what the peer holds. (In flight
            // it is: SND.UNA is below `recover`, and what takes SND.NXT back ends the recovery - endRecovery.)
            bool const holeStands = sackActive(connection) && connection.fastRecovery
                                 && connection.retries == 0 && rack.holeSentAt.set()
                                 && connection.sack.count != 0
                                 && seqGt(connection.sack.blocks[0].left, connection.sndUna)
                                 && seqGt(connection.sack.retxPtr, connection.sndUna);
            if(!holeStands) {
                rack.forgetVerdict();
                return false;
            }
            if(seqLt(rack.laterHoles, connection.sndUna)) {
                // A partial acknowledgement passed where the later holes began: the retransmission a verdict
                // waiting for the reordering window was about has arrived after all.
                rack.laterHoles = connection.sndUna;
                rack.sentAfter  = rack.lastSentAfter;
                rack.laterHolesOut
                  = Sack::notHeld(connection, rack.laterHoles, connection.sack.retxPtr);
                rack.forgetVerdict();
            }
            auto const&         top       = connection.sack.blocks[connection.sack.count - 1U];
            bool                delivered = seqGt(top.right, rack.sentAfter);
            std::uint32_t const out
              = Sack::notHeld(connection, rack.laterHoles, connection.sack.retxPtr);
            if(!delivered && out < rack.laterHolesOut) {
                std::chrono::milliseconds roundTrip{0};
                if(connection.rtt.valid()) { roundTrip = connection.rtt.smoothed(); }
                auto const earliest = rack.reorderingSeen ? roundTrip : roundTrip / 2;
                if(now - rack.holeSentAt.at() < earliest) {
                    // Too soon to be the answer to a hole sent again: its original, late. It is not counted
                    // later either.
                    rack.laterHolesOut = out;
                } else {
                    delivered = true;
                }
            }
            if(delivered && !rack.holeLostAt.set()) {
                rack.holeLostAt = now + reorderingWindow(connection);
            }
            if(!rack.holeLostAt.reached(now)) { return false; }
            // The verdict once: a sending the driver refused (its staging full, a neighbour not yet resolved) is
            // tried again on the next pass without counting the loss or halving the window again.
            if(!rack.lostTaken) {
                rack.lostTaken = true;
                ++host().stats.tcpRackRetransmitsLost;
                connection.ssthresh
                  = std::max<std::uint32_t>(connection.cwnd / 2, 2U * effectiveMss(connection));
                connection.cwnd = connection.ssthresh;
                beginProportion(connection);
                if constexpr(Traits::tcpDuplicateSack) {
                    // Sent more than once (RFC 3708, A.3): nothing of this recovery is taken back.
                    connection.recovery.undo = false;
                }
            }
            // Only this hole, and the retransmission timer afresh behind it (retransmitNextHole): the ones above it
            // were sent once and are not known to be lost.
            Seq const sentSoFar     = connection.sack.retxPtr;
            connection.sack.retxPtr = connection.sndUna;
            bool const left         = retransmitNextHole(connection, now);
            if(seqGt(sentSoFar, connection.sack.retxPtr)) { connection.sack.retxPtr = sentSoFar; }
            if(left) {
                // The holes up to retxPtr left before this sending: only those sent from here on are later.
                rack.laterHoles = connection.sack.retxPtr;
            }
            return left;
        } else {
            return false;
        }
    }

    // ---- what acts on the window in a recovery: PRR, F-RTO, duplicate SACK -------------------------------------
    //
    // Three switches, off by default (TcpFeatures); what each remembers is in TcpRecoveryState.

    // How much is in the network in a SACK recovery: RFC 6675's pipe - and where time began the recovery, every hole
    // below what the peer holds is taken as lost (RFC 9937 section 6.2: "subtracting out bytes marked lost").
    [[nodiscard]] static std::uint32_t inTheNetwork(Conn const& connection) {
        if constexpr(Traits::tcpProportionalRate) {
            return Sack::pipe(connection, connection.recovery.byTime);
        } else {
            return Sack::pipe(connection);
        }
    }

    // What this acknowledgement changed on the scoreboard, in octets: less than nothing where the cumulative
    // acknowledgement has overtaken what was on it.
    static void noteSackedStep([[maybe_unused]] Conn& connection) {
        if constexpr(Traits::tcpRecoveryExtras) {
            connection.recovery.sackedStep = static_cast<std::int32_t>(
              Sack::sackedBytes(connection) - connection.recovery.sackedBefore);
        }
    }

    // RFC 4015 section 3.2, pipe_prev: "either the current FlightSize, if the TCP sender is in congestion avoidance,
    // or the current ssthresh, if the TCP sender is in slow-start".
    [[nodiscard]] static std::uint32_t safeThreshold(Conn const& connection) {
        return connection.cwnd < connection.ssthresh ? connection.ssthresh
                                                     : Congestion::flightSize(connection);
    }

    // A fast recovery is about to begin: the window is still what it was.
    static void beginEpisode([[maybe_unused]] Conn& connection,
                             [[maybe_unused]] bool  byTime) {
        if constexpr(Traits::tcpRecoveryExtras) {
            auto& state    = connection.recovery;
            state.byTime   = byTime;
            state.pipePrev = safeThreshold(connection);
            if constexpr(Traits::tcpDuplicateSack) {
                state.undo       = sackActive(connection) && !state.undoOff;
                state.undoOctets = 0;
            }
        }
    }

    // A retransmission timeout is about to collapse the window.
    static void timeoutBegins([[maybe_unused]] Conn& connection) {
        if constexpr(Traits::tcpRecoveryExtras) {
            auto& state = connection.recovery;
            state.undo  = false;
            if constexpr(Traits::tcpForwardRto) {
                // RFC 5682 section 3.1, step 1: not where a loss recovery was under way already - but again where
                // the timer runs out a second time for the same segment (section 3.2).
                bool const again = connection.rtoRecovery && state.forwardStep == 2;
                if(sackActive(connection) && !connection.fastRecovery
                   && (again || !connection.rtoRecovery) && connection.tx.size() != 0)
                {
                    if(!again) {
                        state.pipePrev   = safeThreshold(connection);
                        state.reported   = 0;
                        state.reportedTo = connection.sndUna;
                    }
                    if(connection.sack.count != 0) {
                        Seq const to   = connection.sack.blocks[connection.sack.count - 1U].right;
                        state.reported = std::max(state.reported, Sack::sackedBytes(connection));
                        if(seqGt(to, state.reportedTo)) { state.reportedTo = to; }
                    }
                    state.forwardStep = 2;
                } else {
                    state.forwardStep = 0;
                }
            }
        }
    }

    // F-RTO waits for the answer to new data: nothing more of the flight goes again meanwhile.
    [[nodiscard]] static bool forwardRtoProbes([[maybe_unused]] Conn const& connection) {
        if constexpr(Traits::tcpForwardRto) {
            return connection.recovery.forwardStep == 3;
        } else {
            return false;
        }
    }

    // RFC 5682 section 3.1, steps 2 and 3: an acknowledgement after a timeout, `acked` octets of it new (0: a
    // duplicate). True when it is dealt with; false: the conventional repair goes on with it.
    bool forwardRtoAcked([[maybe_unused]] Conn&         connection,
                         [[maybe_unused]] std::uint32_t acked,
                         [[maybe_unused]] time_point    now) {
        if constexpr(!Traits::tcpForwardRto) {
            return false;
        } else {
            auto& state = connection.recovery;
            if(state.forwardStep == 2) {
                if(acked == 0) {
                    return false;
                }   // "Stay in step 2 and wait for the next new acknowledgment."
                state.forwardStep = 0;
                // Section 2.1, 2a: "the acknowledgment does not acknowledge all of the data that was retransmitted in
                // step 1" - the repair goes on. Taken for 2b, the next acknowledgement, of what the timeout had sent
                // again, read as one of data sent before it (3b): spurious, and the rest of the hole waited for the
                // next timeout.
                if(seqLt(connection.sndUna, connection.repairNext)) { return false; }
                // 2a) Everything is acknowledged: it says nothing.
                if(seqGeq(connection.sndUna, connection.recover)) { return false; }
                // 2b) "transmit up to two new (previously unsent) segments" - or, where none can be sent, "refrain
                // from entering step 3".
                std::size_t const flight = Congestion::flightSize(connection);
                if(connection.tx.size() <= flight || connection.sndWnd <= flight) { return false; }
                connection.recover = connection.sndNxt;
                connection.cwnd    = 2U * effectiveMss(connection);
                state.forwardStep  = 3;
                // Of what was reported before the timeout, at most what lies ahead of this acknowledgement (it may have
                // passed holes too); or what is reported by now, where that is more.
                std::uint32_t const ahead = seqGt(state.reportedTo, connection.sndUna)
                                            ? state.reportedTo - connection.sndUna
                                            : 0U;
                state.reported
                  = std::max(std::min(state.reported, ahead), Sack::sackedBytes(connection));
                return true;
            }
            if(state.forwardStep != 3) { return false; }
            state.forwardStep = 0;
            bool beyond       = seqGt(connection.sndUna, connection.recover);
            if(connection.sack.count != 0
               && seqGt(connection.sack.blocks[connection.sack.count - 1U].right,
                        connection.recover))
            {
                beyond = true;
            }
            // Or no "data that was not acknowledged earlier (either with cumulative acknowledgment or using SACK
            // information)": a duplicate that reports nothing - or what the peer had reported before the timeout, once
            // more. The emptied scoreboard has that for news: the timeout was called spurious, and the hole below
            // waited for the next one (Linux keeps the marks: v6.12 tcp_input.c, FLAG_ORIG_SACK_ACKED).
            if(beyond || acked + Sack::sackedBytes(connection) <= state.reported) {
                // 3a) "set the congestion window to no more than 3 * MSS and proceed with the conventional RTO
                // recovery" - segments as they are sent (retransmit: the loss window).
                connection.cwnd = 3U * effectiveMss(connection);
                return false;
            }
            // 3b) What is acknowledged was not sent since the timeout: it was sent before, and was late. The response
            // of RFC 4015 section 3.4: what is in flight and what this acknowledgement released, and the threshold
            // the timeout took.
            ++host().stats.tcpSpuriousTimeouts;
            giveWindowBack(connection, acked);
            endTimeoutRepair(connection);
            connection.recover = connection.sndUna - 1U;   // fast recovery may begin at once
            if(connection.lastDataSent.set()) { connection.lastDataSent = now; }   // section 3.5
            return true;
        }
    }

    // RFC 5682 section 3.1, step 2b: "If the TCP sender is not able to transmit any previously unsent data --
    // either due to receiver window limitation or because it does not have any new data to send -- the recommended
    // action is to refrain from entering step 3 of this algorithm. Rather, continue with slow-start retransmissions
    // following the conventional RTO recovery algorithm." forwardRtoAcked asks the window and the queue; whether the
    // frame is taken (backpressure) only sendData learns. As Linux v6.12 (tcp_input.c, tcp_xmit_recovery): the new
    // data tried (REXMIT_NEW, Nagle off: shortSegmentHolds), and where SND.NXT did not move "frto = 0" and the
    // retransmission at once (tcp_xmit_retransmit_queue). Left in step 3, it waited for an acknowledgement nothing had
    // drawn and read the next one of the flight as its verdict.
    [[NET_COLD]] void forwardRtoUnlessSent(Conn&      connection,
                                           time_point now) {
        if(connection.sndNxt != connection.recover) { return; }
        connection.recovery.forwardStep = 0;
        (void)repairAfterTimeout(connection, now);
    }

    // RFC 5682 section 3.1, step 3, for an acknowledgement that is no duplicate by RFC 5681 section 2 - another window
    // came with it - but reports what was not reported before: a duplicate by RFC 6675 section 2 ("even if it carries
    // new data, changes the advertised window"), the definition of the SACK version. As Linux's tcp_process_loss
    // (FLAG_DATA_SACKED). Missed, the repair waited for the next timeout.
    [[NET_COLD]] void forwardRtoReported([[maybe_unused]] Conn&      connection,
                                         [[maybe_unused]] time_point now) {
        if constexpr(Traits::tcpForwardRto) {
            if(connection.recovery.sackedStep > 0) { (void)forwardRtoAcked(connection, 0, now); }
        }
    }

    // RFC 4015 section 3.4.
    static void giveWindowBack([[maybe_unused]] Conn&         connection,
                               [[maybe_unused]] std::uint32_t acked) {
        if constexpr(Traits::tcpRecoveryExtras) {
            std::uint32_t const initial = Traits::tcpInitialCwndSegments * connection.mss;
            connection.cwnd     = Congestion::flightSize(connection) + std::min(acked, initial);
            connection.ssthresh = std::max(connection.ssthresh, connection.recovery.pipePrev);
        }
    }

    // ---- proportional rate reduction (RFC 9937)

    // Up to here the scoreboard shows data as lost.
    [[nodiscard]] static Seq lostUpTo([[maybe_unused]] Conn const& connection) {
        Seq end = connection.sndUna;
        if constexpr(Traits::tcpProportionalRate) {
            for(std::size_t i = 0; i < connection.sack.count; ++i) {
                if(connection.recovery.byTime || Sack::holeIsLost(connection, i)) {
                    end = connection.sack.blocks[i].left;
                }
            }
            if(Sack::overtaken(connection) && seqGt(connection.recover, end)) {
                end = connection.recover;
            }
        }
        return end;
    }

    // Section 6.1, with the steps of section 6.2 for the acknowledgement that begins the episode - where one does;
    // a timer delivers nothing, and only the one segment goes.
    void beginProportion([[maybe_unused]] Conn& connection) {
        if constexpr(Traits::tcpProportionalRate) {
            auto&               state = connection.recovery;
            std::uint32_t const acked = state.ackedStep;
            std::uint32_t const newly
              = state.sackedStep > 0 ? static_cast<std::uint32_t>(state.sackedStep) : 0U;
            state.delivered     = 0;
            state.out           = 0;
            state.recoverFlight = std::max<std::uint32_t>(
              1U,
              Congestion::flightSize(connection) - Sack::sackedBytes(connection) + newly + acked);
            state.lostEnd   = lostUpTo(connection);
            connection.cwnd = inTheNetwork(connection) + effectiveMss(connection);
            reduceInProportion(connection, acked, /*advances=*/false);
        }
    }

    // Section 6.2: how much may be sent in answer to this acknowledgement, as the window.
    void reduceInProportion([[maybe_unused]] Conn&         connection,
                            [[maybe_unused]] std::uint32_t acked,
                            [[maybe_unused]] bool          advances) {
        if constexpr(Traits::tcpProportionalRate) {
            auto&              state     = connection.recovery;
            std::int64_t const delivered = std::int64_t{acked} + state.sackedStep;
            if(delivered <= 0) { return; }
            state.delivered += static_cast<std::uint32_t>(delivered);
            Seq const  lost    = lostUpTo(connection);
            bool const further = seqGt(lost, state.lostEnd);
            if(further) { state.lostEnd = lost; }
            std::int64_t const segment  = effectiveMss(connection);
            std::int64_t const flight   = inTheNetwork(connection);
            std::int64_t const target   = connection.ssthresh;
            std::int64_t       sendable = 0;
            if(flight > target) {
                std::int64_t const due
                  = (std::int64_t{state.delivered} * target + state.recoverFlight - 1)
                  / state.recoverFlight;
                sendable = due - state.out;
            } else {
                sendable = std::max(std::int64_t{state.delivered} - state.out, delivered);
                if(advances && !further) { sendable += segment; }   // SafeACK
                sendable = std::min(target - flight, sendable);
            }
            // "Force a fast retransmit upon entering recovery".
            if(state.out == 0 && sendable <= 0) { sendable = segment; }
            connection.cwnd
              = static_cast<std::uint32_t>(flight + std::max(sendable, std::int64_t{0}));
        }
    }

    // ---- duplicates (RFC 2883, RFC 3708)

    // Octets of `connection` went out again; `ofRecovery`: as a repair of the fast recovery that runs.
    static void noteResent([[maybe_unused]] Conn&       connection,
                           [[maybe_unused]] Seq         start,
                           [[maybe_unused]] std::size_t length,
                           [[maybe_unused]] bool        ofRecovery) {
        if constexpr(Traits::tcpProportionalRate) {
            if(ofRecovery && connection.fastRecovery) {
                connection.recovery.out += static_cast<std::uint32_t>(length);
            }
        }
        if constexpr(Traits::tcpDuplicateSack) {
            auto&     state = connection.recovery;
            Seq const end   = start + static_cast<std::uint32_t>(length);
            if(ofRecovery && state.undo) { state.undoOctets += static_cast<std::uint32_t>(length); }
            // One range: from the first octet sent again that may still be reported, to the last. What the peer
            // acknowledged a window and more ago is not reported any more.
            if(state.resentFrom == state.resentTo
               || seqGt(connection.sndUna, state.resentTo + 0x10000U))
            {
                state.resentFrom = start;
                state.resentTo   = end;
            } else {
                if(seqLt(start, state.resentFrom)) { state.resentFrom = start; }
                if(seqGt(end, state.resentTo)) { state.resentTo = end; }
            }
        }
    }

    // RFC 3708 section 3, for an acknowledgement whose first block reports a duplicate. SND.UNA is still what it was.
    void duplicateHeardOf([[maybe_unused]] Conn&      connection,
                          [[maybe_unused]] Seg const& segment,
                          [[maybe_unused]] time_point now) {
        if constexpr(Traits::tcpDuplicateSack) {
            if(!sackActive(connection) || segment.sackN == 0) { return; }
            auto const& block = segment.sack[0];
            // RFC 2883 section 4: the block lies below the acknowledgement number, or inside the one behind it.
            bool const inside = segment.sackN > 1 && seqGeq(block.left, segment.sack[1].left)
                             && seqLeq(block.right, segment.sack[1].right);
            if(!seqLeq(block.right, segment.ack) && !inside) { return; }
            ++host().stats.tcpDuplicatesHeardOf;
            auto& state = connection.recovery;
            if(state.undoOff) { return; }
            if(state.resentFrom == state.resentTo || seqLt(block.left, state.resentFrom)
               || seqGt(block.right, state.resentTo))
            {
                // A.4: not sent again, so the network doubled it - and what it reports from now on may be the
                // network's doing as well.
                state.undoOff = true;
                state.undo    = false;
                return;
            }
            if(!state.undo) { return; }
            // A.1: a whole window of acknowledgements was lost.
            if(state.sackedBefore == 0 && block.left == connection.sndUna) {
                state.undo = false;
                return;
            }
            std::uint32_t const length = block.right - block.left;
            if(state.undoOctets == 0) { return; }
            if(length < state.undoOctets) {
                state.undoOctets -= length;   // B.2
                return;
            }
            // B.1: everything that was sent again had arrived.
            state.undo       = false;
            state.undoOctets = 0;
            ++host().stats.tcpSpuriousRecoveries;
            if(connection.fastRecovery) {
                connection.fastRecovery     = false;
                connection.sack.retxPtr     = connection.sndUna;
                connection.sack.rescueAfter = connection.sndUna;
            }
            std::uint32_t const window = connection.cwnd;
            giveWindowBack(connection,
                           seqGt(segment.ack, connection.sndUna) ? segment.ack - connection.sndUna
                                                                 : 0U);
            connection.cwnd = std::max(connection.cwnd, window);
            if constexpr(Traits::tcpLossProbe) { connection.probe.reorderingSeen = true; }
        }
    }

    // RFC 2883 section 4: the duplicate goes first, the block it lies in second, the others behind.
    [[nodiscard]] std::size_t reportDuplicate([[maybe_unused]] Conn& connection,
                                              [[maybe_unused]] std::array<SackBlock,
                                                                          maxSackBlocks>& blocks,
                                              std::size_t                                 count) {
        if constexpr(!Traits::tcpDuplicateSack) {
            return count;
        } else {
            auto const duplicate          = connection.recovery.duplicate;
            connection.recovery.duplicate = SackBlock{};
            if(!seqGt(duplicate.right, duplicate.left)) { return count; }
            ++host().stats.tcpDuplicatesReported;
            auto const held  = std::span{blocks}.first(count);
            auto const whole = std::ranges::find_if(held, [&](SackBlock const& block) {
                return seqGeq(duplicate.left, block.left) && seqLeq(duplicate.right, block.right);
            });
            if(whole != held.end()) { std::rotate(held.begin(), whole, whole + 1); }
            std::size_t const kept
              = std::min<std::size_t>(count, decltype(ooo_)::sackBlocksThatFit - 1U);
            std::copy_backward(blocks.begin(),
                               blocks.begin() + static_cast<std::ptrdiff_t>(kept),
                               blocks.begin() + static_cast<std::ptrdiff_t>(kept + 1U));
            blocks[0] = duplicate;
            return kept + 1U;
        }
    }

    // ---- after a retransmission timeout ------------------------------------------------------------------------
    //
    // RFC 5681 section 3.1: "after retransmitting the dropped segment the TCP sender uses the slow start algorithm
    // to increase the window from 1 full-sized segment". What was in flight when the timer ran out and is taken as
    // lost goes again, from SND.UNA up to `recover`, as far as the window allows: one segment at the timeout, two
    // with its acknowledgement, four then. Without it (as this was) only the oldest segment ever went again, the
    // next one after the NEXT timeout: ten segments lost in one burst cost ten timeouts, two seconds at the floor of
    // 200 ms, where slow start needs four round trips.
    //
    // What is taken as lost. The scoreboard is emptied at the timeout (RFC 2018 section 8: "ignore prior SACK
    // information in determining which data to retransmit"; RFC 6675 section 5.1), and RFC 6675 leaves the choice
    // open: "a TCP sender SHOULD use this SACK information" reported since, "NextSeg () is inappropriate during loss
    // recovery after an RTO", "filling in the sequence space reported as missing" is "a reasonable approach".
    // Without RACK the whole flight is taken as lost, as RFC 5681's timeout does and Linux's tcp_timeout_mark_lost
    // (tcp_input.c) marks it, less what a block reported since covers. (Holding back what lies above every block
    // until the acknowledgement passes the blocks - "reported missing" read narrowly - changed nothing measurable:
    // test_sim_tcp's board cells at 20 % loss, the kernel's loss cells.) With RACK (features.lossProbe) RFC 8985
    // section 6.3 decides instead: "RACK marks the first outstanding segment as lost (since it was sent an RTO ago);
    // for all the other segments, RACK only marks the segment as lost if the time elapsed since the segment was
    // transmitted is at least the sum of the recent RTT and the reordering window" - all of the flight, unless
    // something was sent that recently (lastDataSent; each sending is not timed here, so then none but the first
    // until that sending is as old: probe.reorderAt, markLostOnTimeout).
    //
    // SND.NXT stays where it is - the data IS sent, and an acknowledgement above the repair means that it arrived
    // after all. What the blocks reported since the timeout cover, the repair leaves out.

    // RFC 8985 section 6.3, RACK_mark_losses_on_RTO, for the flight a timeout found - before the timeout's own
    // sending (lastDataSent is the last sending before it). Every segment "If SEG.SEQ == SND.UNA OR
    // Segment.xmit_ts + RACK.rtt + RACK.reo_wnd - Now() <= 0" is lost. Without a time for each segment: if
    // anything left more recently than a round trip and a reordering window ago (an application that wrote again
    // shortly before the timer ran out: section 3.5's example), none but the first is lost until that sending is
    // as old (probe.reorderAt; detectLossByTime lets it pass) - later than RACK for the older ones, never earlier.
    // That moment is section 6.2's step 5 (RACK_detect_loss: "remaining = Segment.xmit_ts + RACK.rtt + RACK.reo_wnd
    // - Now()", its timer armed for it), as Linux's tcp_rack_mark_lost (tcp_recovery.c) arms its reordering timer in
    // the Loss state - not section 3.5's "a new RTO interval". The timer rarely finds such a sending: it runs out an
    // RTO after the last acknowledgement, and what an acknowledgement releases leaves with it.
    [[NET_COLD]] void markLostOnTimeout([[maybe_unused]] Conn&      connection,
                                        [[maybe_unused]] time_point now) {
        if constexpr(Traits::tcpLossProbe) {
            if(!sackActive(connection) || !connection.lastDataSent.set() || !connection.rtt.valid())
            {
                return;
            }
            auto const young = connection.rtt.smoothed() + reorderingWindow(connection);
            if(now - connection.lastDataSent.at() < young) {
                connection.probe.reorderAt = connection.lastDataSent.at() + young;
            }
        }
    }

    // Octets taken to be in the network since the timeout: what went again and is not reported, and new data.
    [[nodiscard]] static std::uint32_t outSinceTimeout(Conn const& connection) {
        // Of [from, to), what the peer has not reported.
        auto const unreported = [&](Seq from, Seq to) -> std::uint32_t {
            if(!seqGt(to, from)) { return 0; }
            std::uint32_t octets = to - from;
            if constexpr(Traits::tcpSack) {
                for(std::size_t i = 0; i < connection.sack.count; ++i) {
                    auto const& block = connection.sack.blocks[i];
                    Seq const   left  = seqGt(block.left, from) ? block.left : from;
                    Seq const   right = seqLt(block.right, to) ? block.right : to;
                    if(seqGt(right, left)) { octets -= right - left; }
                }
            }
            return octets;
        };
        Seq const fresh
          = seqGt(connection.sndUna, connection.recover) ? connection.sndUna : connection.recover;
        return unreported(connection.sndUna, connection.repairNext)
             + unreported(fresh, connection.sndNxt);
    }

    // All of the flight goes again - after a timeout, or at another size (onPathMtu).
    static void endRecovery(Conn& connection) {
        connection.fastRecovery = false;
        connection.dupAcks      = 0;
        if constexpr(Traits::tcpLossProbe) { connection.probe.close(); }
        if constexpr(Traits::tcpSack) {
            // RFC 6675 section 5.1. A timeout means nothing at all is
            // getting through, so what the peer reported before it went
            // quiet is no longer evidence about the *network* - keeping the
            // scoreboard would make the walk skip ranges that must now be
            // resent from scratch.
            connection.sack.count       = 0;
            connection.sack.retxPtr     = connection.sndUna;
            connection.sack.rescueAfter = connection.sndUna;
        }
    }

    // The repair after a timeout is over (or given up): nothing waits for its flight to be old enough any more.
    static void endTimeoutRepair(Conn& connection) {
        connection.rtoRecovery = false;
        if constexpr(Traits::tcpLossProbe) { connection.probe.reorderAt.clear(); }
    }

    // Send what the timeout found in flight again, as far as the window allows. True when all of it has gone.
    bool repairAfterTimeout(Conn&      connection,
                            time_point now) {
        std::uint32_t const cwnd   = effectiveCwnd(connection);
        Seq const           window = connection.sndUna + connection.sndWnd;
        if constexpr(Traits::tcpLossProbe) {
            // Sent too recently to be taken as lost at the timeout (RFC 8985 section 6.3): not yet.
            if(connection.probe.reorderAt.set()) { return false; }
        }
        for(;;) {
            Seq end = connection.recover;
            if constexpr(Traits::tcpSack) {
                for(std::size_t i = 0; i < connection.sack.count; ++i) {
                    auto const& block = connection.sack.blocks[i];
                    if(seqLeq(block.right, connection.repairNext)) { continue; }
                    if(seqLeq(block.left, connection.repairNext)) {
                        connection.repairNext = block.right;
                        continue;
                    }
                    if(seqLt(block.left, end)) { end = block.left; }
                    break;
                }
            }
            if(seqGeq(connection.repairNext, connection.recover)) { return true; }
            if(outSinceTimeout(connection) >= cwnd) { return false; }
            std::size_t const offset = connection.repairNext - connection.sndUna;
            if(offset >= connection.tx.size()) {
                // Behind the last octet there is the FIN.
                if(connection.finSent && connection.repairNext == connection.finSeq
                   && handedOn(
                     emit(connection, tcp_flag::fin | tcp_flag::ack, connection.finSeq, {}, now)))
                {
                    connection.repairNext = connection.repairNext + 1U;
                    continue;
                }
                return false;
            }
            // A retransmission has to fit the receiver's window (resendOldest).
            if(!seqGt(window, connection.repairNext)) { return false; }
            std::size_t const seglen
              = std::min<std::size_t>({static_cast<std::size_t>(end - connection.repairNext),
                                       static_cast<std::size_t>(effectiveMss(connection)),
                                       static_cast<std::size_t>(window - connection.repairNext),
                                       connection.tx.size() - offset});
            if(!handedOn(emit(connection,
                              tcp_flag::ack | tcp_flag::psh,
                              connection.repairNext,
                              {},
                              now,
                              RingSource{offset, seglen, true})))
            {
                return false;
            }
            ++host().stats.tcpSegmentsSent;
            ++host().stats.tcpTimeoutRepairs;
            noteResent(connection, connection.repairNext, seglen, /*ofRecovery=*/false);
            connection.rttTiming  = false;
            connection.repairNext = connection.repairNext + static_cast<std::uint32_t>(seglen);
        }
    }

    void retransmit(Conn&      connection,
                    time_point now) {
        // Two very different situations reach this timer.
        //
        // A zero-window probe: the peer has acknowledged everything and simply
        // has no room. Nothing was lost, the path is fine, and we are waiting
        // for the application on the other end to read. RFC 1122 section
        // 4.2.2.17 is explicit that a connection MUST NOT be closed because
        // the window is zero, and that probing continues indefinitely.
        // Counting probes as retransmission failures kills a connection whose
        // only crime is a slow reader - which is exactly what a device talking
        // to a busy PC looks like, and how this bug was found.
        //
        // A real timeout: nothing got through at all. That is the strongest
        // congestion signal there is, and RFC 5681 collapses the window to one
        // segment and restarts slow start.
        if(persisting(connection)) {
            ++host().stats.tcpZeroWindowProbes;
        } else {
            ++connection.retries;
            if(connection.retries > Traits::tcpMaxRetries) {
                abort(connection,
                      now,
                      /*tellPeer=*/true,
                      connection.state == TcpState::synSent ? TcpCloseReason::connectTimeout
                                                            : TcpCloseReason::retransmitLimit);
                return;
            }
            ++host().stats.tcpRetransmitTimeouts;
            // RFC 6298 (5.7): the timer expired awaiting the ACK of our SYN (SYN-SENT) or SYN-ACK (SYN-RECEIVED,
            // a simultaneous open's or one promote() could not complete): the timeout starts at 3 s once the
            // handshake is done (RttEstimator). Here, where the timer expires, and not by the retries the
            // handshake ends with: a simultaneous open's SYN-ACK starts them again (armRtoFresh).
            if(connection.state == TcpState::synSent || connection.state == TcpState::synReceived) {
                connection.rtt.handshakeTimedOut();
            }

            if(connection.retries >= doubtRetries) {
                l3().doubtReachable(connection.remoteIp, now);
            }

            // Black-hole detection (suspectBlackHole): a full-size segment tried and timed out, or three timeouts
            // in a row.
            if(connection.mssProbing) {
                fullSizeLost(connection, now);
            } else if(connection.retries == blackHoleRetries && connection.mss > minProbeMss) {
                suspectBlackHole(connection, now);
            }

            timeoutBegins(connection);
            enterLoss(connection);
            // RFC 5681 section 3.1: the loss window, "1 full-sized segment" - SMSS, which "does not include the
            // TCP/IP headers and options" (section 2; RFC 9293 section 3.7.1, Eff.snd.MSS): what one segment carries
            // (Linux, tcp_enter_loss: one packet). connection.mss is what the peer's option allows, the timestamp
            // option's 12 bytes not taken off: a window of it had room for a second segment beside the first.
            connection.cwnd = effectiveMss(connection);
            endRecovery(connection);
            if(connection.tx.size() > 0 && connection.state != TcpState::synSent
               && connection.state != TcpState::synReceived)
            {
                connection.rtoRecovery = true;
                connection.recover     = connection.sndNxt;
                connection.repairNext  = connection.sndUna;
                if constexpr(Traits::tcpLossProbe) { markLostOnTimeout(connection, now); }
            }
        }

        // Karn's algorithm: no round-trip sample may be taken across a
        // retransmission, and the timer backs off exponentially either way -
        // a probe that goes unanswered should not be repeated at full rate.
        connection.rttTiming   = false;
        connection.rto         = std::min<Millis32>(connection.rto * 2U, Traits::tcpRtoMax);
        connection.rtoDeadline = now + connection.rto;
        // A copy still waits behind the next hop's resolution (a SYN to a neighbour not yet known): another one would
        // wait beside it and leave with it, twins at once. The timeout counts, the timer backs off, nothing is sent -
        // as Linux's __tcp_retransmit_skb skips a segment whose clone is still in a host queue
        // (skb_still_in_host_queue, tcp_output.c, v6.12). Gone from there unsent (the cache gave up): sent again.
        if(connection.waitsForNeighbour && stillWaitsForNeighbour(connection)) {
            ++host().stats.tcpRetransmitsStillParked;
            return;
        }
        resendOldest(connection, now);
    }

    // A segment without data, SYN or FIN - every acknowledgement sent alone: the delayed one, the duplicate, the
    // window update, the answer to a segment that is not acceptable, the challenge ACK of RFC 5961 - carries the
    // highest sequence number sent (highestSent: BSD's snd_max), not SND.NXT. After a timeout resendOldest sends
    // from SND.UNA and moves only sndMax, so SND.NXT may lie behind octets that went out and arrived: numbered
    // there, the acknowledgement lay behind the peer's RCV.NXT, and a peer that asks the first step of RFC 9293
    // section 3.10.7.4 (this stack, Linux) refused it whole - acknowledgement and window with it; two such ends
    // refused each other until the retransmission limit. RFC 9293's SND.NXT is that highest number: it moves back
    // for no retransmission. Except while a shut window is probed (persisting): the probe's octet lies one past the
    // edge the peer offered, and an acknowledgement numbered there would be outside a zero window - SND.NXT then, as
    // BSD's tcp_output has it ("if we are in persist state, snd_max might reflect one byte beyond the right edge of
    // the window, so use snd_nxt in that case"). The keepalive keeps SND.UNA - 1 (sendKeepaliveProbe).
    //
    // True when it was handed on. For a full staging ring none is built: it stays owed, and the next pass asks again
    // (service) - offered and refused, it was built anew on every pass until a frame had left.
    [[NET_HOT]] bool sendAck(Conn&      connection,
                             time_point now) {
        if(host().stagingFull()) {
            stillOwed(connection, tcp_flag::ack, 0, now);
            return false;
        }
        return handedOn(emit(connection,
                             tcp_flag::ack,
                             persisting(connection) ? connection.sndNxt : highestSent(connection),
                             {},
                             now));
    }

    // The segment just staged - `plain`: an acknowledgement that says where the connection stands and no more - takes
    // the place of the plain one before it, if that still waits in the driver's staging ring (TxStagingRing::supersede)
    // and the connection sent nothing in between: its number, its window and its time stamp are the older one's or
    // newer, so the peer learns the same from one frame, no later than it would have. Behind it instead, the
    // acknowledgements of a few uploads filled the ring of a link that takes a frame only now and then, and a SYN's
    // answer, a reset or a reply found no room (test_sim_ring_radio theRadiosAcknowledgements). Linux does the same in
    // a queue: sch_cake.c, cake_ack_filter (v6.12). RFC 5681 section 4.2 asks for one for every second full segment
    // (SHOULD); there are as many as the link takes. What tells the peer of a loss - out of order, a duplicate, a hole
    // filled (ackImmediately), any with SACK blocks - neither takes a place nor gives its own away: the peer counts
    // them (RFC 5681 section 3.2). `newestBefore`: the ring's newest before this segment, which need not have come
    // behind it (parked, with a question for the peer's address staged; lost by fault injection).
    void takeOlderAcksPlace(Conn&         connection,
                            bool          plain,
                            std::uint32_t newestBefore) {
        auto& ring = *host().staging;
        if(!plain || ring.newest() != newestBefore + 1U) {
            connection.stagedAck = ring.left();
        } else if(!ring.supersede(connection.stagedAck)) {
            connection.stagedAck = ring.newest();
        }
    }

    // A shut peer window with data waiting to go: the retransmission timer is the persist timer (retransmit).
    [[gnu::always_inline]] [[nodiscard]] static bool persisting(Conn const& connection) {
        return connection.sndWnd == 0 && connection.tx.size() > 0;
    }

    // Anything we have just acknowledged is no longer owed.
    //
    // Called from `emit` rather than from `sendAck`, so a piggybacked ACK -
    // one riding out on a data segment, which is the outcome the delay exists
    // to produce - cancels the timer too. Clearing it only in sendAck would
    // have left the timer to fire and send a second, redundant ACK.
    void acknowledged(Conn& connection) {
        connection.ackDueAt.clear();
        connection.unackedBytes   = 0;
        connection.ackImmediately = false;
        connection.ackAfterPasses = 0;
    }

    // Build one segment directly in a pool packet and hand it to IP. `seq` is
    // this segment's sequence number; the ack field always carries rcvNxt
    // (meaningful when tcp_flag::ack is set). Returns what IP did with it
    // (Dispatch): sent, parked behind the peer's neighbour resolution - sent as
    // far as TCP goes: it leaves with the answer, and the retransmission timer
    // covers a parked frame dropped later - or refused (TX staging full, no
    // packet, no route), which the caller must treat as "not sent".
    //
    // This used to assemble the segment in a 1536-byte stack array and pass a
    // span, which meant the payload was copied twice more on its way out: once
    // out of the send ring into a scratch buffer, once into that array, and
    // once again when IP built the frame. Writing into the packet - with
    // headroom already reserved for the IP and Ethernet headers - lets the
    // send ring copy straight into its final position, and lets IP prepend in
    // place. See docs/Net/ZeroCopy.md for what remains.
    [[NET_HOT]] Dispatch emit(Conn&                      connection,
                              std::uint8_t               flags,
                              Seq                        seq,
                              std::span<std::byte const> data,
                              time_point                 now,
                              RingSource                 ring = {}) {
        bool const syn = (flags & tcp_flag::syn) != 0;

        std::size_t const payload = ring.active ? ring.length : data.size();

        // Options are decided before the packet is allocated, because their
        // length is part of the length we allocate. They are built into a
        // staging array and copied in rather than sized once and written once:
        // two functions that must agree on a length to the byte is precisely
        // how every segment ends up malformed the day they stop agreeing.
        std::array<SackBlock, maxSackBlocks> sblocks{};
        std::size_t                          nblocks = 0;
        if constexpr(Traits::tcpSack) {
            // Only on a segment carrying no payload. A SACK block riding on a
            // data segment would eat into the MSS budget that
            // `effectiveMss()` already committed to, and the next pure ACK
            // reports the same holes a moment later anyway.
            if(!syn && connection.sack.ok && payload == 0 && (flags & tcp_flag::ack) != 0) {
                nblocks = collectSackBlocks(connection, std::span<SackBlock>{sblocks});
                if constexpr(Traits::tcpDuplicateSack) {
                    nblocks = reportDuplicate(connection, sblocks, nblocks);
                }
            }
        }

        std::array<std::byte, maxOptionBytes> optbuf{};
        std::size_t const optlen = buildOptions(connection,
                                                syn,
                                                std::span<SackBlock const>{sblocks.data(), nblocks},
                                                now,
                                                linkMss(connection.remoteIp),
                                                optbuf);

        std::size_t const hdr   = 20U + optlen;
        std::size_t const total = hdr + payload;

        if(host().pool == nullptr) { return Dispatch::refused; }
        auto pkt = host().pool->allocate(total);
        if(!pkt) { return noPacket(connection, flags, payload, now); }
        std::span<std::byte> const buf = pkt.data();

        storeBigEndian<std::uint16_t>(buf, 0, connection.localPort);
        storeBigEndian<std::uint16_t>(buf, 2, connection.remotePort);
        storeBigEndian<std::uint32_t>(buf, 4, seq.value());
        storeBigEndian<std::uint32_t>(buf, 8, connection.rcvNxt.value());
        buf[13] = static_cast<std::byte>(flags);
        // The window we advertise, scaled down by the shift the peer agreed to
        // apply. A SYN's own window is never scaled, because the option it
        // carries has not been agreed yet.
        std::size_t const room
          = syn ? std::max(offeredWindow(connection),
                           handshakeRoom(connection.rx.freeSpace(), fullSegment(connection)))
                : offeredWindow(connection);
        std::uint8_t const shift = (connection.wscaleOk && !syn) ? connection.rcvShift : 0;

        std::uint16_t const wnd
          = static_cast<std::uint16_t>(std::min<std::size_t>(room >> shift, 0xffff));
        if(wnd == 0) { ++host().stats.tcpRxWindowClosed; }
        storeBigEndian<std::uint16_t>(buf, 14, wnd);
        // What this segment promises, kept only once it is away (below).
        Seq const promisedEdge = connection.rcvNxt + (static_cast<std::uint32_t>(wnd) << shift);
        storeBigEndian<std::uint16_t>(buf, 16, 0);   // checksum placeholder
        storeBigEndian<std::uint16_t>(buf, 18, 0);   // urgent pointer

        std::ranges::copy(std::span{optbuf}.first(optlen), buf.subspan(20).begin());
        buf[12] = static_cast<std::byte>((hdr / 4) << 4);

        // The payload comes either from a caller-supplied span or straight out
        // of the send ring into its final position in the frame.
        if(ring.active) {
            (void)connection.tx.peek(ring.offset, buf.subspan(hdr, payload));   // sized: all of it
        } else {
            std::ranges::copy(data, buf.subspan(hdr).begin());
        }

        std::uint16_t const cs
          = l4ChecksumIp(host().sourceFrom(connection.localIp(), connection.remoteIp),
                         connection.remoteIp,
                         std::to_underlying(IpProto::tcp),
                         std::span<std::byte const>{buf}.first(total));
        storeBigEndian<std::uint16_t>(buf, 16, cs);

        std::uint32_t const newestBefore = host().newestStaged();

        Dispatch const fate = l3().sendFrom(connection.localIp(),
                                            connection.remoteIp,
                                            std::to_underlying(IpProto::tcp),
                                            std::move(pkt),
                                            now);
        bool const     ok   = handedOn(fate);
        // Not sent now, whatever it was: every caller but the sender of new data used to learn nothing of it, and
        // nothing was counted - an acknowledgement, a FIN, a retransmission, a probe. (A segment that waits for a
        // neighbour's address is not among them since it counts as sent: Dispatch::parked.)
        if(!ok) { ++host().stats.tcpSegmentsRefused; }
        if(fate == Dispatch::parked) { noteParked(connection, flags, payload); }
        // Only record the advertised window once the frame is actually away, so
        // a dropped window-update is retried next service tick (not lost).
        if(ok) {
            if constexpr(Traits::txStagingReserve != 0) {
                if(host().staging != nullptr) {
                    takeOlderAcksPlace(connection,
                                       fate == Dispatch::sent && payload == 0 && nblocks == 0
                                         && flags == tcp_flag::ack && !connection.ackImmediately
                                         && !seqLt(seq, connection.sndNxt),
                                       newestBefore);
                }
            }
            if(payload != 0) { connection.lastDataSent = now; }
            // Our SYN or FIN is away, whoever sent it: not owed any more (stillOwed). An acknowledgement that comes
            // between two passes may, the ring empty again (resendOldest); left set, the next pass sent it once more.
            if((flags & (tcp_flag::syn | tcp_flag::fin)) != 0) { connection.controlOwed = false; }
            connection.lastAdvWnd = wnd;
            // RCV.WUP, and with it RFC 7323's Last.ACK.sent: recorded only on success for the same reason as the
            // window - a frame that never left acknowledged nothing.
            if((flags & tcp_flag::ack) != 0) { connection.rcvWup = connection.rcvNxt; }
            // The edge never moves left (RFC 9293 section 3.8.6, SHLD-14). No "or it is zero": zero is a sequence
            // number like any other, and the edge of a connection that has just been set up is placed where its
            // handshake puts it (promote, processSynSent), not found unset here.
            if constexpr(sharesLinkRing) {
                if constexpr(Conn::ringOfThree) {
                    if(payload != 0) { connection.sentSinceAckWaited = true; }
                }
                // Offered room again after it had none: its octets are to come, and until then, a round trip at most,
                // it counts by this - else the next pass found nobody receiving and offered each the whole ring.
                if(stopped(connection)) { offeredAgain(connection, now); }
                // The turn is told, and only now its place in the order is gone (withdrawTurn).
                if(std::exchange(connection.ringTurn.due, false)) {
                    connection.ringTurn.number = connection.ringTurn.place;
                }
            }
            if(seqGt(promisedEdge, connection.rcvAdv)) { connection.rcvAdv = promisedEdge; }
            if constexpr(sharesLinkRing) {
                if(oneHasLess_) { noteToldLess(connection); }
            }
        }
        // Whatever carried it, an ACK has now gone out: the peer knows where
        // `rcv_nxt` is, so nothing is owed. Placed here rather than in
        // sendAck() so that a PIGGYBACKED acknowledgement - the outcome the
        // delay exists to produce - also cancels the timer, instead of leaving
        // it to fire and send a second, redundant ACK.
        if(ok && (flags & tcp_flag::ack) != 0) {
            acknowledged(connection);
            if(connection.rxHeldBack && !connection.rxHeldBackTold.set()) {
                connection.rxHeldBackTold  = now;
                connection.rxHeldBackFrame = host().newestStaged();
            }
        } else if(!ok) {
            stillOwed(connection, flags, payload, now);
        }
        return fate;
    }

    // emit() found no packet in the pool for its segment.
    [[NET_COLD]] Dispatch noPacket(Conn&        connection,
                                   std::uint8_t flags,
                                   std::size_t  payload,
                                   time_point   now) {
        ++host().stats.packetPoolExhausted;
        ++host().stats.tcpSegmentsRefused;
        stillOwed(connection, flags, payload, now);
        return Dispatch::refused;
    }

    // A segment emit() could not hand on (staging full, no packet in the pool). A PURE acknowledgement among them is
    // still owed, and owed now: the delayed-ACK timer is set to this instant so the next service pass retries,
    // instead of waiting for the peer's next segment to remind us or for a delay that was already running to run out.
    // One the pool had no packet for used to return before this was asked: nothing sent it again, and the peer's
    // next segment - its retransmission timer, when it had nothing more to send - was what brought it
    // (test_fault_points, every allocation refused in turn).
    //
    // Only a pure ACK. This used to be "any segment with the ACK flag", which every data segment is: each
    // time the staging ring refused a data segment an acknowledgement was marked as owed that nobody was
    // owed, and the next pass sent it - a frame that repeats the last one, into the queue that was full,
    // and to the peer a duplicate ACK (RFC 5681 section 2). The data is sent again by sendData and carries
    // the acknowledgement with it; a delayed ACK that was pending stays pending.
    [[NET_COLD]] void stillOwed(Conn&        connection,
                                std::uint8_t flags,
                                std::size_t  payload,
                                time_point   now) {
        if(payload == 0
           && (flags & (tcp_flag::ack | tcp_flag::syn | tcp_flag::fin | tcp_flag::rst))
                == tcp_flag::ack)
        {
            if constexpr(Traits::tcpDelayedAck.count() != 0) { connection.ackDueAt = now; }
        }
        // Our SYN or FIN, and the ring full: with the first room (sendOwedControl). Refused for another reason - no
        // packet in the pool, a driver that takes none - nothing says when it would be taken, and it would be offered
        // on every pass: that is the timer's.
        if((flags & (tcp_flag::syn | tcp_flag::fin)) != 0 && host().stagingFull()) {
            connection.controlOwed = true;
        }
    }

    void countResetSent() { ++host().stats.tcpResetsSent; }

    // The stateless reset for a segment that matched no connection (RFC 9293
    // section 3.10.7.1): echo their ACK as our SEQ when they sent one,
    // otherwise SEQ 0 and ACK past everything they sent.
    // `local`: the address the segment was sent to - the reset comes from there.
    void sendRst(IpAddr     local,
                 IpAddr     src,
                 Seg const& segment,
                 time_point now) {
        if(segment.flags & tcp_flag::ack) {
            sendRawRst(local,
                       src,
                       segment.dport,
                       segment.sport,
                       segment.ack,
                       Seq{},
                       tcp_flag::rst,
                       now);
        } else {
            Seq const ack = segment.seq + static_cast<std::uint32_t>(segment.data.size())
                          + ((segment.flags & tcp_flag::syn) ? 1U : 0U)
                          + ((segment.flags & tcp_flag::fin) ? 1U : 0U);
            sendRawRst(local,
                       src,
                       segment.dport,
                       segment.sport,
                       Seq{},
                       ack,
                       tcp_flag::rst | tcp_flag::ack,
                       now);
        }
    }

    // A reset to a peer the budget of the reset for no connection (tcpResetRate) is to pay for: the layer is asked
    // first, so one that cannot leave (no address of ours, no route) spends no token - and is not counted as sent
    // (sendRawRst).
    [[NET_COLD]] [[nodiscard]] bool resetBudgeted(IpAddr const& local,
                                                  IpAddr const& remote,
                                                  time_point    now) {
        if(!l3().canSendFrom(local, remote)) { return false; }
        if(Traits::tcpResetRate.count != 0 && !resetBudget_.allow(now)) {
            ++host().stats.tcpResetsRateLimited;
            return false;
        }
        return true;
    }

    // Counted as sent only once it was: a refusal of the layer is counted there (ip_no_source, ip_no_route), one of
    // the link in tcp_segments_refused.
    [[NET_COLD]] void sendRawRst(IpAddr        local,
                                 IpAddr        dst,
                                 std::uint16_t localPort,
                                 std::uint16_t remotePort,
                                 Seq           seq,
                                 Seq           ack,
                                 std::uint8_t  flags,
                                 time_point    now) {
        if(!l3().canSendFrom(local, dst)) { return; }
        // Best effort: a RST has nobody to retry it, so a full TX queue simply
        // costs the peer one more probe.
        if(handedOn(sendRawSegment(local, dst, localPort, remotePort, seq, ack, flags, 0, {}, now)))
        {
            countResetSent();
        }
    }

    // A segment no connection sends: a RST, or a half-open's SYN-ACK or
    // challenge ACK (sendHalfOpen). Built on the stack and copied out; what IP
    // did with it (Dispatch).
    Dispatch sendRawSegment(IpAddr                     local,
                            IpAddr                     dst,
                            std::uint16_t              localPort,
                            std::uint16_t              remotePort,
                            Seq                        seq,
                            Seq                        ack,
                            std::uint8_t               flags,
                            std::uint16_t              window,
                            std::span<std::byte const> options,
                            time_point                 now) {
        std::array<std::byte, 20 + maxOptionBytes> buf{};
        std::size_t const                          length = 20 + options.size();
        storeBigEndian<std::uint16_t>(buf, 0, localPort);
        storeBigEndian<std::uint16_t>(buf, 2, remotePort);
        storeBigEndian<std::uint32_t>(buf, 4, seq.value());
        storeBigEndian<std::uint32_t>(buf, 8, ack.value());
        buf[12] = static_cast<std::byte>((length / 4) << 4);
        buf[13] = static_cast<std::byte>(flags);
        storeBigEndian<std::uint16_t>(buf, 14, window);
        std::ranges::copy(options, std::span{buf}.subspan(20).begin());
        auto const          segment = std::span<std::byte const>{buf}.first(length);
        std::uint16_t const cs      = l4ChecksumIp(host().sourceFrom(local, dst),
                                                   dst,
                                                   std::to_underlying(IpProto::tcp),
                                                   segment);
        storeBigEndian<std::uint16_t>(buf, 16, cs);
        Dispatch const fate
          = l3().sendFrom(local, dst, std::to_underlying(IpProto::tcp), segment, now);
        if(!handedOn(fate)) { ++host().stats.tcpSegmentsRefused; }
        return fate;
    }

    // ---- timers / teardown -------------------------------------------------
    //
    // Arming, stopping and sampling the retransmission timer: TcpCongestion.hpp.

    bool poolFullReported_{false};

    // Tear a connection down at once. `tellPeer` sends <SEQ=SND.NXT><CTL=RST>
    // first, which RFC 9293 section 3.10.7 requires for an abort from
    // SYN-RECEIVED, ESTABLISHED, FIN-WAIT-1/2 and CLOSE-WAIT and forbids from
    // SYN-SENT, CLOSING, LAST-ACK and TIME-WAIT (nothing there to reset, or
    // the peer has already closed). The caller passes false when the abort
    // IS the peer's RST.
    //
    // An abort that sends nothing - keepalive give-up, the FIN_WAIT_2 timer
    // and retransmission exhaustion all used to just forget the connection -
    // leaves the peer a fully established socket until its own keepalive -
    // two hours on Linux - or its next write.
    void abort(Conn&          connection,
               time_point     now,
               bool           tellPeer,
               TcpCloseReason reason) {
        connection.closeReason = reason;
        if(tellPeer) {
            switch(connection.state) {
            case TcpState::synReceived:
            case TcpState::established:
            case TcpState::finWait1:
            case TcpState::finWait2:
            case TcpState::closeWait:   sendRstFor(connection, now); break;
            default:                    break;
            }
        }
        // The send queue and both reservations go back now, whoever holds the handle (TcpConnection::abortBuffers) -
        // after the reset above is numbered, which reads it (persisting). An orderly close leaves them to the
        // handle's release: its send queue is empty by then.
        connection.abortBuffers();
        connection.abortedFlag = true;
        toClosed(connection);
    }

    // The stateful reset: our SND.NXT, their RCV.NXT as the ACK so a peer
    // that validates it (RFC 5961) accepts it. SND.NXT as an acknowledgement
    // alone has it (sendAck): the highest number sent, SND.NXT itself while a
    // shut window is probed. A peer takes a reset only inside its window (RFC
    // 9293 section 3.10.7.4, first; RFC 5961 section 3.2), and after the
    // retransmission timer sent waiting octets from SND.UNA the stack's
    // SND.NXT lies behind what the peer took: a reset numbered there was
    // dropped, and the abort that was to end the peer's side left it open.
    // BSD's tcp_drop numbers it snd_max (tcp_output), Linux's
    // tcp_send_active_reset snd_nxt (tcp_acceptable_seq), which no
    // retransmission moves back.
    void sendRstFor(Conn const& connection,
                    time_point  now) {
        Seq const resetSeq = persisting(connection) ? connection.sndNxt : highestSent(connection);
        sendRawRst(connection.localIp(),
                   connection.remoteIp,
                   connection.localPort,
                   connection.remotePort,
                   resetSeq,
                   connection.rcvNxt,
                   tcp_flag::rst | tcp_flag::ack,
                   now);
    }

    void toClosed(Conn& connection) {
        connection.state      = TcpState::closed;
        connection.rtoRunning = false;
        ooo_.release(connection);
        // `used` means "an application handle exists for this slot", and the
        // application only ever receives one through accept(), which requires
        // the connection to have reached Established. An inbound connection
        // that dies before that - SYN-ACK retries exhausted, RST, an abandoned
        // half-open - therefore has no owner and nobody will ever release it.
        // Reclaiming it here is what stops such connections from leaking a
        // slot each: without this, a SYN flood permanently exhausts the
        // connection pool and the device silently stops answering SYNs until
        // it is rebooted.
        //
        // Connections that were accepted keep used == true so the slot cannot
        // be reused while the application still holds a handle to it.
        if(connection.isServer && !connection.accepted) { connection.used = false; }
        // rx is left intact so the app can still drain buffered data; the slot
        // is reclaimed by service() once the handle is released (used == false).
    }
};

}   // namespace Kvasir::Net

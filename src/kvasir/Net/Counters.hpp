#pragma once
#include "kvasir/Net/AssertMessage.hpp"
#include "kvasir/Net/CounterFields.hpp"

#include <array>
#include <cstdint>
#include <string_view>
#include <type_traits>

namespace Kvasir::Net {

// ---------------------------------------------------------------------------
// Stack metrics.
//
// A device in the field cannot be attached to a debugger, and a packet capture
// only shows what left the building - not why the stack decided to send it. On
// a link that loses packets by nature, the difference between "working" and
// "barely working" lives entirely in these numbers: two stacks can both move
// data while one retransmits a hundred times more than the other.
//
// Most of these earned their place by being the number that was missing while
// something was being debugged. Several were added after a bug that had NO
// counter at all - a receive queue advertising a window it could not honour,
// which dropped segments silently while every existing counter read zero and
// both ends retransmitted for ever. `tcp_rx_window_closed`, `tcp_rx_no_chunk`
// and `tcp_rx_short_accept` exist so that particular shape of fault can never
// be silent again.
//
// COMPILING THEM OUT. `Traits::metrics == false` makes every counter a no-op
// sink. `++stats.whatever` still compiles - so no call site needs a guard, and
// none of them has one - but it generates no code, reading one yields 0, and
// `for_each` visits nothing, so a metrics dump turns into an empty report
// rather than a compile error. The object then costs one (empty) byte per
// counter rather than four: the counters are members either way, which is what
// lets one member list serve both and is worth those bytes.
//
// The stack only ever increments. Reading is the application's business: log
// them periodically, dump them on request, push them over UDP, blink an LED.
// ---------------------------------------------------------------------------

namespace Detail {

    // The disabled counter. Every operation the stack performs on a counter is
    // valid on this and does nothing; it converts to 0 so that comparisons and
    // formatting still work in code that does not know it is disabled.
    struct NullCounter {
        constexpr NullCounter& operator++() { return *this; }

        constexpr NullCounter operator++(int) { return *this; }

        constexpr NullCounter& operator+=(std::uint32_t) { return *this; }

        constexpr operator std::uint32_t() const { return 0; }
    };

}   // namespace Detail

// Every counter is named exactly once, in the member list below, and described
// exactly once, in the table under it. Both specialisations and every visitor
// come from those two: adding a counter is two adjacent lines and cannot go out
// of sync with a dump. The third line is its `++` somewhere in the stack:
// tools/net_check_counters.py (a host check, ctest net_counters) fails a row that nothing increments.
//
// The switch is the member TYPE. `Traits::metrics == false` makes every counter
// a `NullCounter`, so `++stats.whatever` still compiles - no call site has a
// guard, and none of them needs one - but generates no code, and `for_each`
// visits nobody, so a metrics dump becomes an empty report rather than a
// compile error.
template<bool Enabled>
struct NetCountersT {
    static constexpr bool enabled = Enabled;

    // An ordinary counter when metrics are on, a no-op sink when they are off.
    using Counter = std::conditional_t<Enabled, std::uint32_t, Detail::NullCounter>;

    // link and IP
    [[no_unique_address]] Counter framesReceived{};
    [[no_unique_address]] Counter framesSent{};
    [[no_unique_address]] Counter framesDroppedMalformed{};
    [[no_unique_address]] Counter framesDroppedChecksum{};
    [[no_unique_address]] Counter framesDroppedNotForUs{};
    [[no_unique_address]] Counter framesDroppedMartian{};
    // An EtherType that is neither IPv4, ARP nor IPv6: LLDP, a VLAN tag, an 802.3 length field (spanning tree).
    [[no_unique_address]] Counter framesDroppedEtherType{};
    // A datagram for a protocol nothing here handles: an unknown one, AH or ESP (not implemented), IPv6's No
    // Next Header. IPv6 answers an unknown one with a Parameter Problem (RFC 8200 section 4).
    [[no_unique_address]] Counter ipUnknownProtocol{};
    // IPv6: a Routing header with segments left (this host routes no type: RFC 5095 section 3, RFC 8200 section
    // 4.4) or a Hop-by-Hop header not first (section 4.1); answered with a Parameter Problem.
    [[no_unique_address]] Counter ipv6ExtHeadersRefused{};
    // IPv4: a Loose or Strict Source and Record Route option (RFC 7126 sections 4.3.5, 4.4.5: drop).
    [[no_unique_address]] Counter ipv4SourceRouted{};
    // A fragment that arrived: refused (fragmentsDropped) or taken into a datagram being put together
    // (fragmentsHeld; the one that completes it goes on to its protocol instead). reassemblyEvictions counts
    // datagrams given up half-built for a newer one - an event, not the arriving fragment's outcome.
    [[no_unique_address]] Counter fragmentsDropped{};
    [[no_unique_address]] Counter fragmentsHeld{};
    [[no_unique_address]] Counter reassemblyEvictions{};
    // Half-built datagrams that were given up for another reason than a newer one: no fragment came in time (found
    // when the context is taken again - nothing looks before), or one came that contradicts the others.
    [[no_unique_address]] Counter reassemblyTimeouts{};
    [[no_unique_address]] Counter reassemblyAbandoned{};
    [[no_unique_address]] Counter fragmentsReassembled{};
    // What a protocol TOOK: a packet or message that passed its length, address and checksum checks, whatever the
    // protocol then did with it. With the drop counters above and UDP's and TCP's own, every frame in
    // framesReceived has exactly one outcome (outcomes(), below) - a frame that moves none of them was dropped
    // somewhere that says nothing.
    [[no_unique_address]] Counter arpReceived{};
    [[no_unique_address]] Counter icmpReceived{};
    [[no_unique_address]] Counter icmpv6Received{};
    [[no_unique_address]] Counter igmpReceived{};
    [[no_unique_address]] Counter packetPoolExhausted{};
    // How many times the DHCPv4 client has become bound. It is the only
    // observable proof that an address was RE-acquired rather than merely still
    // held: `ipv4` reads the same before and after a lease is lost and
    // recovered, so without this the whole expiry-and-recovery path is
    // invisible from outside the log.
    [[no_unique_address]] Counter dhcpLeasesAcquired{};
    [[no_unique_address]] Counter dhcpNaksReceived{};
    // What the DHCP client did not take: a reply that is not from a server's port, or not from the server that
    // was asked - and a lease that cannot be used (no usable address, mask and router in it). The server's side:
    // a client that asked when the pool had nothing left. And the time server's replies the SNTP client refused.
    [[no_unique_address]] Counter dhcpRepliesRejected{};
    [[no_unique_address]] Counter dhcpLeasesRefused{};
    [[no_unique_address]] Counter dhcpServerPoolExhausted{};
    [[no_unique_address]] Counter sntpRepliesRejected{};
    [[no_unique_address]] Counter dhcpDeclinesSent{};
    // An address that is not ours yet and whose probes - ARP's (RFC 5227 section 2.1.1) or duplicate address
    // detection's (RFC 4862 section 5.4.2) - the link did not take at once. They go on a later pass, and the address
    // waits for them: one here and still no address is a link that takes no frame. Once an address, however often it
    // is tried.
    [[no_unique_address]] Counter addressProbesRefused{};
    // The same for an address a DHCPv6 server assigned: its duplicate address detection found another node on it
    // (RFC 8415 section 18.2.8).
    [[no_unique_address]] Counter dhcpv6DeclinesSent{};
    // Another host seen using our IPv4 address (RFC 5227). IPv6 has had
    // Duplicate Address Detection since SLAAC landed; this is the v4 answer,
    // and it detects rather than relinquishes - see Arp.hpp.
    [[no_unique_address]] Counter ipv4AddressConflicts{};
    [[no_unique_address]] Counter dnsTruncatedReplies{};
    // What became of them (Dns.hpp, RFC 7766): the question asked again on a connection to that server, and
    // the times that brought no answer either - no connection, no reply in time, a reply that could not be used.
    [[no_unique_address]] Counter dnsTcpQueries{};
    [[no_unique_address]] Counter dnsTcpFailures{};
    // Replies the resolver did not take (Dns.hpp, onResponse): from somebody it did not ask, a question back,
    // to no question of ours - and those it could not read as far as it had to.
    [[no_unique_address]] Counter dnsRepliesRejected{};
    [[no_unique_address]] Counter dnsRepliesMalformed{};
    // The mDNS responder (Mdns.hpp): another host answered for our name, or with other data for it; the names
    // given up for it; the multicast answers held back by the one-a-second rule; and the messages sent to an
    // address of ours from off the link, not taken (RFC 6762 sections 5.5 and 11).
    [[no_unique_address]] Counter mdnsConflicts{};
    [[no_unique_address]] Counter mdnsRenames{};
    [[no_unique_address]] Counter mdnsAnswersLimited{};
    [[no_unique_address]] Counter mdnsOffLinkIgnored{};
    // The admin port's refusals (LineCommandServer.hpp), each a session reset unread: a source outside the
    // link-local ranges and the configured prefixes, a session over Traits::adminSessionRate, a wrong token.
    [[no_unique_address]] Counter adminSessionsRefused{};
    [[no_unique_address]] Counter adminSessionsRateLimited{};
    [[no_unique_address]] Counter adminTokenFailures{};

    // TCP - loss and recovery
    [[no_unique_address]] Counter tcpRetransmitTimeouts{};
    [[no_unique_address]] Counter tcpFastRetransmits{};
    [[no_unique_address]] Counter tcpDupAcks{};
    [[no_unique_address]] Counter tcpDelayedAcksSent{};
    [[no_unique_address]] Counter tcpSackRetransmits{};
    [[no_unique_address]] Counter tcpTimeoutRepairs{};
    // A timeout whose segment still waited behind the neighbour's resolution: not sent again beside it (Linux:
    // TCPSpuriousRtxHostQueues).
    [[no_unique_address]] Counter tcpRetransmitsStillParked{};
    // Spurious retransmissions (features.forwardRto, features.duplicateSack): timeouts and recoveries recognised as
    // needless and taken back, and duplicates reported to the peer and by it.
    [[no_unique_address]] Counter tcpSpuriousTimeouts{};
    [[no_unique_address]] Counter tcpSpuriousRecoveries{};
    [[no_unique_address]] Counter tcpDuplicatesReported{};
    [[no_unique_address]] Counter tcpDuplicatesHeardOf{};
    [[no_unique_address]] Counter tcpPawsDropped{};

    // TCP - receive path
    [[no_unique_address]] Counter tcpSegmentsReceived{};
    // Every segment that passed the address, checksum and header checks - with a connection, a half-open one, a
    // listener or none (tcpSegmentsReceived counts the ones whose data was taken).
    [[no_unique_address]] Counter tcpSegmentsChecked{};
    [[no_unique_address]] Counter tcpRxSegmentsKept{};
    [[no_unique_address]] Counter tcpRxSegmentsCopied{};
    // Of those copied, the ones that would have been kept, had keeping them not taken the frame slots out-of-order
    // parking leaves (TcpOutOfOrder::oooPoolReserve) - the answers' and the datagrams': the application is not
    // reading its connections, or its sockets.
    [[no_unique_address]] Counter tcpRxCopiedPoolReserve{};
    [[no_unique_address]] Counter tcpRxShortAccept{};
    // In-order data not taken into the ring yet because the data a SACK block reported behind it would not have
    // fitted whole: taken, the acknowledgement would have stopped at reported data (reneging). It waits parked at
    // rcvNxt for room for all (TcpOutOfOrder::storable).
    [[no_unique_address]] Counter tcpRxHeldBack{};
    // Held back no longer: the peer, told where rcvNxt was, sent the held octet again, and what fits went in although
    // the reported data behind it did not fit whole - the acknowledgement stops inside reported data rather than wait
    // for room that may never come (Tcp::processIncomingData).
    [[no_unique_address]] Counter tcpRxHoldAbandoned{};
    [[no_unique_address]] Counter tcpRxNoChunk{};
    [[no_unique_address]] Counter tcpRxWindowClosed{};
    [[no_unique_address]] Counter tcpWindowUpdatesSent{};
    [[no_unique_address]] Counter tcpOutOfOrderParked{};
    [[no_unique_address]] Counter tcpOutOfOrderDropped{};

    // TCP - send path
    [[no_unique_address]] Counter tcpSegmentsSent{};
    [[no_unique_address]] Counter tcpSendBackpressure{};
    [[no_unique_address]] Counter tcpSynAckDropped{};
    [[no_unique_address]] Counter tcpZeroWindowProbes{};
    [[no_unique_address]] Counter tcpNagleHeld{};
    [[no_unique_address]] Counter tcpCwndLimited{};
    [[no_unique_address]] Counter tcpSndWndHeld{};
    [[no_unique_address]] Counter tcpPathMtuReductions{};
    // Three timeouts in a row put the segment size on trial (black-hole detection, Tcp::suspectBlackHole).
    [[no_unique_address]] Counter tcpMssTrials{};
    // A full-size segment tried again after timeouts halved the segment size, and how often it got through.
    [[no_unique_address]] Counter tcpMssProbes{};
    [[no_unique_address]] Counter tcpMssRestored{};
    [[no_unique_address]] Counter tcpTimestampRttSamples{};

    // TCP - connections
    // A SYN that reached a listening port, answered or not: with
    // connections_accepted, connections_refused and syn_ack_dropped it says
    // whether a connection that never came up was ever asked for.
    [[no_unique_address]] Counter tcpSynsReceived{};
    // A SYN repeated while its handshake is in SYN-RECEIVED. One at the peer's ISN to a handshake in the listen
    // backlog draws the SYN-ACK again at once, one each tcpOutOfWindowAckInterval (tcpSynAcksRepeated); one at
    // another ISN, or one PAWS refuses (tcpPawsDropped), the ACK <SEQ=ISS+1><ACK=RCV.NXT> under the same limit -
    // held back, tcpOutOfWindowLimited.
    [[no_unique_address]] Counter tcpDuplicateSyns{};
    [[no_unique_address]] Counter tcpSynAcksRepeated{};
    [[no_unique_address]] Counter tcpConnectionsAccepted{};
    // Of the connections established, both ways, those whose receive queue the shared arena lent less than a full
    // segment: its other blocks hold what applications have not read, or reservations. Such a connection moves next to
    // nothing until one of the others is read or closes (TcpSizing::arenaFloorBlocks: two blocks for each connection
    // that must be able to arrive while the arena is held).
    [[no_unique_address]] Counter tcpOpenedShort{};
    // A handshake that completed while every connection slot was taken: its
    // ACK is dropped and the half-open kept, so a retransmission retries.
    [[no_unique_address]] Counter tcpConnectionsRefused{};
    // Connections refused, both ways, because the shared arena had no block to spare for either ring
    // (Tcp::arenaTakesOneMore): a peer's SYN waited for blocks in the listen backlog until it came again or its time
    // to do so was over, unanswered; the application's own open fails at once. Other connections hold the blocks:
    // octets nobody reads, or nobody acknowledges.
    [[no_unique_address]] Counter tcpArenaRefused{};
    // A half-open the full listen backlog dropped for a newer SYN.
    [[no_unique_address]] Counter tcpHalfOpenRecycled{};
    // A SYN dropped because the listen backlog was full of half-opens younger than tcpRtoMin
    // (TcpBacklog::take): its sender sends it again.
    [[no_unique_address]] Counter tcpSynsBacklogFull{};
    // TIME-WAIT: a RST that may not end it (RFC 1337), and a SYN that may not
    // reopen it because it is not provably newer (RFC 6191).
    [[no_unique_address]] Counter tcpTimeWaitRstIgnored{};
    [[no_unique_address]] Counter tcpTimeWaitSynDropped{};
    // A TIME-WAIT connection nobody holds, given up before its time because a new connection needed the slot.
    [[no_unique_address]] Counter tcpTimeWaitRecycled{};
    [[no_unique_address]] Counter tcpFinWait2Timeouts{};
    // A connection in FIN-WAIT-2 nobody holds, reset before its time because a new connection needed the slot.
    [[no_unique_address]] Counter tcpFinWait2Recycled{};
    // A connection of the service class nobody holds, its peer silent, reset for the next client of that class.
    [[no_unique_address]] Counter tcpSilentRecycled{};
    // Connections ended, and handshakes dropped, because the address they were opened on went (Tcp::followAddress):
    // the IPv4 address, or an IPv6 address that became invalid (RFC 4862 section 5.5.4).
    [[no_unique_address]] Counter tcpAddressLost{};
    [[no_unique_address]] Counter tcpKeepaliveProbes{};
    [[no_unique_address]] Counter tcpKeepaliveGiveups{};
    [[no_unique_address]] Counter tcpUserTimeouts{};
    [[no_unique_address]] Counter tcpCwndRestarts{};
    [[no_unique_address]] Counter tcpChallengeAcks{};
    [[no_unique_address]] Counter tcpResetsSent{};
    // Connections reset because the application let go with octets unread, or octets came after that (RFC 9293
    // section 3.6.1, SHLD-3), behind the answer if one was on the way. Each is one of tcpResetsSent too.
    [[no_unique_address]] Counter tcpUnreadResets{};
    // What TCP throws away, by reason. tcpSegmentsChecked counts every segment that passed its checksum; without
    // these a segment the stack then did not use moved nothing else.
    [[no_unique_address]] Counter tcpRxDuplicateSegments{};
    [[no_unique_address]] Counter tcpRxOutOfWindow{};
    [[no_unique_address]] Counter tcpRxEmptyOutOfWindow{};
    [[no_unique_address]] Counter tcpRxOverlapTrimmed{};
    [[no_unique_address]] Counter tcpRxFinOutOfOrder{};
    [[no_unique_address]] Counter tcpRxAfterFin{};
    [[no_unique_address]] Counter tcpBadAckDropped{};
    [[no_unique_address]] Counter tcpBadFlagsDropped{};
    // A segment from or to port 0, reserved (RFC 6335 section 6): no connection, handshake or listener has it, and
    // a reset or SYN-ACK in answer goes to port 0 (Tcp::noConnection).
    [[no_unique_address]] Counter tcpPortZeroDropped{};
    [[no_unique_address]] Counter tcpRstIgnored{};
    [[no_unique_address]] Counter tcpDroppedNoConnection{};
    [[no_unique_address]] Counter tcpResetsRateLimited{};
    [[no_unique_address]] Counter tcpChallengeAcksSkipped{};
    [[no_unique_address]] Counter tcpOutOfWindowLimited{};
    [[no_unique_address]] Counter tcpHalfOpenTimeouts{};
    [[no_unique_address]] Counter tcpPathMtuIgnored{};
    [[no_unique_address]] Counter tcpOutOfOrderEvicted{};
    [[no_unique_address]] Counter tcpSegmentsRefused{};
    // The tail loss probe (features.lossProbe, RFC 8985 section 7): probes sent, windows halved because one had
    // repaired a loss, and fast recoveries begun because the acknowledgement of one showed older data missing.
    [[no_unique_address]] Counter tcpLossProbes{};
    [[no_unique_address]] Counter tcpLossProbeRepairs{};
    [[no_unique_address]] Counter tcpLossProbeRecoveries{};
    // ... and by time: data below what the peer reported holding stood unacknowledged for a reordering window.
    [[no_unique_address]] Counter tcpRackRecoveries{};
    // ... and a hole sent a SECOND time within a recovery: what was sent after its retransmission arrived, it
    // did not (RFC 8985 figure 1, events 6-7).
    [[no_unique_address]] Counter tcpRackRetransmitsLost{};

    // UDP
    [[no_unique_address]] Counter udpDatagramsReceived{};
    [[no_unique_address]] Counter udpDroppedNoSocket{};
    [[no_unique_address]] Counter udpDroppedNoRoom{};
    // The pool at its reserve (PacketPool::receiveReserve, UdpDemux::makeRoom): a datagram dropped on arrival, no
    // other socket holding more than its own; and a queued one dropped to make room for another socket's. Either
    // moving means sockets the application does not read, or not often enough, hold the pool.
    [[no_unique_address]] Counter udpDroppedPoolReserve{};
    [[no_unique_address]] Counter udpEvicted{};
    [[no_unique_address]] Counter udpRxTruncated{};
    [[no_unique_address]] Counter udpSendRefused{};

    // ICMP errors (Destination Unreachable, Port), the one reply budget that had no accounting.
    // Sent: past the destination guard and the budget, taken by the link (or parked behind ARP/ND). Rate
    // limited: the budget (icmpErrorRate; RFC 1812 4.3.2.8, RFC 4443 2.4(f)) refused it. Per family: the two
    // paths have drifted apart before.
    [[no_unique_address]] Counter icmpErrorsSent{};
    [[no_unique_address]] Counter icmpErrorsRateLimited{};
    [[no_unique_address]] Counter icmpv6ErrorsSent{};
    [[no_unique_address]] Counter icmpv6ErrorsRateLimited{};
    // Echo requests that got no reply, and path-MTU reports that were not acted on: both went unsaid.
    [[no_unique_address]] Counter icmpEchoRateLimited{};
    [[no_unique_address]] Counter icmpEchoBroadcastIgnored{};
    [[no_unique_address]] Counter icmpv6EchoRateLimited{};
    // Echo replies: handed to the link, or refused by it. With these an echo that goes unanswered is somebody's:
    // the stack's (one of the counters above, the packet pool, or "unsent"), or - a reply was handed over - the
    // wire's and the peer's.
    [[no_unique_address]] Counter icmpEchoReplies{};
    [[no_unique_address]] Counter icmpEchoRepliesUnsent{};
    [[no_unique_address]] Counter icmpv6EchoReplies{};
    [[no_unique_address]] Counter icmpv6EchoRepliesUnsent{};
    [[no_unique_address]] Counter icmpPathMtuIgnored{};
    [[no_unique_address]] Counter icmpErrorsIgnored{};
    [[no_unique_address]] Counter tcpSackBlocksRejected{};
    [[no_unique_address]] Counter udpSocketsExhausted{};

    // neighbour discovery
    [[no_unique_address]] Counter neighborUnsolicitedIgnored{};
    // A group hardware address as a neighbour's own (an ARP sender field, an NDP link-layer option, or the frame's
    // source for want of one): not learned, not answered (NeighborCache::learn, RFC 1812 section 3.3.2).
    [[no_unique_address]] Counter neighborGroupMacRefused{};
    [[no_unique_address]] Counter neighborResolutionFailed{};
    // Neighbour unreachability detection (NeighborCache.hpp): the unicast probes sent to neighbours nothing had
    // confirmed, and the neighbours dropped because they answered none of them.
    [[no_unique_address]] Counter neighborProbesSent{};
    [[no_unique_address]] Counter neighborUnreachable{};
    // An ARP request / Neighbor Solicitation not sent: its address was asked for less than one retry interval
    // ago (RFC 1122 section 2.3.2.1, RFC 4861 section 7.2.2), or every record of a recent one is in use.
    [[no_unique_address]] Counter neighborSolicitsLimited{};
    // An ARP reply or a Neighbor Advertisement the driver did not take (its staging ring full), or there was no
    // packet for: lost, whoever asked asks again a second later. A question of ours is not: it goes on a later pass.
    [[no_unique_address]] Counter neighborAnswersRefused{};
    // A frame waiting for a neighbour's hardware address gave way to a newer one: every place was taken. Or it was
    // not parked at all: its packet would have been one of the pool's receive reserve (NeighborCache::mayPark).
    [[no_unique_address]] Counter neighborParkedDropped{};
    // A resolution releases every frame that waited for it at once - a whole flight, into a driver that may have
    // room for some of it.
    [[no_unique_address]] Counter neighborFlushDropped{};
    // A frame waiting for a neighbour's hardware address dropped because the address it leaves from went while it
    // waited - a lease over or refused, another one in its place, an IPv6 address invalid, the link lost
    // (NeighborCache::dropFromGoneSource, clear): released later, it left from an address no longer ours.
    [[no_unique_address]] Counter neighborParkedSourceGone{};
    // The same in the driver's staging ring: the address was taken from us while the frame waited for the link
    // (HostContext::dropStagedFromGoneSource). frames_sent has it: that counts what the ring took.
    [[no_unique_address]] Counter stagedSourceGone{};
    // A send to an off-link destination with no gateway/router configured.
    // Used to be an ARP request for 0.0.0.0 (an NS for ::) on the wire and a
    // parked frame burning a slot.
    [[no_unique_address]] Counter ipNoRoute{};
    // A frame not sent because no address of ours could be its source: no IPv4 address (before the first lease,
    // after a NAK or an expired one), or the IPv6 unspecified address where a datagram needs one of ours (RFC 1122
    // section 3.2.1.3; RFC 4862 section 5.4.2 and RFC 3590 keep :: for duplicate address detection and MLD). It
    // used to leave from 0.0.0.0 / ::. Per frame, as ipNoRoute: a datagram cut in fragments counts each.
    [[no_unique_address]] Counter ipNoSource{};
    // A Neighbor Discovery message (RS, RA, NS, NA, Redirect) that came in a packet with a Fragment header: RFC 6980
    // section 5, "MUST silently ignore".
    [[no_unique_address]] Counter ndFragmentedIgnored{};
    [[no_unique_address]] Counter ndHopLimitIgnored{};
    // A Neighbor Discovery message with an ICMP Code other than 0 (RFC 4861 sections 6.1.1, 6.1.2, 7.1.1, 7.1.2,
    // 8.1: "ICMP Code is 0"); a Neighbor Solicitation or Advertisement whose Target Address is a multicast address
    // (7.1.1, 7.1.2). Both "MUST silently discard".
    [[no_unique_address]] Counter ndCodeIgnored{};
    [[no_unique_address]] Counter ndTargetMulticast{};
    // A Neighbor Solicitation from a unicast source without the Source Link-Layer Address option: nothing learned
    // (section 7.2.3 creates or updates the entry from the option only); answered through the cache's entry for the
    // source, a unicast one behind a resolution of it if there is none.
    [[no_unique_address]] Counter ndNsNoSourceAddress{};
    // A Neighbor Solicitation for a target that is not one of our addresses (section 7.2.3, "MUST be silently
    // discarded"): neither answered nor learned from.
    [[no_unique_address]] Counter ndNsOtherHost{};
    // A Router Solicitation from a unicast source or a Router Advertisement without the Source Link-Layer Address
    // option: nothing learned (sections 6.2.6, 6.3.4 record the option's address; the Ethernet source is none).
    [[no_unique_address]] Counter ndRouterNoSourceAddress{};
    // A duplicate address probe (a solicitation from ::) not to a solicited-node group, or with the Source
    // Link-Layer Address option (section 7.1.1, "MUST silently discard").
    [[no_unique_address]] Counter ndDadNotSolicitedNode{};
    [[no_unique_address]] Counter ndDadWithSourceAddress{};
    // Our own duplicate address probe, come back (RFC 7527 section 4.2, "MUST drop"): there is a loop on the link.
    [[no_unique_address]] Counter ndDadOwnProbe{};
    // A Neighbor Discovery message with an option of length zero (section 4.6, "MUST silently discard").
    [[no_unique_address]] Counter ndOptionZeroLength{};
    // What else of neighbour discovery is dropped (Icmpv6.hpp): a router advertisement that is not from a
    // link-local address; a message or an option too short for its type, or an option running past the message's
    // end (Linux v6.12 ndisc_parse_options drops it too); a prefix option that cannot be used
    // (not /64, the link-local or a multicast prefix, preferred beyond valid); and a prefix or an address the
    // tables had no room for (Slaac.hpp).
    [[no_unique_address]] Counter ndRaRejected{};
    [[no_unique_address]] Counter ndMalformed{};
    // A Neighbor Advertisement to a group with the Solicited flag set: RFC 4861 section 7.1.2, "MUST silently
    // discard". One without the Target Link-Layer Address option for an address the cache does not hold (an
    // INCOMPLETE entry, section 7.2.5 "SHOULD silently discard"; or none): it names no address to resolve to.
    [[no_unique_address]] Counter ndNaSolicitedToGroup{};
    [[no_unique_address]] Counter ndNaNoTargetAddress{};
    [[no_unique_address]] Counter slaacPrefixesIgnored{};
    [[no_unique_address]] Counter slaacNoRoom{};

    // the silent-link watch (LinkSilence.hpp): frames out, nothing in for Traits::linkSilence - the neighbour heard
    // from last asked, and when that goes unanswered the driver restarted
    [[no_unique_address]] Counter linkSilenceProbes{};
    [[no_unique_address]] Counter linkSilentRestarts{};

    // the driver said the station reaches its network another way (a wireless station that roamed): the stack
    // announced its addresses and groups again and asked about its lease (NetStack::attachmentChanged)
    [[no_unique_address]] Counter attachmentChanges{};

    static constexpr auto fields() {
        using F = CounterField<NetCountersT, Counter>;
        return std::array{
          F{             "frames_received",&NetCountersT::framesReceived,"frames handed up by the driver"                                                                              },
          F{                 "frames_sent",         &NetCountersT::framesSent,                                  "frames handed to the driver"},
          F{    "frames_dropped_malformed",
            &NetCountersT::framesDroppedMalformed,
            "too short, bad version, bad IHL, bad IPv4 option length"                                                                        },
          F{     "frames_dropped_checksum",
            &NetCountersT::framesDroppedChecksum,
            "header or L4 checksum mismatch"                                                                                                 },
          F{   "frames_dropped_not_for_us",
            &NetCountersT::framesDroppedNotForUs,
            "not addressed to this host"                                                                                                     },
          F{      "frames_dropped_martian",
            &NetCountersT::framesDroppedMartian,
            "impossible source address"                                                                                                      },
          F{    "frames_dropped_ethertype",
            &NetCountersT::framesDroppedEtherType,
            "an EtherType other than IPv4, ARP and IPv6"                                                                                     },
          F{         "ip_unknown_protocol",
            &NetCountersT::ipUnknownProtocol,
            "a protocol / next header nothing here takes (AH, ESP, No Next Header too)"                                                      },
          F{    "ipv6_ext_headers_refused",
            &NetCountersT::ipv6ExtHeadersRefused,
            "a Routing header with segments left, a Hop-by-Hop header not first"                                                             },
          F{          "ipv4_source_routed",
            &NetCountersT::ipv4SourceRouted,
            "an LSRR / SSRR option: dropped (RFC 7126 4.3.5, 4.4.5)"                                                                         },
          F{           "fragments_dropped",
            &NetCountersT::fragmentsDropped,
            "a fragment refused: oversized, overlapping, empty, no context"                                                                  },
          F{              "fragments_held",
            &NetCountersT::fragmentsHeld,
            "a fragment taken into a datagram being put together"                                                                            },
          F{        "reassembly_evictions",
            &NetCountersT::reassemblyEvictions,
            "a half-built datagram given up for a newer one"                                                                                 },
          F{         "reassembly_timeouts",
            &NetCountersT::reassemblyTimeouts,
            "datagrams given up half-built: a fragment never came in time"                                                                   },
          F{        "reassembly_abandoned",
            &NetCountersT::reassemblyAbandoned,
            "datagrams given up half-built: a fragment contradicted the others"                                                              },
          F{       "fragments_reassembled",
            &NetCountersT::fragmentsReassembled,
            "datagrams completed from fragments"                                                                                             },
          F{                "arp_received",
            &NetCountersT::arpReceived,
            "ARP packets that passed the format checks"                                                                                      },
          F{               "icmp_received",
            &NetCountersT::icmpReceived,
            "ICMP messages that passed length and checksum"                                                                                  },
          F{             "icmpv6_received",
            &NetCountersT::icmpv6Received,
            "ICMPv6 messages that passed length and checksum"                                                                                },
          F{               "igmp_received",
            &NetCountersT::igmpReceived,
            "IGMP messages that passed length and checksum"                                                                                  },
          F{       "packet_pool_exhausted",
            &NetCountersT::packetPoolExhausted,
            "no buffer free when one was needed"                                                                                             },
          F{        "dhcp_leases_acquired",
            &NetCountersT::dhcpLeasesAcquired,
            "times the DHCPv4 client became bound"                                                                                           },
          F{          "dhcp_naks_received",
            &NetCountersT::dhcpNaksReceived,
            "a server withdrew our address (back to DISCOVER)"                                                                               },
          F{       "dhcp_replies_rejected",
            &NetCountersT::dhcpRepliesRejected,
            "DHCP replies not taken: not from a server's port, or not the server asked"                                                      },
          F{         "dhcp_leases_refused",
            &NetCountersT::dhcpLeasesRefused,
            "DHCP leases without a usable address and mask, or over unused"                                                                  },
          F{  "dhcp_server_pool_exhausted",
            &NetCountersT::dhcpServerPoolExhausted,
            "DHCP server: a client asked and the pool had no address left"                                                                   },
          F{       "sntp_replies_rejected",
            &NetCountersT::sntpRepliesRejected,
            "SNTP replies not taken as a time sample"                                                                                        },
          F{      "address_probes_refused",
            &NetCountersT::addressProbesRefused,
            "address whose ARP probe / DAD solicitation the link refused: it waits"                                                          },
          F{          "dhcp_declines_sent",
            &NetCountersT::dhcpDeclinesSent,
            "offered address was already in use on the link"                                                                                 },
          F{        "dhcpv6_declines_sent",
            &NetCountersT::dhcpv6DeclinesSent,
            "assigned IPv6 address was already in use on the link"                                                                           },
          F{      "ipv4_address_conflicts",
            &NetCountersT::ipv4AddressConflicts,
            "another host seen using our IPv4 address"                                                                                       },
          F{       "dns_truncated_replies",
            &NetCountersT::dnsTruncatedReplies,
            "DNS replies with the TC bit set: records unused, asked again over TCP"                                                          },
          F{             "dns_tcp_queries",
            &NetCountersT::dnsTcpQueries,
            "DNS questions asked over TCP after a truncated reply"                                                                           },
          F{            "dns_tcp_failures",
            &NetCountersT::dnsTcpFailures,
            "DNS over TCP without a usable answer: the lookup ends as truncated"                                                             },
          F{        "dns_replies_rejected",
            &NetCountersT::dnsRepliesRejected,
            "DNS replies not taken: not from a server asked, or to no question of ours"                                                      },
          F{       "dns_replies_malformed",
            &NetCountersT::dnsRepliesMalformed,
            "DNS replies that could not be read as far as the answer"                                                                        },
          F{              "mdns_conflicts",
            &NetCountersT::mdnsConflicts,
            "mDNS: another host answered for our name, or with other data for it"                                                            },
          F{                "mdns_renames",
            &NetCountersT::mdnsRenames,
            "mDNS: a name given up for the next one after a lost probe"                                                                      },
          F{        "mdns_answers_limited",
            &NetCountersT::mdnsAnswersLimited,
            "mDNS multicast answers held back: one a second"                                                                                 },
          F{       "mdns_off_link_ignored",
            &NetCountersT::mdnsOffLinkIgnored,
            "mDNS messages sent to us from off the link, not taken"                                                                          },
          F{      "admin_sessions_refused",
            &NetCountersT::adminSessionsRefused,
            "admin sessions reset: source not link-local, not in a configured prefix"                                                        },
          F{ "admin_sessions_rate_limited",
            &NetCountersT::adminSessionsRateLimited,
            "admin sessions reset: over Traits::adminSessionRate"                                                                            },
          F{        "admin_token_failures",
            &NetCountersT::adminTokenFailures,
            "admin sessions reset: wrong or missing token"                                                                                   },
          F{     "tcp_retransmit_timeouts",
            &NetCountersT::tcpRetransmitTimeouts,
            "a full RTO elapsed: the expensive kind"                                                                                         },
          F{        "tcp_fast_retransmits",
            &NetCountersT::tcpFastRetransmits,
            "recovered from duplicate ACKs: the cheap kind"                                                                                  },
          F{                "tcp_dup_acks",
            &NetCountersT::tcpDupAcks,
            "duplicate ACKs received (RFC 5681, all five conditions)"                                                                        },
          F{       "tcp_delayed_acks_sent",
            &NetCountersT::tcpDelayedAcksSent,
            "ACKs that waited out the delay timer, or for room in the staging ring "
            "(txStagingReserve)"                                                                                                             },
          F{        "tcp_sack_retransmits",
            &NetCountersT::tcpSackRetransmits,
            "holes repaired from the scoreboard"                                                                                             },
          F{         "tcp_timeout_repairs",
            &NetCountersT::tcpTimeoutRepairs,
            "segments sent again behind a timeout's first, in slow start (RFC 5681 s3.1)"                                                    },
          F{"tcp_retransmits_still_parked",
            &NetCountersT::tcpRetransmitsStillParked,
            "timeouts whose segment still waited for the neighbour: not sent beside it"                                                      },
          F{       "tcp_spurious_timeouts",
            &NetCountersT::tcpSpuriousTimeouts,
            "timeouts a delay caused, taken back (RFC 5682)"                                                                                 },
          F{     "tcp_spurious_recoveries",
            &NetCountersT::tcpSpuriousRecoveries,
            "recoveries all of whose retransmissions arrived twice, taken back (RFC 3708)"                                                   },
          F{     "tcp_duplicates_reported",
            &NetCountersT::tcpDuplicatesReported,
            "segments that arrived twice, reported to the peer (RFC 2883)"                                                                   },
          F{     "tcp_duplicates_heard_of",
            &NetCountersT::tcpDuplicatesHeardOf,
            "peer reports of a segment that arrived twice (RFC 2883)"                                                                        },
          F{            "tcp_paws_dropped",
            &NetCountersT::tcpPawsDropped,
            "TSval went back (RFC 7323 s5), handshakes too; established: old pure ACK unanswered"                                            },
          F{       "tcp_segments_received",
            &NetCountersT::tcpSegmentsReceived,
            "in-window data segments accepted"                                                                                               },
          F{        "tcp_segments_checked",
            &NetCountersT::tcpSegmentsChecked,
            "segments that passed address, checksum and header checks"                                                                       },
          F{        "tcp_rx_segments_kept",  &NetCountersT::tcpRxSegmentsKept,                                      "received without a copy"},
          F{      "tcp_rx_segments_copied",
            &NetCountersT::tcpRxSegmentsCopied,
            "copied into the receive queue"                                                                                                  },
          F{  "tcp_rx_copied_pool_reserve",
            &NetCountersT::tcpRxCopiedPoolReserve,
            "copied, not kept in their packets: the pool was at its reserve"                                                                 },
          F{         "tcp_rx_short_accept",
            &NetCountersT::tcpRxShortAccept,
            "queue took LESS than the segment offered"                                                                                       },
          F{            "tcp_rx_held_back",
            &NetCountersT::tcpRxHeldBack,
            "in-order data held back: SACKed data behind it did not fit whole"                                                               },
          F{       "tcp_rx_hold_abandoned",
            &NetCountersT::tcpRxHoldAbandoned,
            "held-back data sent again by the peer: what fits taken, into SACKed data"                                                       },
          F{             "tcp_rx_no_chunk",
            &NetCountersT::tcpRxNoChunk,
            "queue had no slot left to describe more bytes"                                                                                  },
          F{        "tcp_rx_window_closed",  &NetCountersT::tcpRxWindowClosed,                                     "advertised a zero window"},
          F{     "tcp_window_updates_sent",
            &NetCountersT::tcpWindowUpdatesSent,
            "window reopened and the peer was told"                                                                                          },
          F{     "tcp_out_of_order_parked",
            &NetCountersT::tcpOutOfOrderParked,
            "segments held while a hole was repaired"                                                                                        },
          F{    "tcp_out_of_order_dropped",
            &NetCountersT::tcpOutOfOrderDropped,
            "... and those there was no room for"                                                                                            },
          F{           "tcp_segments_sent",
            &NetCountersT::tcpSegmentsSent,
            "data segments transmitted, retransmits included"                                                                                },
          F{       "tcp_send_backpressure",
            &NetCountersT::tcpSendBackpressure,
            "new data held back: the driver would not take the frame, or its staging ring keeps "
            "its last ones (txStagingReserve)"                                                                                               },
          F{         "tcp_syn_ack_dropped",
            &NetCountersT::tcpSynAckDropped,
            "SYN-ACK lost to backpressure: a connection that never establishes"                                                              },
          F{      "tcp_zero_window_probes",
            &NetCountersT::tcpZeroWindowProbes,
            "peer had no room; not a failure"                                                                                                },
          F{              "tcp_nagle_held",
            &NetCountersT::tcpNagleHeld,
            "partial segment held back: DATA-limited (real Nagle)"                                                                           },
          F{            "tcp_cwnd_limited",
            &NetCountersT::tcpCwndLimited,
            "send stopped by the congestion window, not by the peer"                                                                         },
          F{            "tcp_snd_wnd_held",
            &NetCountersT::tcpSndWndHeld,
            "segment the peer's window cuts below half a segment held back (RFC 9293 3.8.6.2.1)"                                             },
          F{     "tcp_path_mtu_reductions",
            &NetCountersT::tcpPathMtuReductions,
            "segment size cut: a router said it was too big, or black-hole detection found it"                                               },
          F{              "tcp_mss_trials",
            &NetCountersT::tcpMssTrials,
            "three timeouts in a row: what goes again is halved until the full size is tried"                                                },
          F{              "tcp_mss_probes",
            &NetCountersT::tcpMssProbes,
            "a full-size segment tried again after timeouts halved the segment size"                                                         },
          F{            "tcp_mss_restored",
            &NetCountersT::tcpMssRestored,
            "that full-size segment was acknowledged: the segment size is back"                                                              },
          F{   "tcp_timestamp_rtt_samples",
            &NetCountersT::tcpTimestampRttSamples,
            "round trips measured from TSecr"                                                                                                },
          F{           "tcp_syns_received",
            &NetCountersT::tcpSynsReceived,
            "SYNs that reached a listening port"                                                                                             },
          F{          "tcp_duplicate_syns",
            &NetCountersT::tcpDuplicateSyns,
            "SYN repeated during SYN-RECEIVED"                                                                                               },
          F{       "tcp_syn_acks_repeated",
            &NetCountersT::tcpSynAcksRepeated,
            "SYN-ACKs sent again at once: the peer repeated its SYN to a handshake in the backlog"                                           },
          F{    "tcp_connections_accepted",
            &NetCountersT::tcpConnectionsAccepted,
            "inbound connections established"                                                                                                },
          F{            "tcp_opened_short",
            &NetCountersT::tcpOpenedShort,
            "established with less than a segment of receive room: the arena was held"                                                       },
          F{     "tcp_connections_refused",
            &NetCountersT::tcpConnectionsRefused,
            "handshakes completed into a full connection pool (ACK dropped)"                                                                 },
          F{           "tcp_arena_refused",
            &NetCountersT::tcpArenaRefused,
            "connections refused: the shared arena had no block to spare for either ring"                                                    },
          F{      "tcp_half_open_recycled",
            &NetCountersT::tcpHalfOpenRecycled,
            "half-opens dropped from a full listen backlog for a newer SYN"                                                                  },
          F{       "tcp_syns_backlog_full",
            &NetCountersT::tcpSynsBacklogFull,
            "SYNs dropped: the backlog was full of handshakes younger than the shortest RTO"                                                 },
          F{   "tcp_time_wait_rst_ignored",
            &NetCountersT::tcpTimeWaitRstIgnored,
            "RSTs that may not end TIME-WAIT (RFC 1337)"                                                                                     },
          F{   "tcp_time_wait_syn_dropped",
            &NetCountersT::tcpTimeWaitSynDropped,
            "SYNs not provably newer than the TIME-WAIT incarnation (RFC 6191)"                                                              },
          F{      "tcp_time_wait_recycled",
            &NetCountersT::tcpTimeWaitRecycled,
            "TIME-WAIT connections given up early: a new one needed the slot"                                                                },
          F{      "tcp_fin_wait2_timeouts",
            &NetCountersT::tcpFinWait2Timeouts,
            "FINs of ours acknowledged and none from the peer within tcpFinWait2"                                                            },
          F{      "tcp_fin_wait2_recycled",
            &NetCountersT::tcpFinWait2Recycled,
            "released FIN-WAIT-2 connections reset early: a new one needed the slot"                                                         },
          F{         "tcp_silent_recycled",
            &NetCountersT::tcpSilentRecycled,
            "released service connections with a silent peer reset early: the class's next client "
            "needed the slot"                                                                                                                },
          F{            "tcp_address_lost",
            &NetCountersT::tcpAddressLost,
            "connections ended: the address they were opened on went"                                                                        },
          F{        "tcp_keepalive_probes", &NetCountersT::tcpKeepaliveProbes,                                             "idle probes sent"},
          F{       "tcp_keepalive_giveups",
            &NetCountersT::tcpKeepaliveGiveups,
            "peer stopped answering entirely"                                                                                                },
          F{           "tcp_user_timeouts",
            &NetCountersT::tcpUserTimeouts,
            "data undeliverable for tcpUserTimeout (RFC 9293 3.8.3)"                                                                         },
          F{           "tcp_cwnd_restarts",
            &NetCountersT::tcpCwndRestarts,
            "cwnd reset to IW after an idle RTO (RFC 5681 4.1)"                                                                              },
          F{          "tcp_challenge_acks",
            &NetCountersT::tcpChallengeAcks,
            "sent for suspicious segments: a RST in the window, a SYN, a bad ACK (RFC 5961)"                                                 },
          F{             "tcp_resets_sent",      &NetCountersT::tcpResetsSent,                                                 "RSTs emitted"},
          F{           "tcp_unread_resets",
            &NetCountersT::tcpUnreadResets,
            "connections let go with octets unread, or sent more after it: reset (RFC 9293 3.6.1)"                                           },
          F{   "tcp_rx_duplicate_segments",
            &NetCountersT::tcpRxDuplicateSegments,
            "data segments that held nothing new: all of it was received before"                                                             },
          F{        "tcp_rx_out_of_window",
            &NetCountersT::tcpRxOutOfWindow,
            "data segments beyond the window offered, or into a shut one"                                                                    },
          F{  "tcp_rx_empty_out_of_window",
            &NetCountersT::tcpRxEmptyOutOfWindow,
            "segments without data outside the window (a keepalive, a FIN again): answered"                                                  },
          F{      "tcp_rx_overlap_trimmed",
            &NetCountersT::tcpRxOverlapTrimmed,
            "data segments whose beginning was received before (it is cut off)"                                                              },
          F{     "tcp_rx_fin_out_of_order",
            &NetCountersT::tcpRxFinOutOfOrder,
            "FINs ahead of data still missing: kept if a parked block ends there, else sent again"                                           },
          F{            "tcp_rx_after_fin",
            &NetCountersT::tcpRxAfterFin,
            "segments behind the peer's FIN: data (parked ones too), or a FIN past it"                                                       },
          F{         "tcp_bad_ack_dropped",
            &NetCountersT::tcpBadAckDropped,
            "segments dropped: they acknowledge data never sent, or long gone (SYN-SENT: reset)"                                             },
          F{       "tcp_bad_flags_dropped",
            &NetCountersT::tcpBadFlagsDropped,
            "segments whose flags no state accepts (SYN+FIN, none, no ACK)"                                                                  },
          F{       "tcp_port_zero_dropped",
            &NetCountersT::tcpPortZeroDropped,
            "segments from or to port 0: never answered"                                                                                     },
          F{             "tcp_rst_ignored",
            &NetCountersT::tcpRstIgnored,
            "RSTs not obeyed: outside the window, or not for the SYN we sent"                                                                },
          F{   "tcp_dropped_no_connection",
            &NetCountersT::tcpDroppedNoConnection,
            "segments for no connection, no handshake and no listener"                                                                       },
          F{     "tcp_resets_rate_limited",
            &NetCountersT::tcpResetsRateLimited,
            "RSTs not sent (no connection, bad ACK in SYN-SENT): the budget was spent"                                                       },
          F{  "tcp_challenge_acks_skipped",
            &NetCountersT::tcpChallengeAcksSkipped,
            "challenge ACKs not sent: the connection (or handshake) answered one within "
            "tcpOutOfWindowAckInterval"                                                                                                      },
          F{   "tcp_out_of_window_limited",
            &NetCountersT::tcpOutOfWindowLimited,
            "ACKs for empty segments (or SYNs) outside the window or refused by PAWS, or SYN-ACKs "
            "for a SYN repeated, not sent: likewise"                                                                                         },
          F{      "tcp_half_open_timeouts",
            &NetCountersT::tcpHalfOpenTimeouts,
            "handshakes given up: our SYN-ACK was never acknowledged"                                                                        },
          F{        "tcp_path_mtu_ignored",
            &NetCountersT::tcpPathMtuIgnored,
            "path-MTU reports that changed nothing (stale, forged, no smaller)"                                                              },
          F{    "tcp_out_of_order_evicted",
            &NetCountersT::tcpOutOfOrderEvicted,
            "parked segments not yet reported, given up for a nearer one"                                                                    },
          F{        "tcp_segments_refused",
            &NetCountersT::tcpSegmentsRefused,
            "segments IP did not take (packet, route, room); one parked for its neighbour is sent"                                           },
          F{             "tcp_loss_probes",
            &NetCountersT::tcpLossProbes,
            "tail loss probes sent: the last segment again after two round trips"                                                            },
          F{      "tcp_loss_probe_repairs",
            &NetCountersT::tcpLossProbeRepairs,
            "windows halved behind a probe: nobody said that both copies arrived"                                                            },
          F{   "tcp_loss_probe_recoveries",
            &NetCountersT::tcpLossProbeRecoveries,
            "fast recoveries begun by a probe's ACK: older data was missing"                                                                 },
          F{         "tcp_rack_recoveries",
            &NetCountersT::tcpRackRecoveries,
            "fast recoveries begun by time: a hole stood a reordering window"                                                                },
          F{   "tcp_rack_retransmits_lost",
            &NetCountersT::tcpRackRetransmitsLost,
            "holes sent a second time in a recovery: their retransmission was lost too"                                                      },
          F{      "udp_datagrams_received",
            &NetCountersT::udpDatagramsReceived,
            "delivered to a bound socket"                                                                                                    },
          F{       "udp_dropped_no_socket",
            &NetCountersT::udpDroppedNoSocket,
            "nothing bound to that port"                                                                                                     },
          F{         "udp_dropped_no_room",   &NetCountersT::udpDroppedNoRoom,                                            "socket queue full"},
          F{    "udp_dropped_pool_reserve",
            &NetCountersT::udpDroppedPoolReserve,
            "the pool at its reserve, and no other socket held more"                                                                         },
          F{                 "udp_evicted",
            &NetCountersT::udpEvicted,
            "queued, given up: for a socket holding fewer (pool reserve), or link lost"                                                      },
          F{            "udp_rx_truncated",
            &NetCountersT::udpRxTruncated,
            "datagrams longer than the reader's buffer: the tail was cut off"                                                                },
          F{            "udp_send_refused",
            &NetCountersT::udpSendRefused,
            "datagrams IP did not take (route, room); one parked for its neighbour is sent"                                                  },
          F{            "icmp_errors_sent",     &NetCountersT::icmpErrorsSent,                                  "ICMP Port Unreachables sent"},
          F{    "icmp_errors_rate_limited",
            &NetCountersT::icmpErrorsRateLimited,
            "ICMP errors the error budget refused"                                                                                           },
          F{          "icmpv6_errors_sent",
            &NetCountersT::icmpv6ErrorsSent,
            "ICMPv6 Port Unreachables and Parameter Problems sent"                                                                           },
          F{  "icmpv6_errors_rate_limited",
            &NetCountersT::icmpv6ErrorsRateLimited,
            "ICMPv6 errors the error budget refused"                                                                                         },
          F{      "icmp_echo_rate_limited",
            &NetCountersT::icmpEchoRateLimited,
            "IPv4 echo requests not answered: the reply budget was spent"                                                                    },
          F{ "icmp_echo_broadcast_ignored",
            &NetCountersT::icmpEchoBroadcastIgnored,
            "IPv4 echo requests to a broadcast or group address: not answered"                                                               },
          F{    "icmpv6_echo_rate_limited",
            &NetCountersT::icmpv6EchoRateLimited,
            "IPv6 echo requests not answered: the reply budget was spent"                                                                    },
          F{           "icmp_echo_replies",
            &NetCountersT::icmpEchoReplies,
            "IPv4 echo replies handed to the link, or parked for its neighbour"                                                              },
          F{    "icmp_echo_replies_unsent",
            &NetCountersT::icmpEchoRepliesUnsent,
            "IPv4 echo replies the link did not take"                                                                                        },
          F{         "icmpv6_echo_replies",
            &NetCountersT::icmpv6EchoReplies,
            "IPv6 echo replies handed to the link, or parked for its neighbour"                                                              },
          F{  "icmpv6_echo_replies_unsent",
            &NetCountersT::icmpv6EchoRepliesUnsent,
            "IPv6 echo replies the link did not take"                                                                                        },
          F{       "icmp_path_mtu_ignored",
            &NetCountersT::icmpPathMtuIgnored,
            "path-MTU reports not acted on: not about our traffic, short, budget"                                                            },
          F{         "icmp_errors_ignored",
            &NetCountersT::icmpErrorsIgnored,
            "hard ICMP errors for no open of ours, or over the budget"                                                                       },
          F{    "tcp_sack_blocks_rejected",
            &NetCountersT::tcpSackBlocksRejected,
            "SACK blocks for data never sent"                                                                                                },
          F{       "udp_sockets_exhausted",
            &NetCountersT::udpSocketsExhausted,
            "a UDP socket asked for and none free (Traits::udpSockets)"                                                                      },
          F{"neighbor_unsolicited_ignored",
            &NetCountersT::neighborUnsolicitedIgnored,
            "refused cache create/move"                                                                                                      },
          F{  "neighbor_group_mac_refused",
            &NetCountersT::neighborGroupMacRefused,
            "ARP/NDP naming a group hardware address as its own: not learned"                                                                },
          F{  "neighbor_resolution_failed",
            &NetCountersT::neighborResolutionFailed,
            "gave up resolving a next hop"                                                                                                   },
          F{        "neighbor_probes_sent",
            &NetCountersT::neighborProbesSent,
            "unicast probes to a neighbour nothing had confirmed"                                                                            },
          F{        "neighbor_unreachable",
            &NetCountersT::neighborUnreachable,
            "neighbours dropped: no answer to the probes"                                                                                    },
          F{     "neighbor_parked_dropped",
            &NetCountersT::neighborParkedDropped,
            "a frame waiting for a neighbour's address gave way to a newer one"                                                              },
          F{      "neighbor_flush_dropped",
            &NetCountersT::neighborFlushDropped,
            "a frame a resolution released, and the driver had no room for"                                                                  },
          F{ "neighbor_parked_source_gone",
            &NetCountersT::neighborParkedSourceGone,
            "a frame waiting for a neighbour dropped: the address it leaves from went"                                                       },
          F{          "staged_source_gone",
            &NetCountersT::stagedSourceGone,
            "a frame waiting for the link dropped: the address it leaves from went"                                                          },
          F{   "neighbor_solicits_limited",
            &NetCountersT::neighborSolicitsLimited,
            "ARP request / NS held back: one per address per retry interval"                                                                 },
          F{    "neighbor_answers_refused",
            &NetCountersT::neighborAnswersRefused,
            "ARP reply / NA lost: the driver's staging ring full, or no packet"                                                              },
          F{       "nd_fragmented_ignored",
            &NetCountersT::ndFragmentedIgnored,
            "ND message in a packet with a Fragment header, ignored (RFC 6980 5)"                                                            },
          F{        "nd_hop_limit_ignored",
            &NetCountersT::ndHopLimitIgnored,
            "ND messages with a hop limit other than 255: not from this link"                                                                },
          F{             "nd_code_ignored",
            &NetCountersT::ndCodeIgnored,
            "ND messages with an ICMP code other than 0 (RFC 4861 7.1.1)"                                                                    },
          F{         "nd_target_multicast",
            &NetCountersT::ndTargetMulticast,
            "NS / NA for a multicast target address, discarded (RFC 4861 7.1.1, 7.1.2)"                                                      },
          F{     "nd_ns_no_source_address",
            &NetCountersT::ndNsNoSourceAddress,
            "NS without the sender's link-layer address: nothing learned (RFC 4861 7.2.3)"                                                   },
          F{            "nd_ns_other_host",
            &NetCountersT::ndNsOtherHost,
            "NS for a target not ours: not answered, nothing learned (RFC 4861 7.2.3)"                                                       },
          F{ "nd_router_no_source_address",
            &NetCountersT::ndRouterNoSourceAddress,
            "RS / RA without a source link-layer address: nothing learned (RFC 4861 6.2.6, 6.3.4)"                                           },
          F{   "nd_dad_not_solicited_node",
            &NetCountersT::ndDadNotSolicitedNode,
            "duplicate address probes (NS from ::) not to a solicited-node group (RFC 4861 7.1.1)"                                           },
          F{  "nd_dad_with_source_address",
            &NetCountersT::ndDadWithSourceAddress,
            "duplicate address probes (NS from ::) naming a link-layer address (RFC 4861 7.1.1)"                                             },
          F{            "nd_dad_own_probe",
            &NetCountersT::ndDadOwnProbe,
            "our own duplicate address probes come back over a loop (RFC 7527 4.2)"                                                          },
          F{       "nd_option_zero_length",
            &NetCountersT::ndOptionZeroLength,
            "ND messages with an option of length zero (RFC 4861 4.6)"                                                                       },
          F{              "nd_ra_rejected",
            &NetCountersT::ndRaRejected,
            "router advertisements not from a link-local address"                                                                            },
          F{                "nd_malformed",
            &NetCountersT::ndMalformed,
            "neighbour discovery messages or options too short for their type, or an option past "
            "the message end"                                                                                                                },
          F{    "nd_na_solicited_to_group",
            &NetCountersT::ndNaSolicitedToGroup,
            "neighbour advertisements to a group with the Solicited flag set (RFC 4861 7.1.2)"                                               },
          F{     "nd_na_no_target_address",
            &NetCountersT::ndNaNoTargetAddress,
            "neighbour advertisements without the target's address, for an unresolved neighbour"                                             },
          F{      "slaac_prefixes_ignored",
            &NetCountersT::slaacPrefixesIgnored,
            "prefix options not usable: length, scope, or preferred beyond valid"                                                            },
          F{               "slaac_no_room",
            &NetCountersT::slaacNoRoom,
            "advertised prefixes or addresses the tables had no room for"                                                                    },
          F{         "link_silence_probes",
            &NetCountersT::linkSilenceProbes,
            "frames out, none in for a window: the neighbour heard last asked"                                                               },
          F{        "link_silent_restarts",
            &NetCountersT::linkSilentRestarts,
            "frames out, none in, the probes unanswered: driver restarted"                                                                   },
          F{          "attachment_changes",
            &NetCountersT::attachmentChanges,
            "a new point of attachment (a roam): addresses and groups announced again"                                                       },
          F{                 "ip_no_route",          &NetCountersT::ipNoRoute,                                "off-link send with no gateway"},
          F{                "ip_no_source",
            &NetCountersT::ipNoSource,
            "frames not sent: no address of ours to send from"                                                                               }
        };
    }

    // The counters of which every received frame moves exactly one: a drop with its reason, or the protocol that
    // took it. Everything else here counts what happened afterwards (a datagram with no room in its socket, a
    // segment outside the window) or what was sent.
    static constexpr auto outcomes() {
        return std::array{&NetCountersT::framesDroppedMalformed,
                          &NetCountersT::framesDroppedChecksum,
                          &NetCountersT::framesDroppedNotForUs,
                          &NetCountersT::framesDroppedMartian,
                          &NetCountersT::framesDroppedEtherType,
                          &NetCountersT::ipUnknownProtocol,
                          &NetCountersT::ipv6ExtHeadersRefused,
                          &NetCountersT::ipv4SourceRouted,
                          &NetCountersT::fragmentsDropped,
                          &NetCountersT::fragmentsHeld,
                          &NetCountersT::arpReceived,
                          &NetCountersT::icmpReceived,
                          &NetCountersT::icmpv6Received,
                          &NetCountersT::igmpReceived,
                          &NetCountersT::udpDatagramsReceived,
                          &NetCountersT::udpDroppedNoSocket,
                          &NetCountersT::tcpSegmentsChecked};
    }

    // Their sum. With metrics on it grows by exactly one for each frame in framesReceived; the host tests check
    // that on every frame they feed (a frame that moved none was dropped without a word, one that moved two was
    // counted twice).
    [[nodiscard]] constexpr std::uint64_t outcomeSum() const {
        std::uint64_t sum = 0;
        if constexpr(Enabled) {
            for(auto const member : outcomes()) { sum += this->*member; }
        }
        return sum;
    }

    void clear() { *this = NetCountersT{}; }

    // Visit every counter as (name, description, value). The application
    // decides what to do with them: format a table, push them over UDP, diff
    // them against a snapshot.
    template<typename F>
    void forEach(F&& f) const {
        if constexpr(Enabled) { forEachCounter(*this, f); }
    }

    // The usual case while something is being diagnosed: a healthy stack has
    // most of these at zero, and printing forty zeroes buries the three that
    // are not.
    template<typename F>
    void forEachNonzero(F&& f) const {
        forEach([&](std::string_view n, std::string_view d, std::uint32_t v) {
            if(v != 0) { f(n, d, v); }
        });
    }

    // What moved since a snapshot, which is what periodic logging wants.
    template<typename F>
    void forEachChanged(NetCountersT const& other,
                        F&&                 f) const {
        if constexpr(Enabled) { forEachChangedCounter(*this, other, f); }
    }

    [[nodiscard]] bool differsFrom(NetCountersT const& other) const {
        if constexpr(Enabled) {
            return countersDiffer(*this, other);
        } else {
            return false;
        }
    }
};

// How many counters exist, for a caller sizing a table.
inline constexpr std::size_t netCounterCount = NetCountersT<true>::fields().size();

// Every member must have a fields() row: a counter the table does not name is
// incremented faithfully and then never appears in any report, which is the
// silent-failure shape this file exists to prevent. Every enabled counter is a
// std::uint32_t and nothing else is stored, so the object's size is the row
// count - a member without a row breaks this equation.
static_assert(sizeof(NetCountersT<true>) == netCounterCount * sizeof(std::uint32_t),
              assertMessage("NetCountersT<true> is ",
                            sizeof(NetCountersT<true>),
                            " bytes but fields() lists ",
                            netCounterCount,
                            " rows of 4 - a counter is missing its row and would never "
                            "appear in a report."));

}   // namespace Kvasir::Net

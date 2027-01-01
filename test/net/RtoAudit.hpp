#pragma once
// Every retransmission timeout is explained: a station's timer for a connection runs out only when something of what
// it waited for went wrong on the wire, and the wire's ledger (SimWire.hpp, Wire::ledger) shows it.
//
// A timeout resends the oldest octet not acknowledged, SND.UNA (RFC 6298 section 5.4; RFC 9293 section 3.8.1: the
// SYN or SYN-ACK of a connection being opened). It waits for that octet to arrive and for an acknowledgement of it
// to come back; so one that runs out, since the later of the station's last timeout (or the connection's start) and
// its last sending of SND.UNA (offered()), follows
//
//   * a segment of the station's that carries SND.UNA, lost, dropped from a queue or for its size, damaged, not
//     taken by the port it was handed to or sent to a hardware address an ARP packet named and no port has (a
//     neighbour learned from a damaged ARP answer) - the peer never had it; or
//   * a segment of the peer's on the connection that acknowledged past SND.UNA, reported data past it in a SACK
//     block (a duplicate acknowledgement: the next step of a recovery, F-RTO's verdict, RFC 5682 section 3.1 step 3,
//     waits for it), or reset it, gone the same way - the station never heard of it; or
//   * a frame without TCP gone so (address resolution: what was parked behind it waited for it). The resolution may
//     have begun for another connection, and the frame been lost, before this one was there: a first sending parked
//     behind it leaves as it ends, its timer running since it was built. Explained where that sending is SND.UNA's
//     last, and the frame was lost in that same resolution (parkedBehindLoss). So may the peer's, which its answer
//     waits behind, and the loss be one that an earlier timeout found: as long as that resolution goes on.
//
// Two more things the station waits for that are not SND.UNA's octet or its acknowledgement:
//
//   * F-RTO (RFC 5682 section 3.1): in step 3 the station has not sent SND.UNA again; it waits for the acknowledgement
//     that the new data of step 2b draws - "The next acknowledgment arrives at the sender" - and where that data is
//     lost, "If the retransmission timer expires again during the execution of the SACK-enhanced F-RTO algorithm, the
//     TCP sender MUST re-start the algorithm processing from step 1". A segment of the station's from the first octet
//     of that new data on (RecoveryPoint, which step 2 set), lost while it waited in step 3, explains the timeout.
//   * an acknowledgement that arrived in a segment the station had to refuse: one that ends before RCV.NXT as the
//     station's last acknowledgement put it on the wire (RCV.WUP, Tcp::acceptability; Linux's tcp_sequence) is not
//     acceptable, and RFC 9293 section 3.10.7.4 answers it and drops it - "After sending the acknowledgment, drop the
//     unacceptable segment and return" -, its acknowledgement field unread. A peer's zero-window probe octet that
//     the station took while the acknowledgement of it was lost (the peer numbers on from before it, BSD's persist
//     rule), the peer's retransmission overtaken by the first copy, an acknowledgement alone overtaken by the data the
//     peer sent after it (which carries no SACK block: the report of a duplicate acknowledgement is lost with it): it
//     arrives, and acknowledges nothing. Those three only - a segment with octets or a FIN, an acknowledgement alone at
//     RCV.WUP - 1, or one numbered at the end of all the peer had sent when it left (left()) -: any other alone is a
//     peer that numbers its acknowledgements behind what it sent, a bug, and explains nothing.
//   * an acknowledgement in a segment that begins past the right edge of the window: unacceptable as well, answered and
//     dropped the same way (Linux's tcp_sequence: "after(seq, tp->rcv_nxt + tcp_receive_window(tp))"). A peer that
//     keeps RFC 9293's rules sends there: an acknowledgement of ours that advances SND.UNA in a segment numbered before
//     SND.WL1 - a retransmission of ours - does not update SND.WND (section 3.10.7.4, "If (SND.WL1 < SEG.SEQ or
//     (SND.WL1 = SEG.SEQ and SND.WL2 =< SEG.ACK)), set SND.WND <- SEG.WND"; "SND.WND is an offset from SND.UNA"), so
//     the window the peer keeps now counts from the later SND.UNA, past the edge we offered (lwIP's tcp_receive;
//     Linux's tcp_may_update_window takes any acknowledgement that advances SND.UNA). Its next segment, and every
//     acknowledgement it sends at its SND.NXT after it, is refused. An acknowledgement alone at the edge itself is
//     taken, as Linux and Tcp::acceptability take it (RFC 9293's table refuses it); one with an octet or a FIN that
//     begins there has none inside the window and is refused (the table, Tcp::acceptability - Linux's tcp_sequence
//     reads its acknowledgement and drops the data in tcp_data_queue). Past the farthest edge the station
//     offered only (FlowCheck's farthestEdge: it never draws one back, SHLD-14), and only where the station counted one
//     outside its window (tcp_rx_out_of_window, tcp_rx_empty_out_of_window) in the step that read it in (beyondEdge):
//     its window may be larger than the last one it put on the wire (Tcp::receiveWindow), and a segment it took had
//     its acknowledgement read.
//
// And two things the peer does with the octet itself:
//
//   * a segment of the station's that arrived and that the peer had to discard, its octets with it, for its
//     acknowledgement: "The ACK value is considered acceptable only if it is in the range of ((SND.UNA - MAX.SND.WND)
//     <= SEG.ACK <= SND.NXT). All incoming segments whose ACK value doesn't satisfy the above condition MUST be
//     discarded and an ACK sent back" (RFC 5961 section 5.2; Linux's tcp_ack: SKB_DROP_REASON_TCP_TOO_OLD_ACK). On a
//     wire that reorders, segments the station sent later acknowledge more than a window past it before it arrives.
//     Only one whose acknowledgement lies that far behind what the peer had been given (tooOld), and only where the
//     peer counted one (tcp_bad_ack_dropped) in the step that read it in: a peer that discards less far back, or that
//     takes the octets all the same (lwIP), explains nothing.
//   * a SYN that met the connection before it on the same ports, which the peer still holds as the segment that
//     would have ended it - the last acknowledgement, of the peer's FIN, or a reset - was lost, or the SYN overtook
//     that acknowledgement on a wire that reorders (seen by the order they arrived in) - whether the answer was
//     heard or the peer's limit held it back (tcp_challenge_acks_skipped, RFC 5961 section 7; the answer the limit
//     counts from left the peer): "TCP Peer A detects that the ACK field is incorrect and returns a RST", and the
//     SYN goes again after that (RFC 9293 section 3.5.1, figure 9; Tcp::processSynSent brings it forward to
//     tcpRtoMin). Explained where such an answer arrived - an acknowledgement of no octet of the SYN's - or was
//     held back, and the segment that acknowledged all it numbers was lost or late: until an answer was heard.
//     After that where the reset that answered it was lost, or the peer would not hold the connection still
//     (metTheOld). Another copy of either that arrived before the SYN did had ended it: nothing is explained then.
//   * a SYN-ACK of the station's that came again, to a peer that had taken the first: it owes that one a challenge ACK
//     (RFC 9293 section 3.10.7.4, fourth; RFC 5961 section 4), and its limit held it back behind one it had given
//     (section 7) - which was lost. The loss lies before the SYN-ACK's last sending, and no later answer is due until
//     the peer has something to send. Explained where the peer counted an answer held back in the step that read the
//     SYN-ACK in, and its acknowledgement of the SYN-ACK was lost since the answer the limit counts from
//     (answerSilenced).
//
// A frame only doubled or held back for others to overtake explains nothing by itself: both arrive. Nor does a loss
// on another connection, one before SND.UNA was sent again - the repair it was sent for -, or one an earlier timeout
// answered:
// what a timeout found lost is the repair's to send (RFC 6298 section 5, RFC 5681 section 3.1), not the next
// timer's. A timer that fires on a wire that lost nothing of the connection - one set too short, one not set again
// when an acknowledgement came - is a finding. So is one on a lossy wire, unless a loss it waited for came first: a
// timer set too short after a fast retransmit, or left running as a SACK recovery sent SND.UNA again (it ran out a
// millisecond after that repair: Tcp::retransmitNextHole), runs out while the resent segment is on its way; a repair
// that stops after a timeout (an F-RTO verdict of spurious on the acknowledgement of its own repair) leaves the next
// timeout to find the hole. So does one that stops on a verdict of spurious that the peer's reports bore out: data
// sent before the timeout, reported after it (RFC 5682 section 3.1, step 3b), with a hole below it that the timeout
// had not sent again. The repair is called off, the hole is no longer the repair's, and the loss the earlier timeout
// answered explains the next one too (tcp_spurious_timeouts moved at the station since that timeout: a station's, not
// a connection's).
//
// What the wire lost is not all a station may fail to take or to send: a receiver short of memory drops a segment the
// wire delivered (its out-of-order table full, its ring without room), a listener with no free connection drops the
// handshake's last ACK and the data with it (tcp_connections_refused), a frame waiting for its neighbour is dropped
// or still waits when its timer runs out (neighbor_parked_dropped, tcp_retransmits_still_parked, a resolution given
// up: neighbor_resolution_failed),
// and PAWS refuses a segment older than TS.Recent (RFC 7323 section 5.3, R1) - on a wire that reorders, a first
// copy overtaken by the retransmission of the hole before it, whose TSval set TS.Recent (tcp_paws_dropped). A
// receiver short of memory also holds back what reaches the first octet of data it reported in a SACK block
// (tcp_rx_held_back, Tcp::processIncomingData): its acknowledgement stops before that octet, which it keeps parked
// and reports in no block - to its peer, a retransmission that arrived and was not acknowledged.
// Those stalls are in the stations' counters, not on the wire: one of them that moved since the connection's last
// timeout - at either end - explains it as well (stalls(), a station's, not a connection's). The test's scarce sizes
// drop on purpose all the time; the audit is for the sizes that do not (SimTransfer.hpp asks it only there, and where
// a cell asks for it: Setup::audit).
//
// Asked after every pass, of the connections and half-open connections of both stations. std and the stack's
// connection table only.

#include "SimWire.hpp"
#include "kvasir/Net/TcpTypes.hpp"

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace NetSim {

class RtoAudit {
public:
    // The station's port of the wire.
    explicit RtoAudit(std::size_t port) : port_{port} {}

    // Asked, of a connection by its ports (ours, then the peer's), whether the peer holds an acknowledgement back for
    // it right now: a delayed one (RFC 5681 section 4.2 allows up to 500 ms; lwIP's fast timer sends one up to 250 ms
    // late, longer than our floor tcpRtoMin of 200 ms).
    using HoldsAck = std::function<bool(std::uint16_t localPort, std::uint16_t remotePort)>;

    // Against such a peer (LwipStation.hpp): a timeout that runs out while the peer holds an acknowledgement of the
    // connection back is that hold, not a loss - explained, and counted apart (ackDelayed()).
    RtoAudit(std::size_t port,
             HoldsAck    peerHoldsAck)
      : port_{port}
      , peerHoldsAck_{std::move(peerHoldsAck)} {}

    // Every frame put on the wire (Wire::onOffered): the station's segments that take sequence space, when each was
    // sent last; the peer's acknowledgements alone, as they left.
    template<typename TimePoint>
    void offered(std::size_t                port,
                 std::span<std::byte const> frame,
                 TimePoint                  now) {
        auto const segment = WireCheck::FlowCheck::read(frame);
        if(!segment) { return; }
        if(port == port_) {
            sent(*segment, std::chrono::duration_cast<Time>(now.time_since_epoch()));
        } else {
            left(*segment, std::chrono::duration_cast<Time>(now.time_since_epoch()));
        }
    }

    // Every frame the wire hands on (Wire::onDelivered): the peer's segments that the station has to refuse as old,
    // or past the right edge of its window.
    template<typename TimePoint>
    void delivered(std::size_t                port,
                   std::span<std::byte const> frame,
                   TimePoint                  now) {
        auto const segment = WireCheck::FlowCheck::read(frame);
        if(!segment) { return; }
        auto const at = std::chrono::duration_cast<Time>(now.time_since_epoch());
        if(port != port_) {
            arrived(*segment, at);
        } else if(WireCheck::FlowCheck::intact(frame)) {
            reached(*segment, at);
        }
    }

    // After a pass at `now`: the connections of `stack` against the ledger of `wire`; `peer` the stack at the other
    // end.
    template<typename Stack,
             typename Peer,
             typename Wire>
    void pass(Stack const&                    stack,
              Peer const&                     peer,
              Wire const&                     wire,
              typename Wire::time_point const now) {
        auto const at = std::chrono::duration_cast<Time>(now.time_since_epoch());
        settle(tooOld_, peer.host.stats.tcpBadAckDropped, discarded_, at);
        answersGiven(peer, at);
        // Held back only within the interval after the connection's last answer of that kind: one later was owed.
        for(auto* waiting : {&met_.waiting, &repeated_.waiting}) {
            std::erase_if(*waiting, [&](Beyond const& one) {
                auto const last = limitedAt_.find(one.connection);
                return one.refused.at < at
                    && (last == limitedAt_.end()
                        || one.refused.at - last->second
                             >= Peer::Traits::tcpOutOfWindowAckInterval);
            });
        }
        settle(met_, peer.host.stats.tcpChallengeAcksSkipped, silenced_, at);
        settle(repeated_, peer.host.stats.tcpChallengeAcksSkipped, unanswered_, at);
        resolution(peerResolutions_, peer, at, [](auto const& one) {
            return key(one.remotePort, one.localPort);
        });
        passBeside(stack, stallsOf(peer), wire, now);
    }

    // The same against a peer that is not our stack (LwipStation.hpp): what it dropped that the wire delivered, as
    // one count that grows.
    template<typename Stack,
             typename Wire>
    void passBeside(Stack const&                    stack,
                    std::uint64_t                   peerStalls,
                    Wire const&                     wire,
                    typename Wire::time_point const now) {
        if(finding_) { return; }
        auto const at = std::chrono::duration_cast<Time>(now.time_since_epoch());
        beyondEdge(stack, at);
        resolution(ourResolutions_, stack, at, [](auto const& one) {
            return key(one.localPort, one.remotePort);
        });
        auto const stalls = stallsOf(stack) + peerStalls;
        if(stalls != stalls_) {
            stalls_    = stalls;
            stalledAt_ = at;
        }
        spurious_               = std::uint64_t{stack.host.stats.tcpSpuriousTimeouts};
        auto const& connections = stack.tcp.conns;
        auto const& halfOpen    = stack.tcp.backlog.entries;
        if(connections_.size() < connections.size()) { connections_.resize(connections.size()); }
        if(halfOpen_.size() < halfOpen.size()) { halfOpen_.resize(halfOpen.size()); }
        for(std::size_t index = 0; index < connections.size() && !finding_; ++index) {
            auto const& connection = connections[index];
            bool const  live       = connection.state != Kvasir::Net::TcpState::closed;
            // F-RTO waits in step 3 (TcpRecoveryState::forwardStep): from RecoveryPoint (`recover`) on the new
            // data of step 2b.
            std::optional<std::uint32_t> probing{};
            if constexpr(requires { connection.recovery.forwardStep; }) {
                if(connection.recovery.forwardStep == 3) { probing = connection.recover.value(); }
            }
            look(connections_[index],
                 live,
                 connection.iss.value(),
                 connection.retries,
                 {connection.localPort, connection.remotePort, connection.sndUna.value()},
                 probing,
                 wire,
                 at);
        }
        for(std::size_t index = 0; index < halfOpen.size() && !finding_; ++index) {
            auto const& half = halfOpen[index];
            look(halfOpen_[index],
                 half.active,
                 half.iss.value(),
                 half.retries,
                 {half.localPort, half.remotePort, half.iss.value()},
                 std::nullopt,
                 wire,
                 at);
        }
        lastPass_ = at;
    }

    // The first timeout nothing on the wire explains; nothing while every one followed a loss it waited for.
    [[nodiscard]] std::optional<std::string> const& finding() const { return finding_; }

    // The timeouts seen.
    [[nodiscard]] std::uint32_t timeouts() const { return timeouts_; }

    // Of them, the ones explained by the peer's delayed acknowledgement alone.
    [[nodiscard]] std::uint32_t ackDelayed() const { return ackDelayed_; }

private:
    using Time = std::chrono::microseconds;

    // A segment of the station's, sent at `at`: what takes sequence space, when each was sent last, and RCV.NXT as
    // its acknowledgements put it on the wire.
    void sent(WireCheck::FlowCheck::Segment const& segment,
              Time                                 at) {
        auto const connection = key(segment.sourcePort, segment.destinationPort);
        auto&      window     = windows_[connection];
        if(segment.syn) {
            // A handshake of the station's: a new connection on the ports, its window not scaled (RFC 7323 section
            // 2.2); the shift is the station's if both ends offered one (section 2.3) - the peer's SYN, or SYN-ACK
            // that comes before any acknowledgement of the station's, says whether it did (arrived).
            window.ourScale  = segment.windowScale;
            window.edgeKnown = false;
            if(auto const before = acknowledged_.find(connection); before != acknowledged_.end()) {
                window.before = before->second.seq;
            }
            window.opening = segment.ackFlag ? std::nullopt : std::optional{segment.seq};
        }
        if(segment.ackFlag) {
            auto const [edge, fresh]
              = acknowledged_.try_emplace(connection, Sent{segment.ack, 0, at});
            if(!fresh && after(segment.ack, edge->second.seq)) {
                edge->second = {segment.ack, 0, at};
            }
            std::uint32_t const right = segment.ack + offered(window, segment);
            if(!window.edgeKnown || after(right, window.farthest)) { window.farthest = right; }
            window.edgeKnown = true;
        }
        if(segment.rst) { resetsSent_[connection].push_back({.segment = segment, .at = at}); }
        if(segment.span() == 0) { return; }
        auto& sent = sent_[connection];
        for(auto& one : sent) {
            if(one.seq == segment.seq) {
                one = {.seq = segment.seq, .span = segment.span(), .at = at, .ack = segment.ack};
                return;
            }
        }
        sent.push_back({.seq = segment.seq, .span = segment.span(), .at = at, .ack = segment.ack});
    }

    // A segment of the station's, arriving at the peer at `at`: kept where its acknowledgement lies further behind the
    // furthest one that arrived there - the peer's SND.UNA - than the largest window that did, MAX.SND.WND (RFC 5961
    // section 5.2): discarded, if the peer says so (settle).
    void reached(WireCheck::FlowCheck::Segment const& segment,
                 Time                                 at) {
        auto const connection = key(segment.sourcePort, segment.destinationPort);
        auto&      window     = windows_[connection];
        if(segment.syn && window.begun != segment.seq) {
            window.begun   = segment.seq;
            window.ended   = std::exchange(window.reached, std::nullopt);
            window.largest = 0;
        }
        if(segment.syn) { window.synAt = at; }
        if(segment.rst) { resets_[connection].push_back({.segment = segment, .at = at}); }
        if(segment.syn && !segment.ackFlag && window.before) {
            auto answer = segment;
            answer.seq  = *window.before;
            met_.waiting.push_back({
              .connection = connection,
              .refused    = {.segment = answer, .at = at}
            });
        }
        if(segment.syn && segment.ackFlag) {
            repeated_.waiting.push_back({
              .connection = connection,
              .refused    = {.segment = segment, .at = at}
            });
        }
        if(!segment.ackFlag || segment.rst) { return; }
        // Numbered before the SYN that arrived first: of the connection before it on the ports, overtaken by the SYN.
        if(window.begun && after(*window.begun, segment.seq)) {
            overtaken_[connection].push_back({.segment = segment, .at = at});
            return;
        }
        if(window.reached && after(*window.reached - std::max(window.largest, 1U), segment.ack)) {
            tooOld_.waiting.push_back({
              .connection = connection,
              .refused    = {.segment = segment, .at = at}
            });
            return;
        }
        if(!window.reached || after(segment.ack, *window.reached)) { window.reached = segment.ack; }
        window.largest = std::max(window.largest, offered(window, segment));
    }

    // A segment of the peer's, leaving it: an acknowledgement alone at the end of all the peer had sent by then - the
    // number RFC 9293 gives it (section 3.10.7.4: SND.NXT; Tcp::sendAck, highestSent) - is kept. What the peer sends
    // after it may overtake it on the way.
    void left(WireCheck::FlowCheck::Segment const& segment,
              Time                                 at) {
        auto& peer = peers_[key(segment.destinationPort, segment.sourcePort)];
        if(segment.syn) { peer = {}; }   // a new connection on the ports
        std::uint32_t const end = segment.seq + segment.span();
        if(!peer.end || after(end, *peer.end)) { peer.end = end; }
        if(segment.ackFlag && !segment.rst && segment.span() == 0 && end == *peer.end) {
            peer.alone.push_back(segment);
        }
        if(segment.ackFlag && !segment.rst && segment.span() == 0) {
            answeredAt_[key(segment.destinationPort, segment.sourcePort)] = at;
        }
    }

    // A segment of the peer's, arriving at the station at `at`: kept where it ends before the station's last
    // acknowledgement - not acceptable (Tcp::acceptability), and what it acknowledges is not read. Only the three
    // shapes a peer that keeps the rules sends so: one with octets or a FIN, a repeat the first copy overtook; an
    // acknowledgement alone one octet before RCV.WUP, numbered from before the zero-window probe octet the station
    // took (BSD's persist rule); and one alone that later data overtook (left). Any other alone is numbered behind what
    // the peer had sent and the station taken - a sender's bug (Tcp::sendAck numbers from highestSent for it) - and
    // explains nothing.
    void arrived(WireCheck::FlowCheck::Segment const& segment,
                 Time                                 at) {
        auto const connection = key(segment.destinationPort, segment.sourcePort);
        auto&      own        = windows_[connection];
        if(segment.syn) {
            own.theirScale = segment.windowScale;
            own.opening.reset();
        }
        if(!segment.ackFlag || segment.rst || segment.syn) { return; }
        // The station's SYN is out and this acknowledges something else: the connection before it on the ports.
        if(own.opening && segment.ack != *own.opening + 1U) {
            old_[connection].push_back({.segment = segment, .at = at});
            return;
        }
        // Past the farthest right edge the station offered, or at it with an octet or a FIN: refused, if the station
        // says so (beyondEdge).
        if(auto const window = windows_.find(connection);
           window != windows_.end() && window->second.edgeKnown
           && (after(segment.seq, window->second.farthest)
               || (segment.seq == window->second.farthest && segment.span() != 0)))
        {
            beyond_.waiting.push_back({
              .connection = connection,
              .refused    = {.segment = segment, .at = at}
            });
            return;
        }
        auto const edge = acknowledged_.find(connection);
        if(edge == acknowledged_.end() || !after(edge->second.seq, segment.seq + segment.span())) {
            return;
        }
        if(segment.span() == 0 && segment.seq + 1U != edge->second.seq) {
            auto const& alone = peers_[connection].alone;
            if(std::ranges::find(alone, segment) == alone.end()) { return; }
        }
        refused_[connection].push_back({.segment = segment, .at = at});
    }

    struct Waiting {
        std::uint16_t localPort{};
        std::uint16_t remotePort{};
        std::uint32_t una{};   // the octet the timeout resends
    };

    // A segment of the peer's that arrived and was refused as old, or past the right edge (arrived).
    struct Refused {
        WireCheck::FlowCheck::Segment segment{};
        Time                          at{};
    };

    using Arrivals = std::map<std::uint32_t, std::vector<Refused>>;   // by the connection's key

    // One not yet known to be refused (settle), with its connection's key.
    struct Beyond {
        std::uint32_t connection{};
        Refused       refused{};
        std::optional<Time>
          takenBy{};   // the first pass after it arrived: its receiver's chance to take it in
    };

    // Those that wait to be known, and the receiver's count of the segments it refused so, as of the last pass.
    struct Unsettled {
        std::vector<Beyond> waiting{};
        std::uint64_t       counted{0};
    };

    // What the peer sent on a connection: the end of it, and its acknowledgements alone that left at that end.
    struct Peer {
        std::optional<std::uint32_t>               end{};
        std::vector<WireCheck::FlowCheck::Segment> alone{};
    };

    // What the station offered on a connection: the farthest right edge (SEG.ACK + SEG.WND, scaled), and the window
    // scale each end's SYN offered (RFC 7323 section 2.2).
    struct Window {
        std::uint32_t               farthest{};
        bool                        edgeKnown{false};
        std::optional<std::uint8_t> ourScale{};
        std::optional<std::uint8_t> theirScale{};
        std::optional<std::uint32_t>
          opening{};   // the number of the station's SYN, until the peer's comes
        std::optional<std::uint32_t> begun{};   // and of the last one that arrived at the peer
        Time                         synAt{Time::min()};   // when one arrived there last
        // The last acknowledgement of the connection before it on the ports: the peer's next number there.
        std::optional<std::uint32_t> before{};
        // The furthest acknowledgement of that connection that arrived at the peer before the SYN.
        std::optional<std::uint32_t> ended{};
        // The furthest of its acknowledgements that arrived at the peer, and the largest window (reached).
        std::optional<std::uint32_t> reached{};
        std::uint32_t                largest{0};
    };

    // The window a segment of the station's offers, scaled as both SYNs agreed (RFC 7323 sections 2.2 and 2.3).
    [[nodiscard]] static std::uint32_t offered(Window const&                        window,
                                               WireCheck::FlowCheck::Segment const& segment) {
        std::uint32_t const shift
          = !segment.syn && window.ourScale && window.theirScale ? *window.ourScale : 0U;
        return std::uint32_t{segment.window} << shift;
    }

    // The peer's limit of what a sender off the path can draw from it (RFC 5961 section 7) holds an answer back behind
    // one it gave: one of its connections or handshakes gave one within the interval, and the one a connection counts
    // from is on the wire as soon as an answer that is not to wait has to be. A limit that counts from nothing, or from
    // what it held back, silences the connection - and every excuse for that silence would hide it. But for an answer
    // that waited in the neighbour cache for its next hop's hardware address: it leaves once the address is known, or
    // is dropped when nobody tells it (NeighborCache).
    template<typename Peer>
    void answersGiven(Peer const& peer,
                      Time        at) {
        std::optional<std::string> wrong{};
        auto const                 given = [&](auto const& instant) {
            Time const last = std::chrono::duration_cast<Time>(instant.at().time_since_epoch());
            limitAt_        = std::max(limitAt_.value_or(last), last);
            return last;
        };
        for(auto const& half : peer.tcp.backlog.entries) {
            if(half.answeredAt.set()) { (void)given(half.answeredAt); }
        }
        for(auto const& connection : peer.tcp.conns) {
            if(!connection.outOfWindowAckAt.set()) { continue; }
            auto const ports  = key(connection.remotePort, connection.localPort);
            Time const last   = given(connection.outOfWindowAckAt);
            limitedAt_[ports] = last;
            if(peer.l3.waitsForNeighbour(connection.remoteIp)) { parkedAt_[ports] = last; }
            auto const left   = answeredAt_.find(ports);
            auto const parked = parkedAt_.find(ports);
            if(at - last >= WireCheck::FlowCheck::Bounds{}.immediateAck
               && (left == answeredAt_.end() || left->second < last)
               && (parked == parkedAt_.end() || parked->second != last))
            {
                wrong
                  = "the limit of challenge ACKs counts from one that never left the peer (port "
                  + std::to_string(connection.localPort) + " to "
                  + std::to_string(connection.remotePort) + ")";
            }
        }
        if(peer.host.stats.tcpChallengeAcksSkipped != met_.counted
           && (!limitAt_ || lastPass_ - *limitAt_ >= Peer::Traits::tcpOutOfWindowAckInterval))
        {
            wrong = "a challenge ACK held back with none given within the limit's interval";
        }
        if(wrong && !finding_) {
            finding_ = *wrong + ", at " + std::to_string(at.count() / 1000) + " ms";
        }
    }

    // The segments that arrived past the right edge, at a pass at `at`: refused where the station counted a segment
    // outside its window.
    template<typename Stack>
    void beyondEdge(Stack const& stack,
                    Time         at) {
        auto const& stats = stack.host.stats;
        settle(beyond_,
               std::uint64_t{stats.tcpRxOutOfWindow} + stats.tcpRxEmptyOutOfWindow,
               refused_,
               at);
    }

    // The segments that wait to be known, at a pass at `at`: `into` where their receiver's `count` of such moved since
    // the last pass - all of them then; one that the passes of the step after its arrival (run(): four, a station's
    // frames read in the first) took in without such a count was taken.
    static void settle(Unsettled&    unsettled,
                       std::uint64_t count,
                       Arrivals&     into,
                       Time          at) {
        bool const refusedOne = count != unsettled.counted;
        unsettled.counted     = count;
        std::erase_if(unsettled.waiting, [&](Beyond& one) {
            if(one.refused.at >= at) { return false; }   // not handed to its receiver yet
            if(one.takenBy && *one.takenBy != at) { return true; }   // its step is over: taken
            if(refusedOne) {
                into[one.connection].push_back(one.refused);
                return true;
            }
            one.takenBy = at;
            return false;
        });
    }

    // Whether something since `since` explains a timeout of the station (its port of `wire`) for `waiting`: the
    // wire's ledger, the peer's segments `refused` as old, and - F-RTO waiting in step 3 - the first octet of the new
    // data of step 2b (`probing`).
    template<typename Wire>
    [[nodiscard]] static bool explained(Waiting const&               waiting,
                                        std::size_t                  port,
                                        Wire const&                  wire,
                                        Time                         since,
                                        std::span<Refused const>     refused,
                                        std::optional<std::uint32_t> probing) {
        if(std::ranges::any_of(refused,
                               [&](Refused const& one) {
                                   return one.at >= since
                                       && acknowledgesPast(one.segment, waiting.una);
                               }))
        {
            return true;
        }
        using Fate = typename Wire::Fate;
        for(auto const& entry : wire.ledger()) {
            if(std::chrono::duration_cast<Time>(entry.at.time_since_epoch()) < since) { continue; }
            if(entry.fate == Fate::duplicated || entry.fate == Fate::reordered) { continue; }
            if(!entry.segment) {
                return true;
            }   // address resolution, or another frame something waited for
            auto const& segment = *entry.segment;
            if(entry.port == port) {
                bool const ours = segment.sourcePort == waiting.localPort
                               && segment.destinationPort == waiting.remotePort;
                if(ours && waiting.una - segment.seq < segment.span()) { return true; }
                if(ours && probing && segment.length != 0 && !after(*probing, segment.seq)) {
                    return true;
                }
            } else {
                bool const theirs = segment.sourcePort == waiting.remotePort
                                 && segment.destinationPort == waiting.localPort;
                // Its acknowledgement of SND.UNA, a report of data past it, or a reset that ends the connection
                // instead (a FIN sent to an end that had closed).
                if(theirs && (segment.rst || acknowledgesPast(segment, waiting.una))) {
                    return true;
                }
            }
        }
        return false;
    }

    // What is known of the connection before on the ports: its answers to the station's SYN that arrived (arrived),
    // those the peer's limit held back, numbered as they would have been (met_), the station's segments of it that
    // arrived behind the SYN (reached), its resets as it sent them and as they arrived, and what of it arrived before
    // the SYN.
    struct Before {
        std::span<Refused const> heard;
        std::span<Refused const> silenced;
        std::span<Refused const> overtaken;
        std::span<Refused const> resetsSent;
        std::span<Refused const> resets;
        Window const&            window;
    };

    // Whether the station's SYN met the connection before it on the ports: an answer of that one's, heard or held back,
    // and the last acknowledgement of it missing at the peer - lost at any time before, or arrived behind the SYN, and
    // no other copy of it there before the SYN. That
    // explains the timeout of the last sending, at `since`, until an answer was heard, and that one where the station
    // answered it with its reset. After it, the loss of that reset since `previous`, the sending before.
    template<typename Wire>
    [[nodiscard]] bool metTheOld(Waiting const& waiting,
                                 Wire const&    wire,
                                 Before const&  old,
                                 Time           since,
                                 Time           previous) const {
        using Fate          = typename Wire::Fate;
        auto const lostOnce = [&](auto const& matches) {
            return std::ranges::any_of(wire.ledger(), [&](auto const& entry) {
                return entry.port == port_ && entry.fate != Fate::duplicated
                    && entry.fate != Fate::reordered && entry.segment
                    && entry.segment->sourcePort == waiting.localPort
                    && entry.segment->destinationPort == waiting.remotePort
                    && matches(*entry.segment,
                               std::chrono::duration_cast<Time>(entry.at.time_since_epoch()));
            });
        };
        auto const lastMissing = [&](Refused const& answer, Time from) {
            auto const last = answer.segment.seq;
            // The peer had it before the SYN: it holds nothing any more.
            if(old.window.ended && !after(last, *old.window.ended)) { return false; }
            return std::ranges::any_of(old.overtaken,
                                       [&](Refused const& late) {
                                           return late.segment.ack == last && late.at >= from;
                                       })
                || lostOnce([&](auto const& lost, Time at) {
                       return lost.ackFlag && !lost.rst && lost.ack == last && at <= answer.at;
                   });
        };
        bool const first
          = std::ranges::none_of(old.heard, [&](Refused const& one) { return one.at < since; });
        auto const heardNow = [&](Refused const& answer) {
            return first && answer.at >= since && lastMissing(answer, since)
                && std::ranges::any_of(old.resetsSent, [&](Refused const& one) {
                       return one.at >= answer.at && one.segment.seq == answer.segment.ack;
                   });
        };
        auto const silencedNow = [&](Refused const& answer) {
            return first && answer.at >= since && lastMissing(answer, answer.at);
        };
        // The reset that answered an answer: lost, and no copy of it there before the SYN came again.
        auto const resetLost = [&](Refused const& answer) {
            bool const arrived = std::ranges::any_of(old.resets, [&](Refused const& one) {
                return one.at >= answer.at && one.at < old.window.synAt
                    && one.segment.seq == answer.segment.ack;
            });
            return !arrived && lostOnce([&](auto const& lost, Time at) {
                return lost.rst && at >= std::max(previous, answer.at)
                    && lost.seq == answer.segment.ack;
            });
        };
        return std::ranges::any_of(old.heard, heardNow)
            || std::ranges::any_of(old.silenced, silencedNow)
            || std::ranges::any_of(old.heard, resetLost);
    }

    // Whether the station's SYN-ACK arrived since `since` at a peer whose limit held the answer back, and an
    // acknowledgement of it by the peer was lost: the answer the limit counts from, or one since.
    template<typename Wire>
    [[nodiscard]] bool answerSilenced(Waiting const&           waiting,
                                      Wire const&              wire,
                                      std::span<Refused const> unanswered,
                                      Time                     since) const {
        using Fate      = typename Wire::Fate;
        auto const last = limitedAt_.find(key(waiting.localPort, waiting.remotePort));
        if(last == limitedAt_.end()) { return false; }
        return std::ranges::any_of(unanswered, [&](Refused const& one) {
            return one.at >= since && one.segment.seq == waiting.una
                && std::ranges::any_of(wire.ledger(), [&](auto const& entry) {
                       auto const at
                         = std::chrono::duration_cast<Time>(entry.at.time_since_epoch());
                       return entry.port != port_ && entry.fate != Fate::duplicated
                           && entry.fate != Fate::reordered && entry.segment
                           && entry.segment->sourcePort == waiting.remotePort
                           && entry.segment->destinationPort == waiting.localPort
                           && acknowledgesPast(*entry.segment, waiting.una) && at >= last->second;
                   });
        });
    }

    // The last resolution a connection waited behind: where it began, the last pass it waited in, and the one after.
    struct Parked {
        Time began{};
        Time until{};
        Time left{};
    };

    // One end's resolutions of the other's address: where the one under way began - with the first of the passes
    // without a gap in which a connection of its waits for its next hop's address; its first question may have left
    // since the pass before -, and the last one each connection waited behind, by the station's ports.
    struct Resolutions {
        std::optional<Time>             since{};
        std::map<std::uint32_t, Parked> waited{};
    };

    // `ports`: the key of a connection or handshake of `stack`.
    template<typename Stack,
             typename Ports>
    void resolution(Resolutions& known,
                    Stack const& stack,
                    Time         at,
                    Ports        ports) {
        auto const waits = [&](auto const& one, bool live) {
            return live && stack.l3.waitsForNeighbour(one.remoteIp);
        };
        auto const each = [&](auto const& what) {
            for(auto const& one : stack.tcp.conns) {
                what(one, one.state != Kvasir::Net::TcpState::closed);
            }
            for(auto const& one : stack.tcp.backlog.entries) { what(one, one.active); }
        };
        bool asking = false;
        each([&](auto const& one, bool live) { asking = asking || waits(one, live); });
        if(!asking) {
            known.since.reset();
        } else if(!known.since) {
            known.since = lastPass_;
        }
        each([&](auto const& one, bool live) {
            if(!live) { return; }
            if(waits(one, live)) {
                known.waited[ports(one)]
                  = {.began = *known.since, .until = at, .left = Time::max()};
            } else if(auto const last = known.waited.find(ports(one));
                      last != known.waited.end() && last->second.left == Time::max())
            {
                last->second.left = at;
            }
        });
    }

    // Whether what the timeout waited for since `since` waited behind a resolution in which a frame without TCP was
    // lost: the station's sending then, which left as the resolution ended, or the peer's answer to it.
    template<typename Wire>
    [[nodiscard]] bool parkedBehindLoss(Waiting const& waiting,
                                        Wire const&    wire,
                                        Time           since) const {
        using Fate           = typename Wire::Fate;
        auto const lostSince = [&](Time began) {
            return std::ranges::any_of(wire.ledger(), [&](auto const& entry) {
                auto const at = std::chrono::duration_cast<Time>(entry.at.time_since_epoch());
                return !entry.segment && entry.fate != Fate::duplicated
                    && entry.fate != Fate::reordered && at >= began;
            });
        };
        auto const ports = key(waiting.localPort, waiting.remotePort);
        auto const ours  = ourResolutions_.waited.find(ports);
        if(ours != ourResolutions_.waited.end() && since >= ours->second.until
           && since <= ours->second.left && lostSince(ours->second.began))
        {
            return true;
        }
        auto const theirs = peerResolutions_.waited.find(ports);
        return theirs != peerResolutions_.waited.end() && theirs->second.until >= since
            && lostSince(theirs->second.began);
    }

    struct Slot {
        bool          live{false};
        std::uint32_t iss{};
        std::uint8_t  retries{};
        Time          since{};      // the connection's last timeout, or when it was first seen
        Time          previous{};   // `since` as it was at the last timeout
        Time          answered{};   // where the losses that last timeout answered began
        std::uint64_t spurious{};   // the station's spurious timeouts at the last timeout
        // At the last pass: F-RTO waited in step 3, for the new data from here on.
        std::optional<std::uint32_t> probing{};
    };

    struct Sent {
        std::uint32_t seq{};
        std::uint32_t span{};
        Time          at{};
        std::uint32_t ack{};   // its acknowledgement
    };

    [[nodiscard]] static std::uint32_t key(std::uint16_t local,
                                           std::uint16_t remote) {
        return (std::uint32_t{local} << 16) | remote;
    }

    template<typename Wire>
    void look(Slot&                        slot,
              bool                         live,
              std::uint32_t                iss,
              std::uint8_t                 retries,
              Waiting const                waiting,
              std::optional<std::uint32_t> probing,
              Wire const&                  wire,
              Time                         at) {
        if(!live) {
            slot.live = false;
            return;
        }
        auto const connection = key(waiting.localPort, waiting.remotePort);
        auto&      sent       = sent_[connection];
        auto&      refused    = refused_[connection];
        if(!slot.live || slot.iss != iss) {
            // New since the last pass: what the wire did in that pass may have been to its first segments. What was
            // sent on the ports before is another connection's.
            std::erase_if(sent, [&](Sent const& one) { return one.at < lastPass_; });
            for(auto* arrivals : {&refused,
                                  &discarded_[connection],
                                  &old_[connection],
                                  &overtaken_[connection],
                                  &silenced_[connection],
                                  &unanswered_[connection],
                                  &resetsSent_[connection],
                                  &resets_[connection]})
            {
                std::erase_if(*arrivals, [&](Refused const& one) { return one.at < lastPass_; });
            }
            if(auto const edge = acknowledged_.find(connection);
               edge != acknowledged_.end() && edge->second.at < lastPass_)
            {
                // The SYN of this one may still wait in the driver's ring (sent).
                windows_[connection].before = edge->second.seq;
                acknowledged_.erase(edge);
            }
            slot = Slot{.live     = true,
                        .iss      = iss,
                        .retries  = retries,
                        .since    = lastPass_,
                        .previous = Time::min(),
                        .answered = lastPass_,
                        .spurious = spurious_};
            if(retries == 0) {
                slot.probing = probing;
                return;
            }
        }
        // What is acknowledged is waited for no longer.
        std::erase_if(sent, [&](Sent const& one) {
            return static_cast<std::int32_t>(one.seq + one.span - waiting.una) <= 0;
        });
        if(retries > slot.retries) {
            timeouts_ += retries - slot.retries;
            // Declared spurious since the last timeout: its repair was called off, and what it answered is open.
            Time const window = spurious_ != slot.spurious ? slot.answered : slot.since;
            Time       since  = window;
            std::optional<std::uint32_t> lastAck{};   // of the last sending of SND.UNA
            for(auto const& one : sent) {
                if(waiting.una - one.seq < one.span && one.at > since) {
                    since   = one.at;
                    lastAck = one.ack;
                }
            }
            bool const stalled = stalledAt_ && *stalledAt_ >= since;
            // That sending arrived, and the peer discarded it for its acknowledgement (reached).
            bool const threwAway
              = std::ranges::any_of(discarded_[connection], [&](Refused const& one) {
                    return one.at >= since && waiting.una - one.segment.seq < one.segment.span()
                        && lastAck == one.segment.ack;
                });
            bool const met         = waiting.una == iss
                                  && metTheOld(waiting,
                                               wire,
                                               {.heard      = old_[connection],
                                                .silenced   = silenced_[connection],
                                                .overtaken  = overtaken_[connection],
                                                .resetsSent = resetsSent_[connection],
                                                .resets     = resets_[connection],
                                                .window     = windows_[connection]},
                                               since,
                                               slot.previous);
            bool const silenced    = answerSilenced(waiting, wire, unanswered_[connection], since);
            bool const unexplained = !stalled && !threwAway && !met && !silenced
                                  && !parkedBehindLoss(waiting, wire, since)
                                  && !explained(waiting, port_, wire, since, refused, slot.probing);
            // The peer sits on an acknowledgement of the connection: that may be all the timer waited for.
            bool const held = peerHoldsAck_ && peerHoldsAck_(waiting.localPort, waiting.remotePort);
            if(unexplained && held) {
                ++ackDelayed_;
            } else if(unexplained) {
                finding_
                  = "a retransmission timeout with nothing lost on the wire that it waited for "
                    "(port "
                  + std::to_string(waiting.localPort) + " to " + std::to_string(waiting.remotePort)
                  + ", SND.UNA " + std::to_string(waiting.una - iss) + " past the ISS, at "
                  + std::to_string(at.count() / 1000) + " ms)";
            }
            slot.previous = slot.since;
            slot.answered = window;
            slot.since    = at;
            slot.spurious = spurious_;
            // What arrived before the losses the last timeout answered is no one's any more.
            for(auto* arrivals : {&refused, &discarded_[connection], &unanswered_[connection]}) {
                std::erase_if(*arrivals, [&](Refused const& one) { return one.at < window; });
            }
        }
        slot.retries = retries;
        slot.probing = probing;
    }

    // What a station dropped that the wire had carried or was to carry: the counters of the stalls above.
    template<typename Stack>
    [[nodiscard]] static std::uint64_t stallsOf(Stack const& stack) {
        auto const& stats = stack.host.stats;
        return std::uint64_t{stats.tcpConnectionsRefused} + stats.tcpSynsBacklogFull
             + stats.tcpSynAckDropped + stats.tcpOutOfOrderDropped + stats.tcpOutOfOrderEvicted
             + stats.tcpRxNoChunk + stats.tcpRxShortAccept + stats.neighborParkedDropped
             + stats.tcpRetransmitsStillParked + stats.neighborResolutionFailed
             + stats.tcpPawsDropped + stats.tcpRxHeldBack;
    }

    // Sequence numbers compared modulo 2^32 (RFC 9293 section 3.4): `a` lies after `b`.
    [[nodiscard]] static bool after(std::uint32_t a,
                                    std::uint32_t b) {
        return static_cast<std::int32_t>(a - b) > 0;
    }

    // An acknowledgement of SND.UNA `una`, or a report of data past it (a duplicate acknowledgement).
    [[nodiscard]] static bool acknowledgesPast(WireCheck::FlowCheck::Segment const& segment,
                                               std::uint32_t                        una) {
        return segment.ackFlag
            && (after(segment.ack, una)
                || std::ranges::any_of(
                  std::span{segment.blocks}.first(segment.blockCount),
                  [una](auto const& block) { return after(block.right, una); }));
    }

    std::size_t                                port_;
    std::map<std::uint32_t, std::vector<Sent>> sent_{};   // by local and remote port
    // By the same key: RCV.NXT as the station's acknowledgements put it on the wire (RCV.WUP), and when.
    std::map<std::uint32_t, Sent>   acknowledged_{};
    Arrivals                        refused_{};
    std::map<std::uint32_t, Window> windows_{};
    std::map<std::uint32_t, Peer>   peers_{};
    Unsettled beyond_{};   // the station's tcp_rx_out_of_window + tcp_rx_empty_out_of_window
    // The station's segments the peer discarded (reached): waiting to be known, by the peer's tcp_bad_ack_dropped, and
    // known. The answers to its SYN from the connection before on the ports, and the station's segments of that one
    // that arrived behind the SYN, and all its resets: sent, and arrived.
    Unsettled tooOld_{};
    Arrivals  discarded_{};
    Arrivals  old_{};
    Arrivals  overtaken_{};
    Arrivals  resetsSent_{};
    Arrivals  resets_{};
    // The station's SYNs that arrived, as the answers of a connection before (Window::before): waiting to be known held
    // back, by the peer's tcp_challenge_acks_skipped, and known; and when each connection of the peer's last gave an
    // answer that its limit counts.
    Unsettled met_{};
    Arrivals  silenced_{};
    // Its SYN-ACKs that arrived: waiting to be known held back, by the same count, and known (answerSilenced).
    Unsettled                     repeated_{};
    Arrivals                      unanswered_{};
    std::map<std::uint32_t, Time> limitedAt_{};
    // The answer of each that was given while a frame waited for its next hop's address.
    std::map<std::uint32_t, Time> parkedAt_{};
    // Of the peer's address by the station, and of the station's by the peer (parkedBehindLoss).
    Resolutions ourResolutions_{};
    Resolutions peerResolutions_{};
    // The last of any of the peer's; and when an acknowledgement alone of the peer's left it last.
    std::optional<Time>           limitAt_{};
    std::map<std::uint32_t, Time> answeredAt_{};
    std::vector<Slot>             connections_{};
    std::vector<Slot>             halfOpen_{};
    Time                          lastPass_{};
    std::uint64_t                 stalls_{0};
    std::uint64_t                 spurious_{0};   // the station's tcp_spurious_timeouts
    std::optional<Time>           stalledAt_{};   // when a counter of a stall last moved
    std::uint32_t                 timeouts_{0};
    HoldsAck                      peerHoldsAck_{};
    std::uint32_t                 ackDelayed_{0};
    std::optional<std::string>    finding_{};
};

// The acknowledgements alone a station is given that are numbered at the octet of the zero-window probe the peer
// sent just before - the only segments without data a station refuses on a wire that loses, damages, doubles and
// reorders nothing (SimTransfer.hpp: tcp_rx_empty_out_of_window).
//
// A sender probing a shut window sends one octet of new data (RFC 9293 section 3.8.6.1) and does not move SND.NXT
// over it: BSD's tcp_output ("Persist case, update snd_max but since we are in persist mode (no window) we do not
// update snd_nxt"), and this stack's (Tcp::resendOldest raises only sndMax). Its acknowledgements alone go out at
// SND.NXT while it persists - BSD's tcp_output ("if we are in persist state, snd_max might reflect one byte beyond
// the right edge of the window, so use snd_nxt in that case"), Tcp::sendAck -, at the probe octet. One that leaves
// before the probe's answer comes back - an acknowledgement of the peer's own data - crosses it. Where the window
// had opened, the peer took the octet and acknowledged it before the crossing acknowledgement arrived: that one now
// ends before RCV.NXT and the peer's RCV.WUP, and is not acceptable (RFC 9293 section 3.10.7.4, table 5: "RCV.NXT =<
// SEG.SEQ"; Linux v6.12 net/ipv4/tcp_input.c, tcp_sequence: "before(TCP_SKB_CB(skb)->end_seq, tp->rcv_wup)"). Where
// the window was still shut, or the octet taken but not yet acknowledged, it lies at RCV.WUP and is taken.
//
// One crosses (count): a segment without data, SYN, FIN or RST, with the ACK bit, at the sequence number of a
// segment of one octet, the last segment with data the station was given on the connection. An acknowledgement alone
// anywhere else behind RCV.NXT is numbered behind what its sender sent - a sender's bug - and is not counted. Of
// those, the station refuses (refusable) the ones that lie before its RCV.WUP as its stack reads them: decided per
// crossing from the connection's RCV.WUP at that moment (Station::onReceived), not from the acknowledgements on the
// wire - the station's acknowledgement of the octet may leave after a crossing it read before (the octet and the
// crossing handed over in one pass), or wait in the driver's ring while it reads one. Its refusals of such segments,
// not a bound: a count of all crossings would excuse as many other refusals as crossings it took.
class ProbeCrossings {
public:
    // Every frame the station's link hands its stack, just before the stack reads it (Station::onReceived): the
    // peer's segments in the order the station takes them in, and `stack`, the station's, as it judges them.
    template<typename Stack>
    void received(std::span<std::byte const> frame,
                  Stack const&               stack) {
        auto const segment = WireCheck::FlowCheck::read(frame);
        if(!segment) { return; }
        auto const connection = segment->keyFor(/*sent=*/false);
        if(segment->length != 0) {
            if(segment->length == 1 && !segment->syn && !segment->fin && !segment->rst) {
                probeAt_[connection] = segment->seq;
            } else {
                probeAt_.erase(connection);
            }
            return;
        }
        if(!segment->ackFlag || segment->syn || segment->fin || segment->rst) { return; }
        auto const probe = probeAt_.find(connection);
        if(probe == probeAt_.end() || probe->second != segment->seq) { return; }
        ++count_;
        if(behindRcvWup(stack, *segment)) { ++refusable_; }
    }

    // The acknowledgements that crossed a probe octet so far.
    [[nodiscard]] std::uint32_t count() const { return count_; }

    // Of them, the ones the station refuses: they lay before its RCV.WUP as it read them.
    [[nodiscard]] std::uint32_t refusable() const { return refusable_; }

private:
    // Sequence numbers compared modulo 2^32 (RFC 9293 section 3.4): `a` lies after `b`.
    [[nodiscard]] static constexpr bool after(std::uint32_t a,
                                              std::uint32_t b) {
        return static_cast<std::int32_t>(a - b) > 0;
    }

    // Whether `segment`, a segment without octets, ends before the RCV.WUP of the station's connection it is for -
    // Tcp::acceptability's first test, Linux's tcp_sequence. None open on its ports: nothing to refuse it by.
    template<typename Stack>
    [[nodiscard]] static bool behindRcvWup(Stack const&                         stack,
                                           WireCheck::FlowCheck::Segment const& segment) {
        for(auto const& connection : stack.tcp.conns) {
            if(connection.state != Kvasir::Net::TcpState::closed
               && connection.localPort == segment.destinationPort
               && connection.remotePort == segment.sourcePort)
            {
                return after(connection.rcvWup.value(), segment.seq);
            }
        }
        return false;
    }

    // By connection: the sequence number of the one octet the last segment with data carried, while it carried one.
    std::map<WireCheck::FlowCheck::Key, std::uint32_t> probeAt_{};
    std::uint32_t                                      count_{0};
    std::uint32_t                                      refusable_{0};
};

}   // namespace NetSim

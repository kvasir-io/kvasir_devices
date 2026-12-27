#pragma once
// One TCP connection: everything the protocol remembers about it, and the whole
// interface an application sees.
//
// Deliberately separate from the engine in Tcp.hpp. This file is the *record* -
// sequence spaces, timers, congestion state, the two queues - plus the methods
// that only touch those queues and flags (`send`, `receive`, `close`, and the
// borrowing views). Everything that reads or writes the wire lives in the
// engine, so the two can be read, and reasoned about, one at a time.
//
// The size of this object is the size of the stack: multiply it by
// `Traits::tcp.connections` and that is where the RAM went. Which is why the
// optional protocol state is elided rather than merely unused when a feature is
// off (see TcpTypes.hpp), and why the queues can be told to share one arena
// instead of each owning a full window (see NetTraits.hpp).

#include "kvasir/Net/ArenaRing.hpp"
#include "kvasir/Net/BufferArena.hpp"
#include "kvasir/Net/ByteRing.hpp"
#include "kvasir/Net/Durations.hpp"
#include "kvasir/Net/Hot.hpp"
#include "kvasir/Net/HybridRxQueue.hpp"
#include "kvasir/Net/Instant.hpp"
#include "kvasir/Net/IpAddr.hpp"
#include "kvasir/Net/NetTraits.hpp"
#include "kvasir/Net/RttEstimator.hpp"
#include "kvasir/Net/TcpTypes.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>
#include <type_traits>

namespace Kvasir::Net {

// The plain-value part of a connection: every field whose reset IS
// value-initialisation (or a default member initialiser). Split out so that
// `resetState()` can assign a fresh `TcpConnectionState{}` instead of zeroing
// ~40 fields by hand - the hand-written list forgot the delayed-ACK fields
// within a week of their addition, and a field added HERE cannot be forgotten,
// because assignment resets whatever the struct holds. Only the rings, the
// arena binding, and `portClass` live outside: the rings need clear()/
// release_all() rather than reconstruction, and `portClass` is the slot's
// role, assigned by the pool, not per-connection protocol state.
//
// The split moves every scalar ahead of the rings, which changes the object
// layout. MEASURED (wired board, aggregate echo, 3+3 runs each): 9.94 Mbit/s
// before, 9.85 after - a stable -1 %, accepted for the cannot-forget-a-field
// guarantee. For scale, padding alone has swung this link 12 %.
// A tail loss probe (RFC 8985 section 7): the timer that sends one, and what is remembered of one that is out.
// Present only with Traits::tcpLossProbe.
template<typename Clock>
struct TcpLossProbeState {
    Instant<Clock> at{};                    // the probe timeout (PTO); not set: none scheduled
    Seq            end{};                   // SND.NXT when the probe left (TLP.end_seq)
    bool           out{false};              // a probe is unacknowledged
    bool           retransmission{false};   // it repeated data (TLP.is_retrans)
    bool rttSince{false};   // a round trip was measured since the last probe, or since the start

    // Loss detection by time (RFC 8985 section 6):
    bool reorderingSeen{
      false};   // a hole filled without our sending it again (RACK.reordering_seen)
    bool         dsackRoundOpen{false};   // a DSACK was seen in the round that ends at dsackRound
    std::uint8_t reorderMultiplier{1};    // RACK.reo_wnd_mult
    std::uint8_t reorderPersist{
      0};   // recoveries until the multiplier goes back (RACK.reo_wnd_persist)
    // The hole's lost retransmission was counted and the window halved; its sending is due.
    bool lostTaken : 1 {false};
    // A repair of this recovery has arrived: what was sent before it and is not reported is lost.
    bool overtaken : 1 {false};
    Seq  dsackRound{};   // RACK.dsack_round
    Instant<Clock>
      reorderAt{};   // when what lies below the peer's report is taken as lost; not set: no hole

    // A retransmission that is lost in its turn (RFC 8985 figure 1, events 5c-7b), for the hole at SND.UNA - the
    // one that holds the acknowledgement back. What can prove it lost is the delivery of something sent AFTER it:
    Seq
      sentAfter{};   // SND.MAX when the first hole was sent again (at most): what lies above left after its repair
    Seq
      lastSentAfter{};   // SND.MAX when a hole was last sent again: what lies above left after every repair so far
    Seq
      laterHoles{};   // holes sent again from here up to the scoreboard's retxPtr left after the first one's repair
    std::uint32_t laterHolesOut{
      0};   // octets of those the peer had not reported holding when they left
    Instant<Clock>
      holeSentAt{};   // when a hole of this recovery was last sent again; not set: none was
    Instant<Clock>
      holeLostAt{};   // when that retransmission is taken as lost; not set: nothing says so

    // Section 7.1: on entering fast or RTO recovery the episode of a probe is over, and a hole that stood is now
    // being repaired. What was measured and learned of the path stays.
    // Nothing says a retransmission was lost any more: the next verdict is taken anew.
    void forgetVerdict() {
        holeLostAt.clear();
        lostTaken = false;
    }

    void close() {
        at.clear();
        reorderAt.clear();
        holeSentAt.clear();
        overtaken = false;
        forgetVerdict();
        out            = false;
        retransmission = false;
    }
};

struct TcpNoLossProbeState {};

// What the parts of loss recovery that act on the window remember (Traits::features.proportionalRate, forwardRto,
// duplicateSack). Present only with one of them.
struct TcpRecoveryState {
    // The acknowledgement being processed: octets on the scoreboard before it, and what it newly reported.
    std::uint32_t sackedBefore{0};
    std::int32_t  sackedStep{0};
    std::uint32_t ackedStep{0};

    // Proportional rate reduction (RFC 9937), for the episode that runs:
    std::uint32_t recoverFlight{0};   // RecoverFS
    std::uint32_t delivered{0};       // prr_delivered
    std::uint32_t out{0};             // prr_out
    Seq           lostEnd{};          // up to here data is known to be lost (for SafeACK)
    bool          byTime{false};      // time began it (RFC 8985): every hole counts as lost

    // F-RTO (RFC 5682 section 3): the step it waits in, 0 when it does not run; and how many octets above SND.UNA the
    // peer had reported before that step, and up to where - the timeout empties the scoreboard, and reported again they
    // are no news.
    std::uint8_t  forwardStep{0};
    std::uint32_t reported{0};
    Seq           reportedTo{};
    // The window to come back to: RFC 4015's pipe_prev, of the timeout or of the recovery.
    std::uint32_t pipePrev{0};

    // What was sent again, for the peer's reports of duplicates (RFC 3708):
    bool          undo{false};      // the last recovery may be taken back
    bool          undoOff{false};   // the network duplicates (A.4): not on this connection any more
    std::uint32_t undoOctets{0};    // sent again in it and not reported as a duplicate
    Seq           resentFrom{};     // the range that was sent again
    Seq           resentTo{};

    // A segment that arrived twice, to be reported with the next acknowledgement (RFC 2883); empty: none.
    TcpSackBlock duplicate{};
};

struct TcpNoRecoveryState {};

template<ClockLike Clock, NetTraitsLike Traits>
struct TcpConnectionState {
    using time_point = typename Clock::time_point;

    TcpState state{TcpState::closed};
    bool     used{false};   // slot owned by an application handle
    // Every field still as State{} left it: reset since its last use. Tcp::alloc() clears it when it hands the slot
    // out, so service() resets a closed slot once, not on every pass.
    bool           pristine{true};
    bool           isServer{false};   // arrived via a listener
    bool           accepted{false};   // already handed out by accept()
    bool           abortedFlag{false};
    TcpCloseReason closeReason{TcpCloseReason::none};
    // Application requests the engine acts on at its next pass.
    bool abortRequested{false};

    // The application has let go (Tcp::release) and octets of the peer's went unread, then or since, while part of the
    // answer was not acknowledged: the connection is reset once our FIN is (Tcp::processSynchronized).
    bool resetOwed{false};
    // Nagle off (RFC 896 / TCP_NODELAY): every send() goes out at once. For
    // request/response services, where Nagle against the peer's delayed
    // ACK is the classic 40 ms stall.
    bool nodelay{false};
    // connect(): give up at this time if still in SYN_SENT. Not set: the
    // retransmission budget decides (243 s with the default traits).
    Instant<Clock> connectDeadline{};

    IpAddr remoteIp{};
    // Ours, for this connection: the address the peer's SYN was sent to, or the one chosen for our SYN. Every
    // segment of the connection leaves from it (RFC 1122 section 4.2.3.7) - not from whatever source selection
    // would pick for the peer now, which is another address as soon as the host has more than one.
    SameFamilyAddress local{};
    std::uint16_t     localPort{};

    [[nodiscard]] constexpr IpAddr localIp() const { return local.as(remoteIp.family); }

    // After remoteIp: the two are of one family.
    constexpr void setLocalIp(IpAddr const& address) { local.set(address); }

    std::uint16_t remotePort{};

    // send sequence space
    Seq iss{};
    Seq sndUna{};
    Seq sndNxt{};
    // The highest sequence sent before a path-MTU report rewound snd_nxt
    // (Tcp::onPathMtu); at or behind snd_una otherwise. ACKs are judged
    // against the higher of the two (Tcp::highestSent), as BSD's snd_max.
    Seq sndMax{};
    // The peer's advertised window, already scaled - so it no longer fits in
    // the 16 bits the header carries.
    std::uint32_t sndWnd{};
    // The largest window the peer has offered, scaled: RFC 9293 section 3.10.7.4's MAX.SND.WND. An acknowledgement up
    // to that far behind SND.UNA is acceptable (RFC 5961 section 5.2) - the window offered now may be far smaller.
    std::uint32_t sndWndMax{};
    // When a segment that the peer's window cuts short is sent all the same; set while one is held.
    Instant<Clock> cutSegmentDueAt{};
    // The sequence and acknowledgment numbers of the segment that last set `sndWnd` (RFC 9293 section 3.10.7.4:
    // SND.WL1, SND.WL2). Only a segment at least as new sets it again: one the network held back carries the
    // window of its time.
    Seq sndWl1{};
    Seq sndWl2{};
    // Window scale (RFC 7323), negotiated in the handshake. `sndShift` is
    // applied to windows we receive; `rcvShift` to the one we advertise.
    // Both stay zero unless *both* ends offered the option.
    std::uint8_t sndShift{0};
    std::uint8_t rcvShift{0};
    bool         wscaleOk{false};

    // Optional protocol state, elided entirely when the feature is compiled
    // out (see TcpTimestampState / TcpSackScoreboard in TcpTypes.hpp). Their
    // default-constructed value is their reset() value, so aggregate
    // assignment resets them like everything else here.
    using TsState
      = std::conditional_t<Traits::tcpTimestamps, TcpTimestampState, TcpNoTimestampState>;
    using SackState = std::
      conditional_t<Traits::tcpSack, TcpSackScoreboard<Traits::tcpSackBlocks>, TcpNoSackState>;

    [[no_unique_address]] TsState   ts{};
    [[no_unique_address]] SackState sack{};
    using ProbeState
      = std::conditional_t<Traits::tcpLossProbe, TcpLossProbeState<Clock>, TcpNoLossProbeState>;
    [[no_unique_address]] ProbeState probe{};
    using RecoveryState
      = std::conditional_t<Traits::tcpRecoveryExtras, TcpRecoveryState, TcpNoRecoveryState>;
    [[no_unique_address]] RecoveryState recovery{};
    // receive sequence space. `rcvWup`: RCV.NXT as the last acknowledgement put on the wire had it (Linux's
    // rcv_wup), the left edge of RFC 9293's first step for what a segment says besides its octets
    // (Tcp::acceptability), and RFC 7323's Last.ACK.sent (Tcp::recordTimestamp). What lies between it and RCV.NXT
    // the peer sent before it heard of what arrived since - its duplicate acknowledgements among it. (Beside RCV.NXT
    // it takes what was padding.)
    Seq           rcvNxt{};
    Seq           rcvWup{};
    std::uint16_t mss{defaultIpv4Mss};
    // The peer's SYN carried an MSS option. Distinguishes a negotiated MSS
    // that happens to equal the RFC 1122 default from one never negotiated.
    bool mssFromPeer{false};
    // After timeouts made the segment size smaller with no word from the path (Tcp::retransmit's
    // black-hole detection): the size it had (`mssFull`, 0: nothing to go back to), when a full-size segment is
    // tried again (`mssProbeAt`), and while one is out, the size to fall back to and where it starts. While three
    // timeouts in a row have the size on trial (Tcp::suspectBlackHole): the size on trial (`mssOnTrial`, 0: none) and
    // how many full-size tries timed out since, each after the smaller size got through (`mssTrialFails`).
    std::uint16_t  mssFull{0};
    std::uint16_t  mssProbeFallback{0};
    bool           mssProbing{false};
    std::uint8_t   mssTrialFails{0};
    std::uint16_t  mssOnTrial{0};
    Seq            mssProbeSeq{};
    Instant<Clock> mssProbeAt{};
    std::uint16_t  lastAdvWnd{0};   // window we last advertised (for reopen detection)
    // The right edge of the receive window as last put on the wire: RCV.NXT +
    // the advertised window, in sequence space. RFC 9293 section 3.8.6 (SHLD-14):
    // it is not to move left, and with a shared arena free_space() can fall
    // while RCV.NXT stands still - so the advertisement is floored at this.
    Seq        rcvAdv{};
    time_point openedAt{};    // when this slot was taken (half-open eviction order)
    time_point lastHeard{};   // the last segment of the peer's that was taken (Tcp::heard)

    // Until when it has a part of the link's receive ring (Tcp::receiving, Tcp::offeredWindow): tcpReceivingFor after
    // it was opened or octets of its came, a round trip's timeout after room was offered to it again - on a ring of two
    // frames also after octets that left some of its offer (Tcp::offeredAgain, Tcp::noteOctets). Of one that is `idle`:
    // until when room for a message of its is kept free, tcpReceivingFor after the last.
    // Kept only where the connections share one (TcpSizing::linkRxBytes).
    struct NoInstant {};

    [[no_unique_address]] std::conditional_t<Traits::tcpLinkRxBytes != 0, Instant<Clock>, NoInstant>
      receivingUntil{};

    // Its turns at the ring (Tcp::giveTurns): whether one has come and is not yet on the wire - the window update that
    // offers it goes out unasked -, whether it is among the receivers counted (Tcp::countReceivers), the count of turns
    // given when it had its last, and the largest segment the peer has sent: how many frames it fills a turn with. And
    // how many offers in a row it has let stand (Tcp::noteOctets), judged by the octets that came since the last one:
    // `idle` with the second. Once, a sender does too whose segment was lost, until its retransmission timer.
    // `withheld`: it has no part, and its last offer is less than tcpReceivingFor old (Tcp::partOfTheRing).
    // `rest`: what the last segment left of its offer, less than the largest; `leavesRest`: what came after was not
    // that rest, its sender leaves it.
    struct RingTurn {
        bool          due{false};
        bool          counted{false};
        bool          withheld{false};
        std::uint8_t  stood{0};
        std::uint16_t largest{0};
        std::uint16_t rest{0};
        bool          leavesRest{false};
        std::uint32_t number{0};
        std::uint32_t place{0};
        std::size_t   used{0};
        // Since when its offer stands: the last one, or what the octets judged last left of it. Not set: none, or one
        // counted in `stood`.
        Instant<Clock> offeredAt{};

        [[nodiscard]] bool idle() const { return stood > 1; }
    };

    [[no_unique_address]] std::conditional_t<Traits::tcpLinkRxBytes != 0, RingTurn, NoInstant>
      ringTurn{};
    // The last ACK advance, data accepted, window reopened, or service pass with nothing owed: where the user
    // timeout counts from (Tcp::withinUserTimeout).
    time_point lastProgress{};
    Instant<Clock>
      lastDataSent{};   // last segment with payload (RFC 5681 4.1 restart window); none yet: not set
    // When the neighbour cache was last told that the peer acknowledges what is sent (Tcp::applyAdvancingAck).
    Instant<Clock> reachabilityTold{};
    // When a segment that carries nothing and is not acceptable (Tcp::answerUnacceptable), or one that earned a
    // challenge ACK (Tcp::sendChallengeAck), was last answered: one such answer a connection every
    // tcpOutOfWindowAckInterval (Linux's last_oow_ack_time); not set: none yet.
    Instant<Clock> outOfWindowAckAt{};
    std::uint8_t   keepalives{0};   // unanswered keepalive probes

    // When the next keepalive probe may leave, one interval after the last (Tcp::keepalive): after a stall longer
    // than the probes' whole schedule every probe was due at once, and the connection gave up in one instant
    // without an answer the peer could have sent (Linux's tcp_keepalive_timer re-arms itself after each probe).
    // Nothing where keepalive is compiled out.
    struct NoKeepaliveTime {};

    [[no_unique_address]] std::conditional_t<(Traits::tcpKeepaliveIdle.count() != 0),
                                             Instant<Clock>,
                                             NoKeepaliveTime> keepaliveNextAt{};

    bool closeRequested{false};
    bool finSent{false};
    // Our SYN or FIN found no room at the driver (Tcp::stillOwed): the next pass sends it.
    bool controlOwed{false};
    // A repair of the fast recovery found no room at the driver or no packet: the next pass goes on with it
    // (Tcp::resumeRepair).
    bool repairOwed{false};
    Seq  finSeq{};
    bool peerClosed{false};

    // retransmission timer (covers the oldest unacked octet / SYN / FIN)
    bool         rtoRunning{false};
    time_point   rtoDeadline{};
    Millis32     rto{Traits::tcpRtoStart};
    std::uint8_t retries{};

    // Adaptive retransmission timeout (see RttEstimator.hpp).
    RttEstimator rtt{};

    // The segment currently being timed. Karn's algorithm: a sample is only
    // taken from a segment that was never retransmitted, otherwise an ACK is
    // ambiguous (it could be acknowledging either copy) and would corrupt the
    // estimate.
    bool       rttTiming{false};
    Seq        rttSeq{};   // sample completes once sndUna passes this
    time_point rttSentAt{};
    // A copy of our SYN or SYN-ACK waited behind the peer's neighbour resolution: the handshake gives no round-trip
    // sample (Tcp::sampleHandshake).
    bool handshakeParked{false};
    // New data of ours waits behind the next hop's resolution (Dispatch::parked): no more new data until it is known
    // (Tcp::sendData).
    bool waitsForNeighbour{false};

    // Fast retransmit: duplicate ACKs seen for the current sndUna.
    std::uint8_t dupAcks{};

    // Delayed acknowledgement state (RFC 1122 section 4.2.3.2).
    //
    // `ackDueAt` is when an ACK we chose to hold back must go out; not set
    // when nothing is pending.
    Instant<Clock> ackDueAt{};
    // BYTES, not segments. Counting only full-sized segments meant a sender
    // using anything smaller never reached the threshold, so every one of its
    // ACKs waited out the timer - measured at 3.78 Mbit/s upload against an
    // 8.0 floor, roughly half the un-delayed rate.
    std::uint32_t unackedBytes{};
    // Set by the receive phase when the stream is not contiguous; consumed and
    // cleared by the acknowledgement decision in the same pass.
    bool ackImmediately{};
    // An acknowledgement owed because the peer's part of the link's ring is used up (Tcp::acknowledge): it goes out
    // when this many service passes have run - the one in the poll that brought the segment, then the next, behind
    // the application's turn and the data that turn queued, which carries it instead. 0: none waits so.
    std::uint8_t ackAfterPasses{};
    // Octets of ours left since the acknowledgement of a second full segment last waited so: it waits once for each
    // answer. Only on a shared ring of three frames and more (Tcp::acknowledge).
    static constexpr bool ringOfThree
      = Traits::tcpLinkRxBytes != 0
     && Traits::tcpLinkRxBytes >= 3 * (Traits::tcpMss - (Traits::tcpTimestamps ? 12U : 0U));

    struct NoneWaits {};

    [[no_unique_address]] std::conditional_t<ringOfThree, bool, NoneWaits> sentSinceAckWaited{};
    // Its newest frame's number in the driver's staging ring, if that is a plain acknowledgement, else that of one that
    // has left (Tcp::takeOlderAcksPlace).
    [[no_unique_address]] std::
      conditional_t<Traits::txStagingReserve != 0, std::uint32_t, NoInstant> stagedAck{};
    // rcvNxt is held back short of data a SACK block reported (TcpOutOfOrder::storable); when the first
    // acknowledgement saying so was made (not set before), and its number in the driver's staging ring. The peer can
    // know once that frame has left: what it sends from rcvNxt on after that, it sends again; a copy that arrives
    // earlier, or in the instant the acknowledgement was made, was on its way before. One parked for the neighbour's
    // address (Dispatch::parked) is in no ring yet: the newest staged frame stands for it, and may have left already.
    bool           rxHeldBack{};
    Instant<Clock> rxHeldBackTold{};
    std::uint32_t  rxHeldBackFrame{};

    // Congestion control (RFC 5681). `sndWnd` is what the *peer* can accept;
    // `cwnd` is what the *path* has shown it can carry. Sending is bounded by
    // the smaller of the two - without cwnd the stack empties its whole send
    // buffer into the first round trip and discovers the path's capacity by
    // losing packets.
    std::uint32_t cwnd{};
    std::uint32_t ssthresh{};   // slow start below this, congestion avoidance above
    bool          fastRecovery{false};
    Seq recover{};   // snd_nxt when loss was detected (NewReno), or when the timer ran out
    // Since a retransmission timeout: what was in flight then - up to `recover` - goes again in slow start as it is
    // acknowledged (Tcp::repairAfterTimeout). `repairNext` is the next of it.
    bool rtoRecovery{false};
    Seq  repairNext{};
    Instant<Clock>
      timeWaitDeadline{};   // the end of TIME-WAIT, or of FIN-WAIT-2's wait: each peer segment restarts it
};

// ---------------------------------------------------------------------------
// ScopedRingView - the move-only window a connection hands out onto one of its
// queues.
//
// The read and the write view are the same object with three substitutions:
// what the window is a span OF, whether the pending count starts at everything
// or at nothing, and what handing it back means to the queue underneath. That
// last one is a captureless generic lambda so its body is checked where the
// view is used rather than where the alias is written - which is inside
// TcpConnection's own definition, before the type is complete.
//
// `conn_` doubles as the armed flag: a moved-from or already-released view has
// none, so a queue is never told twice about the same bytes.
// ---------------------------------------------------------------------------
namespace Detail {
    inline constexpr auto consumeReceived
      = [](auto& conn, std::size_t count) { conn.rx.consume(count); };
    inline constexpr auto commitSent = [](auto& conn, std::size_t count) { conn.tx.commit(count); };
}   // namespace Detail

template<typename Connection, typename Byte, bool PendingIsEverything, auto HandBack>
class [[nodiscard]] ScopedRingView {
public:
    ScopedRingView() = default;

    ScopedRingView(Connection&     conn,
                   std::span<Byte> bytes)
      : conn_{&conn}
      , bytes_{bytes}
      , pending_{PendingIsEverything ? bytes.size() : 0} {}

    ScopedRingView(ScopedRingView&& other) noexcept
      : conn_{other.conn_}
      , bytes_{other.bytes_}
      , pending_{other.pending_} {
        other.conn_ = nullptr;
    }

    ScopedRingView& operator=(ScopedRingView&& other) noexcept {
        if(this != &other) {
            release();
            conn_       = other.conn_;
            bytes_      = other.bytes_;
            pending_    = other.pending_;
            other.conn_ = nullptr;
        }
        return *this;
    }

    ScopedRingView(ScopedRingView const&)            = delete;
    ScopedRingView& operator=(ScopedRingView const&) = delete;

    ~ScopedRingView() { release(); }

    [[nodiscard]] explicit operator bool() const { return !bytes_.empty(); }

    [[nodiscard]] std::span<Byte> bytes() const { return bytes_; }

    [[nodiscard]] std::size_t size() const { return bytes_.size(); }

    // Hand back fewer bytes than the window holds - for a read, the rest stay
    // queued and are offered again next time; for a write, the rest are the
    // part of the window that was never filled in.
    void commit(std::size_t count) { pending_ = std::min(count, bytes_.size()); }

    void commit() { pending_ = bytes_.size(); }

    // Hand back none: put everything back. For a reader that looked at the
    // data and decided it cannot deal with it yet.
    void keep() { pending_ = 0; }

private:
    [[NET_WARM]]
    void release() {
        if(conn_ != nullptr && pending_ > 0) { HandBack(*conn_, pending_); }
        conn_ = nullptr;
    }

    Connection*     conn_{nullptr};
    std::span<Byte> bytes_{};
    // For a read view the constructor starts this at everything it handed out -
    // destroying a view means the bytes were taken. Zero then only covers the
    // empty default-constructed view, which has nothing to consume.
    std::size_t pending_{0};
};

template<ClockLike Clock, NetTraitsLike Traits = DefaultNetTraits>
struct TcpConnection : TcpConnectionState<Clock, Traits> {
    using time_point = typename Clock::time_point;
    using State      = TcpConnectionState<Clock, Traits>;

    // The base is dependent, so its members are named here once for the
    // methods below; the engine reaches them through the object and needs
    // none of this.
    using State::abortedFlag;
    using State::abortRequested;
    using State::closeReason;
    using State::closeRequested;
    using State::cwnd;
    using State::fastRecovery;
    using State::nodelay;
    using State::peerClosed;
    using State::rto;
    using State::rtt;
    using State::sndNxt;
    using State::sndUna;
    using State::sndWnd;
    using State::state;
    using State::used;

    // The queues. Which implementation depends on the traits: a contiguous
    // array owned for the life of the connection, or a chain of blocks
    // borrowed from an arena shared with every other connection. TCP itself is
    // written against the interface and never learns which it has.
    using Arena = std::conditional_t<Traits::tcpSharedArena,
                                     BufferArena<Traits::tcpArenaBlockBytes,
                                                 Traits::tcpArenaBlocks,
                                                 Traits::faultInjection,
                                                 Traits::tcpArenaPromised>,
                                     NullArena>;
    // The rings start with no reservation: reserveBuffers() gives one, and
    // until it has the connection holds no place among the reserving ones
    // (holdsReservation).
    using TxRing
      = std::conditional_t<Traits::tcpSharedArena,
                           ArenaRing<Arena, Traits::tcpTxBytes, 0, Traits::tcpArenaFloor>,
                           ByteRing<Traits::tcpTxBytes>>;
    using RxStorage = std::conditional_t<
      Traits::tcpSharedArena,
      ArenaRing<Arena, Traits::tcpRxBytes, 0, Traits::tcpArenaFloor, Traits::tcpArenaRxFirst>,
      ByteRing<Traits::tcpRxBytes>>;
    // Wraps the ring so a large segment can be kept in the packet it arrived
    // in instead of being copied. `tcpRxKeepPacketBytes = 0` turns the hybrid
    // off and leaves a plain ring.
    using RxRing = HybridRxQueue<RxStorage,
                                 Traits,
                                 Traits::tcpRxBytes,
                                 Traits::tcpRxChunks,
                                 Traits::tcpRxKeepPacketBytes>;

    // Whichever way the conditionals resolved, the result must speak the
    // queue surface the engine uses unconditionally.
    static_assert(ByteQueueLike<TxRing> && ByteQueueLike<RxRing>);

    TxRing tx{};   // front byte has seq == sndUna
    RxRing rx{};   // in-order received data for the app

    // Hand the queues their storage. A no-op without a shared arena.
    void bindArena([[maybe_unused]] Arena& arena) {
        if constexpr(Traits::tcpSharedArena) {
            tx.bind(arena);
            rx.bind(arena);
        }
    }

    // What this connection is for. A service connection - an admin port, a
    // command session - exchanges a few hundred bytes and then waits; a bulk
    // one moves a stream. The difference is what it may reserve from the
    // shared arena, and that is the largest single line in the stack's memory.
    PortClass portClass{PortClass::bulk};

    // Claim the guaranteed minimum, so this connection can always make
    // progress even when the arena is otherwise empty.
    //
    // Of the service connections one at a time holds the pair of blocks the
    // arena keeps for them (holdsPair), and another reserves nothing. That one
    // may then have to wait for a block, which costs it a round trip on a busy
    // device - acceptable for a command session, and the reason the bulk
    // connections keep their reservation is that it is what guarantees the
    // arena drains at all.
    //
    // Whether this connection has TAKEN a reservation, and so a place among the
    // reserving connections (Tcp::mayReserve): reserveBuffers() gave it one, at
    // the third leg or on a later service pass. Not before - the rings start
    // with none (resetState) - so an open in SYN-SENT or SYN-RECEIVED holds no
    // place, nor does the connection asking at its third leg. Linux charges a
    // handshake as little: a request sock's SYN-ACK is charged to no memory
    // account (net/ipv4/tcp_output.c, tcp_make_synack -> net/core/sock.c,
    // skb_set_owner_w: a socket that is not a full one takes no sk_wmem_alloc),
    // an open in SYN-SENT the one SYN it queues (tcp_output.c, tcp_connect:
    // tcp_stream_alloc_skb, forced), and a child starts with nothing reserved
    // (net/core/sock.c, sk_clone_lock: sk_forward_alloc, sk_reserved_mem zero).
    //
    // Either ring's: once one direction has ended (sendsMore, receivesMore) only the other keeps a reservation - a
    // connection in CLOSE-WAIT keeps its place for what the application still sends.
    [[gnu::always_inline]] [[nodiscard]] bool holdsReservation() const {
        if constexpr(Traits::tcpSharedArena) {
            return used && portClass != PortClass::service
                && (rx.reserved() != 0 || tx.reserved() != 0);
        } else {
            return false;
        }
    }

    // The pair of blocks the arena keeps for the service class (BufferArena::keepPair).
    [[nodiscard]] bool holdsPair() const {
        if constexpr(Traits::tcpSharedArena) {
            return portClass == PortClass::service && rx.reserved() + tx.reserved() != 0;
        } else {
            return false;
        }
    }

    // It becomes this connection's: only a peer's, the way in, and while no other holds it (Tcp::takePair).
    void reservePair() {
        if constexpr(Traits::tcpSharedArena) {
            tx.setReserved(sendsMore() ? 1U : 0U, true);
            rx.setReserved(receivesMore() ? 1U : 0U, true);
            topUpBuffers();
        }
    }

    // Whether the application may still queue octets to send: it holds the handle and has not closed. Not after close
    // (RFC 9293 section 3.10.2: SEND in FIN-WAIT-1, FIN-WAIT-2, CLOSING, LAST-ACK and TIME-WAIT returns "error:
    // connection closing"), and not once the handle is gone: an open let go in its handshake is aborted on the next
    // service pass, not closed (Tcp::release), and a SYN-ACK before that pass established it with the send ring's
    // reservation - beside the cap's, a connection without its handle not being among the reserving ones.
    [[nodiscard]] bool sendsMore() const { return used && !closeRequested; }

    // Whether octets may still arrive for the application to read: it holds the handle and the peer's FIN has not
    // come (RFC 9293 section 3.10.7.4, seventh step: in CLOSE-WAIT, CLOSING, LAST-ACK and TIME-WAIT "a FIN has been
    // received from the remote side. Ignore the segment text.").
    [[nodiscard]] bool receivesMore() const { return used && !peerClosed; }

    // Arena blocks this connection holds across both rings. Zero without a
    // shared arena, where the rings own their storage outright.
    [[nodiscard]] std::size_t arenaBlocksHeld() const {
        if constexpr(Traits::tcpSharedArena) {
            return rx.blocksHeld() + tx.blocksHeld();
        } else {
            return 0;
        }
    }

    // A ring whose direction has ended takes none (finishReservations).
    void reserveBuffers(bool allowed = true) {
        if constexpr(Traits::tcpSharedArena) {
            bool const place = portClass != PortClass::service && allowed;
            tx.setReserved(place && sendsMore() ? Traits::tcpArenaReserved : 0);
            rx.setReserved(place && receivesMore() ? Traits::tcpArenaReservedRx : 0);
            tx.reserve();
            rx.reserve();
        }
    }

    // A direction has ended - the application closed (sendsMore), the peer's FIN came (receivesMore), the
    // application let go of the handle (both): its ring's reservation goes. What the ring still holds stays until
    // it is acknowledged or read, each block going back as that happens and the empty ring keeping none
    // (ArenaRing::consume), and with both reservations gone so is the connection's place among the reserving ones
    // (holdsReservation).
    //
    // The reservation is there so that a connection can always move its next octet; a direction that has ended has
    // none to move. Kept, it outlived its use by as long as the close took: a passive close's LAST-ACK held both
    // rings' reservations until the FIN was acknowledged - up to the retransmission budget, minutes - an active
    // close's FIN-WAIT-1 and FIN-WAIT-2 the send ring's, TIME-WAIT all of them for its linger, and a connection
    // closed in order all of them until its handle went. And a connection whose handle went no longer counted
    // among the reserving ones while still holding its reservation: the next connections took theirs beside it,
    // more than the cap bounds the arena for. Linux keeps no queue for a connection in TIME-WAIT
    // (net/ipv4/tcp_minisocks.c, tcp_time_wait: an inet_timewait_sock replaces the socket, tcp_done ends it) and
    // flushes the receive queue of a socket its application closes (net/ipv4/tcp.c, __tcp_close).
    [[NET_COLD]] void finishReservations() {
        if constexpr(Traits::tcpSharedArena) {
            if(!sendsMore()) { tx.setReserved(0); }
            if(!receivesMore()) { rx.setReserved(0); }
        }
    }

    // The application has let go of the handle (Tcp::release): nobody reads what waits in the receive queue, and its
    // packets and blocks go back at once. They used to stay until the slot was recycled, through FIN-WAIT and all of
    // TIME-WAIT: a server that answers before it has read the whole request (431, 413) and closes kept the unread rest
    // in the packets it had come in, and with them the pool's few large ones, for seconds after everything was said.
    // Linux empties the receive queue of a socket its application closes as well (net/ipv4/tcp.c, __tcp_close).
    [[NET_COLD]] void stopReading() { rx.forget(); }

    // Octets of the stream, in order, for the application: into the receive queue - or past it, once nobody reads it
    // (stopReading): acknowledged and counted against the window as ever, kept nowhere. Returns how many went: past
    // it all of them, for nothing there can be short of room.
    std::size_t queueReceived(std::span<std::byte const> octets) {
        return used ? rx.push_back(octets) : rx.pass(octets.size());
    }

    // Its peer has stopped delivering and another connection needs its place (Tcp::yieldPlace): both reservations
    // go, and with them its place among the reserving connections (holdsReservation); the rings are empty, so every
    // block goes back at once. Tcp's service pass reserves again (reserveBuffers) once a place is free.
    [[NET_COLD]] void idleReservations() {
        if constexpr(Traits::tcpSharedArena) {
            rx.setReserved(0);
            tx.setReserved(0);
        }
    }

    // Whether it has a reservation and every block of it, so that a pass has nothing to claim for it
    // (Tcp::restoreReservation). Of what the rings know, and inlined: asked of every connection in every pass.
    [[gnu::always_inline]] [[nodiscard]] bool reservationInHand() const {
        if constexpr(Traits::tcpSharedArena) {
            return used && rx.reserved() + tx.reserved() != 0 && rx.blocksHeld() >= rx.reserved()
                && tx.blocksHeld() >= tx.reserved();
        } else {
            return true;
        }
    }

    // Take any reserved block this connection is still missing.
    //
    // reserveBuffers() runs ONCE, when the connection becomes established, and
    // ArenaRing::reserve() takes what it can and gives up silently. A
    // connection established while the slab was empty therefore holds nothing
    // at all, for ever: it can only write in the moments some other connection
    // happens to leave a block spare, which is precisely what a starved arena
    // never does. Called from the service pass while a block is missing
    // (reservationInHand).
    void topUpBuffers() {
        if constexpr(Traits::tcpSharedArena) {
            tx.reserve();
            rx.reserve();
        }
    }

    // Give every borrowed block back. Called when the slot is recycled: a
    // connection that keeps its blocks after closing is a slow leak of the
    // resource every other connection depends on.
    void releaseBuffers() {
        if constexpr(Traits::tcpSharedArena) {
            tx.releaseAll();
            rx.releaseAll();
        }
    }

    // The connection was aborted (Tcp::abort: a reset, the retransmission limit, the user timeout, keep-alive,
    // FIN-WAIT-2's deadline, the link or the address gone, the application's abort, an open that timed out or was
    // refused), in whatever state - FIN-WAIT-1, CLOSING and LAST-ACK hold data too, the FIN going out behind it: it
    // sends nothing again. Its send queue goes at once - what was never sent, what the peer never acknowledged, the
    // block kept in reserve - as RFC 9293 section 3.10.4 (ABORT) asks ("all segments queued for transmission (except
    // for the RST formed above) or retransmission should be flushed") and Linux purges the write queue of a connection
    // it ends that way (tcp_input.c, tcp_done_with_error: tcp_write_queue_purge, then tcp_done; tcp_reset and
    // tcp_timer.c's tcp_write_err end one through it). What arrived stays for the application to read - that function
    // purges the write queue alone - but the receive queue's reservation goes, so each block goes back as the data in
    // it is read, and with it the connection's place among the reserving connections (holdsReservation). A client
    // connection its server reset at the server's retransmission limit held 13 of a scarce client's 32 blocks until
    // its handle was released.
    [[NET_COLD]] void abortBuffers() {
        if constexpr(Traits::tcpSharedArena) {
            tx.setReserved(0);
            rx.setReserved(0);
        }
        tx.clear();
    }

    // ---- application API (only touches rings/flags; the Tcp engine does IO) --

    [[nodiscard]] bool established() const { return state == TcpState::established; }

    [[nodiscard]] bool closed() const { return state == TcpState::closed; }

    [[nodiscard]] bool aborted() const { return abortedFlag; }

    // Why the connection ended (none while it is open).
    [[nodiscard]] TcpCloseReason reason() const { return closeReason; }

    // The peer has sent its FIN: nothing more will arrive after what is
    // queued, and this side should finish and close(). Visible through
    // state == CloseWait, which no application should have to know.
    [[nodiscard]] bool peerHasClosed() const { return peerClosed; }

    // Tear the connection down now: a RST to the peer, the slot released
    // when the handle goes. For when the application has decided the peer is
    // misbehaving and a graceful FIN handshake is not owed. Acted on by the
    // engine's next service pass.
    void abort() { abortRequested = true; }

    // RFC 896 Nagle on (default) or off for this connection.
    void setNodelay(bool on) { nodelay = on; }

    // Our side can still send: Established or CloseWait, and no close()
    // pending. Exactly the condition sendView() tests - the handle's open()
    // is this, named.
    [[nodiscard]] bool open() const {
        return (state == TcpState::established || state == TcpState::closeWait) && !closeRequested;
    }

    // Bytes available to read / room to write. `sendSpace` and
    // `receiveSpace` carry their direction in the name; `writable` did not,
    // and sat beside `available` as if they were a pair.
    [[nodiscard]] std::size_t available() const { return rx.size(); }

    // How many bytes send() would take now: none where this side cannot send (open()) - before the connection is
    // established, after close(), once it is closed: an aborted connection's send queue is gone, and the arena room
    // it could still borrow is no room for it.
    [[nodiscard]] std::size_t sendSpace() const {
        if(!open()) { return 0; }
        if constexpr(Traits::tcpSharedArena) {
            return tx.freeSpace(sendGrowth());
        } else {
            return tx.freeSpace();
        }
    }

    // How far into the send queue the application's octets may take new blocks of a shared arena: the peer's
    // window from SND.UNA and one segment past its right edge. What lies beyond goes only into blocks the ring
    // already holds: it cannot leave before the peer reads, and blocks queued data holds go back only as it is
    // acknowledged. Unbounded, an echo connection whose peer had stopped reading held 16 of a 32-block arena in its
    // send ring and 12 in its receive ring, and an upload beside it moved 4.22 Mbit/s against 8.34 alone
    // (test_sim_arena_close). Linux bounds a socket's send queue by sk_sndbuf (include/net/sock.h,
    // __sk_stream_memory_free), raised for a writer waiting for room to twice the congestion window
    // (net/ipv4/tcp_input.c, tcp_data_snd_check -> tcp_check_space -> tcp_new_space -> tcp_sndbuf_expand) but not
    // under memory pressure (tcp_should_expand_sndbuf); under pressure a socket is guaranteed tcp_wmem[0], more only
    // while it uses less than the average (net/core/sock.c, __sk_mem_raise_allocated). An arena of a few dozen blocks
    // shared by every connection is always under pressure by that measure, and octets past the peer's window cannot
    // leave: what they are guaranteed here is a segment. A window that opens again lets the ring grow again. An
    // application must not wait for more room than a segment: past the window's edge there may never be more.
    [[nodiscard]] std::size_t sendGrowth() const { return std::size_t{sndWnd} + Traits::tcpMss; }

    // Room left in the receive queue - i.e. the window this connection will
    // advertise on its next segment. Worth having separately from
    // `available()`: when a transfer is slow, "how much is queued" and "how
    // much can still be offered" point at completely different causes, and
    // with a shared arena the second is not simply capacity minus the first.
    [[nodiscard]] std::size_t receiveSpace() const { return rx.freeSpace(); }

    // Send-side congestion state, for diagnostics. "The send queue is full"
    // has several very different causes - the peer's window, our congestion
    // window, or nothing being sent at all - and they are indistinguishable
    // from outside without these.
    struct SendDebug {
        std::uint32_t sndWnd{};     // what the peer last advertised, in bytes (scaled)
        std::uint32_t cwnd{};       // our congestion window
        std::uint32_t inFlight{};   // snd_nxt - sndUna
        std::uint32_t queued{};     // bytes sitting in the send ring
        Millis32      srtt{};       // smoothed round trip we measured
        Millis32      rto{};        // the timeout derived from it
        bool          recovery{};
    };

    [[nodiscard]] SendDebug sendDebug() const {
        return SendDebug{sndWnd,
                         cwnd,
                         sndNxt - sndUna,
                         static_cast<std::uint32_t>(tx.size()),
                         rtt.smoothed(),
                         rto,
                         fastRecovery};
    }

    // Queue data for transmission; returns bytes accepted (<= sendSpace()).
    // Dropping the return silently loses whatever the queue refused.
    [[nodiscard]] std::size_t send(std::span<std::byte const> data) {
        if(state != TcpState::established && state != TcpState::closeWait) { return 0; }
        if(closeRequested) { return 0; }
        if constexpr(Traits::tcpSharedArena) {
            return tx.push_back(data, sendGrowth());
        } else {
            return tx.push_back(data);
        }
    }

    // ---- borrowing interface ------------------------------------------
    //
    // `receive(span)` and `send(span)` each copy: one out of the receive queue
    // into the application's buffer, one out of the application's buffer into
    // the send queue. Neither copy is needed if the application is willing to
    // work in the stack's memory instead of its own.
    //
    // These hand out a window into the queue itself. Both are move-only and
    // scoped: the window is valid until the view is destroyed, and must not
    // outlive the poll iteration that produced it, because the next `poll()`
    // may append to, drain, or (for a shared arena) re-block the queue. Nor the
    // handle it came from: with that gone the queue's memory goes back at once
    // (stopReading).
    //
    // The two views commit differently, and the asymmetry is not an oversight:
    //
    //   * A ReadView consumes what it handed out when it is destroyed. The
    //     stack knows exactly how many bytes it gave you, and this matches
    //     `receive(span)`, which also consumes what it copied. It also makes
    //     the obvious loop terminate - a view that had to be committed by hand
    //     would spin forever on the same bytes if you forgot, which is a hang
    //     rather than the recoverable stall it might look like.
    //
    //   * A WriteView commits nothing unless told. The stack cannot know how
    //     many bytes you actually wrote, and committing the whole window would
    //     queue uninitialised memory for transmission.
    //
    // Both take an explicit count when you want part of it, and a ReadView can
    // be told to keep everything with `keep()`.

    // A window onto received bytes. `bytes()` is the contiguous run at the
    // front of the queue, which may be shorter than `available()` when the
    // queue wraps or spans blocks - loop until it comes back empty. Consumes
    // everything it handed out unless told otherwise.
    using ReadView = ScopedRingView<TcpConnection, std::byte const, true, Detail::consumeReceived>;

    // A window onto free space in the send queue. Fill `bytes()`, then commit
    // what was written; committed bytes are sent exactly as if they had been
    // passed to send(). Commits nothing on its own: the stack cannot know how
    // much you wrote, and guessing would put uninitialised memory on the wire.
    using WriteView = ScopedRingView<TcpConnection, std::byte, false, Detail::commitSent>;

    // Borrow the readable run at the front of the receive queue. Empty when
    // there is nothing to read.
    [[nodiscard]] ReadView receiveView() {
        if(rx.empty()) { return {}; }
        return ReadView{*this, rx.readable()};
    }

    // Borrow writable space in the send queue. Empty when the queue is full -
    // treat that exactly like send() returning 0.
    [[nodiscard]] WriteView sendView() {
        if(!open()) { return {}; }
        if constexpr(Traits::tcpSharedArena) {
            return WriteView{*this, tx.writable(sendGrowth())};
        } else {
            return WriteView{*this, tx.writable()};
        }
    }

    // Copy received bytes into `buffer`; returns the populated prefix.
    std::span<std::byte> receive(std::span<std::byte> buffer) {
        std::size_t const copied = std::min(buffer.size(), rx.size());
        (void)rx.peek(0, buffer.subspan(0, copied));   // sized: all of it
        rx.consume(copied);
        return buffer.subspan(0, copied);
    }

    // Request an orderly shutdown (FIN once all queued data is acked). Nothing more is sent after it: the send
    // ring's reservation goes (finishReservations).
    void close() {
        if(closeRequested) { return; }
        closeRequested = true;
        finishReservations();
    }

    // Reset to the idle/Closed state. Must NOT do `*this = TcpConnection{}`:
    // that value-initialises (zeroes) both ByteRing buffers. Assigning a fresh
    // base resets every protocol field - including any added later, and
    // `pristine` - while the rings are cleared in O(1) with their storage
    // untouched. `portClass` deliberately survives: it is the slot's role,
    // reassigned by the pool.
    void resetState() {
        // Hand borrowed blocks back before anything else. The slot's next connection starts as one in a slot never
        // used, without a reservation: every way a connection ends has given its own up by now
        // (finishReservations, abortBuffers).
        releaseBuffers();
        static_cast<State&>(*this) = State{};
        tx.clear();
        rx.clear();
    }
};

}   // namespace Kvasir::Net

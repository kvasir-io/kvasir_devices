#pragma once
// Congestion control (RFC 5681) and the retransmission timer (RFC 6298), as
// arithmetic over one connection: the congestion window and the flight, the
// MSS a connection advertises, accepts and fills, and arming, stopping and
// sampling the RTO.
//
// Static helpers over a TcpConnection, and a private base of the engine
// (Tcp.hpp), which calls them as its own members. What an ACK does to the
// window stays in the engine, because recovery also sends (onAckAdvanced,
// applyDuplicateAck, retransmit).

#include "kvasir/Net/Hot.hpp"
#include "kvasir/Net/NetTraits.hpp"
#include "kvasir/Net/TcpConnection.hpp"
#include "kvasir/Net/TcpTypes.hpp"

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>

namespace Kvasir::Net {

template<ClockLike Clock, NetTraitsLike Traits>
struct TcpCongestion {
    using time_point = typename Clock::time_point;
    using Conn       = TcpConnection<Clock, Traits>;

    // The floor under every MSS: path-MTU black-hole probing and a path-MTU
    // report (Tcp::retransmit, Tcp::onPathMtu) stop at it, and a peer's MSS
    // option is clamped to it (negotiatedMss). Tcp::minProbeMss names it.
    static constexpr std::uint16_t minProbeMss = 216;

    // ---- congestion control (RFC 5681) ------------------------------------
    //
    // The peer's advertised window says how much it can *receive*. It says
    // nothing about what the path between us can *carry*, and on a shared
    // radio link those are wildly different numbers. Without a congestion
    // window the stack empties its send buffer into the first round trip,
    // discovers the path's real capacity by losing packets, and then spends
    // the rest of the transfer retransmitting - which is both slower and a
    // burden on everything else sharing the link.

    static void startCongestionControl(Conn& connection) {
        connection.cwnd         = Traits::tcpInitialCwndSegments * connection.mss;
        connection.ssthresh     = 0xffffffffU;   // no limit known yet: start in slow start
        connection.fastRecovery = false;
        connection.dupAcks      = 0;
    }

    static std::uint32_t flightSize(Conn const& connection) {
        return connection.sndNxt - connection.sndUna;
    }

    // Never let the congestion window fall below one segment: at zero the
    // connection could never probe its way back out. One segment is what it
    // carries (effectiveMss): the MSS less the options let a second follow.
    [[NET_WARM]]
    static std::uint32_t effectiveCwnd(Conn const& connection) {
        return std::max<std::uint32_t>(connection.cwnd, effectiveMss(connection));
    }

    // Option bytes on an ordinary data segment, once everything is negotiated.
    static std::size_t dataOptionBytes(Conn const& connection) {
        if constexpr(Traits::tcpTimestamps) {
            return connection.ts.ok ? Traits::tcpDataOptionBytes : 0U;
        } else {
            return 0U;
        }
    }

    // The MSS we advertise and the most we will ever agree to: the link MTU
    // less the fixed headers of the family this connection runs over. The
    // trait is derived for IPv4's 20-byte header; an IPv6 header is 40, and
    // advertising the v4 number to a v6 peer put every full segment 20 bytes
    // over the path MTU until a Packet Too Big came back.
    static std::uint16_t ourMss(Conn const& connection) { return ourMssTo(connection.remoteIp); }

    static std::uint16_t ourMssTo(IpAddr const& remote) {
        return remote.isV6() ? static_cast<std::uint16_t>(Traits::tcpMss - 20) : Traits::tcpMss;
    }

    // RFC 9293 section 3.7.1 / RFC 1122 section 4.2.2.6 default when the
    // peer sends no MSS option: 536 for IPv4, 1220 for IPv6 (RFC 8200's
    // 1280 minimum MTU less 60).
    static std::uint16_t defaultMss(Conn const& connection) {
        return connection.remoteIp.isV6() ? std::uint16_t{1220} : defaultIpv4Mss;
    }

    // What a peer's MSS option becomes. Capped by ours, and FLOORED: an
    // option is a 16-bit field the peer fills in, and a peer that wrote 1
    // used to get one-byte segments with 52 bytes of header each and an ACK
    // from us every two bytes - one connection pinning the SPI bus. The
    // floor is the same one path-MTU black-hole probing stops at.
    static std::uint16_t negotiatedMss(Conn const&   connection,
                                       std::uint16_t peerMss) {
        if(peerMss == 0) { return defaultMss(connection); }
        // The floor never above the ceiling: std::clamp with lo > hi is undefined, and a link MTU under
        // 256 bytes (276 for an IPv6 peer) puts ourMss below minProbeMss.
        auto const ceiling = ourMss(connection);
        return std::clamp<std::uint16_t>(peerMss, std::min(minProbeMss, ceiling), ceiling);
    }

    // How much payload a segment may actually carry.
    //
    // RFC 6691: the MSS *option* advertises what fits after the FIXED 40 bytes
    // of IP and TCP header - every peer computes it that way, so `tcpMss` must
    // not change when options are enabled. Options come off here instead, when
    // deciding how much data to put in a segment.
    //
    // Getting this wrong does not fail loudly. The segment goes out 12 bytes
    // over the path MTU and is fragmented, or silently dropped by whatever on
    // the path has the smallest one - which looks exactly like a lossy link.
    static std::uint16_t effectiveMss(Conn const& connection) {
        std::size_t const opts = dataOptionBytes(connection);
        return static_cast<std::uint16_t>(connection.mss > opts + 1U ? connection.mss - opts : 1U);
    }

    // Halve the window and remember where we were: shared by both loss
    // signals, because both mean the same thing - the path is full. RFC 5681
    // equation (4), max (FlightSize / 2, 2*SMSS): SMSS as sent (effectiveMss).
    static void enterLoss(Conn& connection) {
        connection.ssthresh
          = std::max<std::uint32_t>(flightSize(connection) / 2, 2U * effectiveMss(connection));
    }

    // ---- the retransmission timer (RFC 6298) ------------------------------

    // tcpRtoMin on top of SRTT, as Linux has it (v6.12 net/ipv4/tcp_input.c, tcp_rtt_estimator: rttvar_us is never
    // below tcp_rto_min_us). As a floor under the sum it is none on a path longer than itself: at a steady 200 ms
    // RTTVAR decays to nothing, the timeout to 203 ms, and a delayed acknowledgement (RFC 9293 section 3.8.6.3) was a
    // loss.
    static Millis32 rtoFromEstimate(Conn const& connection) {
        return connection.rtt.timeout(Traits::tcpRtoMin,
                                      Traits::tcpRtoMax,
                                      Traits::tcpRtoStart,
                                      Traits::tcpRtoMin);
    }

    // Start timing a segment, unless one is already being timed. One sample
    // per round trip is all RFC 6298 asks for.
    static void startRttTiming(Conn&      connection,
                               Seq        seqAfter,
                               time_point now) {
        if(connection.rttTiming) { return; }
        connection.rttTiming = true;
        connection.rttSeq    = seqAfter;
        connection.rttSentAt = now;
    }

    // Complete a pending measurement if this ACK covers the timed segment.
    static void collectRttSample(Conn&      connection,
                                 time_point now) {
        if(!connection.rttTiming || !seqGeq(connection.sndUna, connection.rttSeq)) { return; }
        auto const elapsed
          = std::chrono::duration_cast<std::chrono::milliseconds>(now - connection.rttSentAt);
        connection.rttTiming = false;
        if(elapsed >= std::chrono::milliseconds{0}) { connection.rtt.sample(Millis32{elapsed}); }
    }

    // Restarted by every acknowledgement of new data (RFC 6298 (5.3)): per-frame code. RAM by itself - eight
    // callers, and RFC 6298 (5.7)'s floor in RttEstimator::timeout made it too large to be inlined into the hot ones.
    [[NET_HOT]] static void armRtoFresh(Conn&      connection,
                                        time_point now) {
        connection.rtoRunning  = true;
        connection.rto         = rtoFromEstimate(connection);
        connection.retries     = 0;
        connection.rtoDeadline = now + connection.rto;
    }

    static void stopRto(Conn& connection) {
        connection.rtoRunning = false;
        connection.retries    = 0;
        connection.rto        = Traits::tcpRtoStart;
    }
};

}   // namespace Kvasir::Net

#pragma once
// The listen backlog: inbound handshakes that have not completed, kept apart
// from the connection pool.
//
// A SYN to a listening port used to take a connection slot at once - a
// TcpConnection, rings and all - and wait in SYN-RECEIVED for the third leg.
// A SYN flood therefore owned the pool: every free slot held a handshake whose
// ACK, from an attacker, never comes, and each SYN reset a whole slot to take
// it. Here a half-open is a record of what the SYN said and what our SYN-ACK
// promised, a few dozen bytes; the slot is taken only when the handshake
// completes (Tcp::promote). A flood fills this table and nothing else: RFC
// 4987 section 3.5's SYN cache, "the full state allocation is delayed until
// the connection has been fully established".
//
// When the table is full the OLDEST half-open gives way to the new SYN and is
// dropped (counted, tcp_half_open_recycled) - the SYN cache's "when this
// limit is reached, the oldest entry is dropped", and section 3.4. Under a
// flood every entry is short-lived, but a client's handshake still gets a
// place; refusing new SYNs instead would let the flood's first entries lock
// every client out for their whole retransmission budget. RFC 4987 calls
// recycling alone "not a robust defense" against a fast flood into a small
// table, which is what a device's table is. No SYN cookies (section 3.6): a
// handshake beyond the table is lost, not encoded.
//
// Not one whose last SYN-ACK left less than `kept` ago (Tcp: tcpRtoMin): then
// the new SYN is dropped (tcp_syns_backlog_full) and its sender sends it again
// after its own timeout. A client that opens more connections at once than the
// table holds - twelve uploads into eight - had the first ones' half-opens
// taken over while their ACKs were on the way; the ACK found nothing and drew a
// reset, and the connection was gone. A dropped SYN only waits. What it costs
// under a flood: a client gets a place only while the flood is slower than one
// SYN per entry in `kept`, where before it was one per entry in the client's
// round trip. The LAST SYN-ACK, not the SYN: one sent again - for the peer's
// SYN repeated, or by the handshake's timer - has its ACK on the way as the
// first one had; counted from the SYN, a handshake whose first SYN-ACK was lost
// was the oldest just as it was answered again, and was taken over.

#include "kvasir/Net/Durations.hpp"
#include "kvasir/Net/Instant.hpp"
#include "kvasir/Net/IpAddr.hpp"
#include "kvasir/Net/NetTraits.hpp"
#include "kvasir/Net/TcpTypes.hpp"

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>

namespace Kvasir::Net {

template<ClockLike Clock>
struct TcpHalfOpen {
    using time_point = typename Clock::time_point;

    // Widest first, so a 64-bit time_point leaves no padding: 88 bytes, the
    // figure footprint() charges per entry.
    time_point openedAt{};   // when the SYN came
    // The next SYN-ACK retransmission (restartable): set to the time a SYN-ACK is sent plus `rto` each time one is
    // (Tcp::passiveOpen, sendOwedSynAcks, processHalfOpen, retransmitHalfOpen), so that it also says when the last one
    // was (lastSynAckAt) - also where that copy, or the first, still waits behind the peer's neighbour resolution: its
    // answer cannot be on the way sooner.
    time_point rtoDeadline{};
    // When the handshake last answered what a sender may forge: a reset in the window challenged (RFC 5961 section
    // 3.2), a segment outside it or one PAWS refuses acknowledged, the peer's SYN repeated answered with the SYN-ACK
    // again, any other SYN acknowledged. One of any each tcpOutOfWindowAckInterval, as Linux's request socket keeps one
    // last_oow_ack_time for all (tcp_check_req; Tcp::processHalfOpen). The SYN-ACKs of the retransmission timer leave
    // it alone.
    Instant<Clock> answeredAt{};
    Seq            irs{};        // the peer's initial sequence number: RCV.NXT is irs + 1
    Seq            iss{};        // ours: SND.NXT is iss + 1
    Seq            tsRecent{};   // the SYN's TSval: TSecr, PAWS (tsOk only)
    Millis32       rto{};
    std::uint16_t  localPort{};
    std::uint16_t  remotePort{};
    std::uint16_t  peerWindow{};   // the SYN's window, never scaled
    std::uint16_t  peerMss{};      // 0: the SYN had no MSS option
    std::uint16_t  window{};       // what our SYN-ACK advertised (the promise)
    IpAddr         remoteIp{};
    // The address the SYN was sent to: where the SYN-ACK comes from.
    SameFamilyAddress local{};
    std::uint8_t      peerWscale{noWscale};
    std::uint8_t      retries{};
    bool              active{false};
    // One octet for the six, so the record stays at 88 bytes. tsOk: the SYN offered timestamps, and so does our
    // SYN-ACK; sackOk: the same for SACK; synAckParked: a copy of our SYN-ACK waited behind neighbour resolution
    // (Tcp::sendSynAck); synAckRepeated: a repeated SYN drew the SYN-ACK again (Tcp::processHalfOpen); synAckOwed: the
    // driver's staging ring was full, or the arena had no blocks for the connection, and it goes when a frame has left
    // or there are some (Tcp::sendOwedSynAcks); synAckUnsent: none has left yet, and the peer knows nothing of ours.
    bool tsOk           : 1 {false};
    bool sackOk         : 1 {false};
    bool synAckParked   : 1 {false};
    bool synAckRepeated : 1 {false};
    bool synAckOwed     : 1 {false};
    bool synAckUnsent   : 1 {false};

    [[nodiscard]] constexpr IpAddr localIp() const { return local.as(remoteIp.family); }

    // When the last SYN-ACK left: what TcpBacklog::take ages the half-open by.
    [[nodiscard]] constexpr time_point lastSynAckAt() const {
        return rtoDeadline - std::chrono::milliseconds{rto};
    }

    // After remoteIp: the two are of one family.
    constexpr void setLocalIp(IpAddr const& address) { local.set(address); }
};

template<ClockLike Clock, std::size_t Size>
struct TcpBacklog {
    using Entry      = TcpHalfOpen<Clock>;
    using time_point = typename Clock::time_point;

    std::array<Entry, Size> entries{};

    // By the four of them, as a connection is found (Tcp::find): over IPv4 the host has one address and it is
    // not compared.
    [[nodiscard]] Entry* find(IpAddr const& localIp,
                              std::uint16_t localPort,
                              IpAddr const& remoteIp,
                              std::uint16_t remotePort) {
        for(auto& entry : entries) {
            if(entry.active && entry.localPort == localPort && entry.remotePort == remotePort
               && entry.remoteIp == remoteIp && (remoteIp.isV4() || entry.localIp() == localIp))
            {
                return &entry;
            }
        }
        return nullptr;
    }

    // A free entry, else the one whose last SYN-ACK left longest ago, if that
    // was `kept` or longer before `now` - `evicted` then says it was taken
    // over. Null for a table of size 0, and for a full one whose SYN-ACKs all
    // left later. One without a SYN-ACK yet gives way first, the oldest of them:
    // no ACK of its can be on the way, and SYNs that wait for blocks keep out
    // nobody there is a block for.
    template<typename Duration>
    [[nodiscard]] Entry* take(time_point now,
                              Duration   kept,
                              bool&      evicted) {
        evicted       = false;
        Entry* oldest = nullptr;
        for(auto& entry : entries) {
            if(!entry.active) { return &entry; }
            if(oldest == nullptr || (entry.synAckUnsent && !oldest->synAckUnsent)
               || (entry.synAckUnsent == oldest->synAckUnsent
                   && entry.lastSynAckAt() < oldest->lastSynAckAt()))
            {
                oldest = &entry;
            }
        }
        if(oldest == nullptr || (!oldest->synAckUnsent && now - oldest->lastSynAckAt() < kept)) {
            return nullptr;
        }
        evicted = true;
        return oldest;
    }

    [[nodiscard]] std::size_t pending() const {
        std::size_t count = 0;
        for(auto const& entry : entries) {
            if(entry.active) { ++count; }
        }
        return count;
    }

    void clear() {
        for(auto& entry : entries) { entry.active = false; }
    }
};

}   // namespace Kvasir::Net

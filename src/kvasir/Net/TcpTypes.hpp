#pragma once
// The vocabulary of TCP: the state names, the flag bits, sequence-space
// arithmetic, and the per-connection state that only exists when an optional
// feature is compiled in.
//
// It is a header of its own because all of it is used to *talk about* a
// connection - by the engine, by the tests, and by anything that inspects one -
// while none of it needs the connection, the queues or the stack. Sequence
// comparisons in particular are the subtlest thirty lines in the protocol and
// are worth being able to read, and test, on their own.

#include <array>
#include <concepts>
#include <cstddef>
#include <cstdint>

namespace Kvasir::Net {

// Why a connection ended. Every way out of the state machine sets one, so an
// application can tell "the peer closed" from "the peer reset us" from "we
// gave up" - all of which used to surface identically as closed().
enum class TcpCloseReason : std::uint8_t {
    none,              // still open, or never opened
    peerFin,           // orderly: both sides closed
    peerRst,           // the peer reset the connection
    refused,           // our SYN was answered with a RST, or with a hard ICMP error
    connectTimeout,    // nobody answered our SYN
    retransmitLimit,   // data went unacknowledged past tcpMaxRetries
    keepalive,         // an idle peer stopped answering probes
    userTimeout,       // nothing deliverable for tcpUserTimeout
    finWait2,          // the peer acked our FIN and never sent its own
    linkLost,          // the link went down under it
    addressLost,       // its address went: a DHCP NAK or lease over, an IPv6 address invalid
    userAbort,         // the application called abort()
};

enum class TcpState : std::uint8_t {
    closed,
    listen,
    synSent,
    synReceived,
    established,
    finWait1,
    finWait2,
    closeWait,
    closing,
    lastAck,
    timeWait
};

// Sentinel for "the peer sent no window scale option". Distinct from a shift
// of zero, which means the peer *did* offer scaling and chose not to scale.
inline constexpr std::uint8_t noWscale = 0xff;

// RFC 1122's 536-byte default effective send MSS, in force until the peer's
// SYN says otherwise.
inline constexpr std::uint16_t defaultIpv4Mss = 536;

// Field offsets within the TCP header (RFC 9293 section 3.1). Only the three
// an ICMP error quotes back are named: a path-MTU message carries the first
// eight bytes of the failed segment, and both handlers - Icmp.hpp for IPv4,
// Icmpv6.hpp for IPv6 - read exactly these out of them. Everything else in
// those two blocks is per-family and must stay so; these are the only numbers
// the two sides have to agree on.
namespace tcp_offset {
    inline constexpr std::size_t sourcePort      = 0;
    inline constexpr std::size_t destinationPort = 2;
    inline constexpr std::size_t sequenceNumber  = 4;
}   // namespace tcp_offset

namespace tcp_flag {
    inline constexpr std::uint8_t fin = 0x01;
    inline constexpr std::uint8_t syn = 0x02;
    inline constexpr std::uint8_t rst = 0x04;
    inline constexpr std::uint8_t psh = 0x08;
    inline constexpr std::uint8_t ack = 0x10;
    inline constexpr std::uint8_t urg = 0x20;
}   // namespace tcp_flag

// Option kinds, as assigned by IANA. The parser and the builder are two
// separate walks over the same option area, so the numbers live here rather
// than as literals in each: a kind spelled in only one of the two is a
// negotiation that silently never completes.
namespace tcp_option {
    inline constexpr std::uint8_t end           = 0;   // RFC 9293
    inline constexpr std::uint8_t nop           = 1;   // RFC 9293
    inline constexpr std::uint8_t mss           = 2;   // RFC 9293
    inline constexpr std::uint8_t wscale        = 3;   // RFC 7323
    inline constexpr std::uint8_t sackPermitted = 4;   // RFC 2018
    inline constexpr std::uint8_t sack          = 5;   // RFC 2018
    inline constexpr std::uint8_t timestamps    = 8;   // RFC 7323
}   // namespace tcp_option

// A position in TCP's 32-bit sequence space (RFC 9293 section 3.4), or in any
// other counter that wraps the same way (timestamp clock, out-of-order arrival
// stamp). Such a counter has no total order: a raw `a < b` is wrong after the
// wrap, so the relational operators are deleted and only the half-window
// comparisons below exist. Like Kvasir::Rollover, but `a - b` is the UNSIGNED
// forward distance from b to a (bytes in flight, a window offset);
// signedDistance() is the signed one. 0 is not "unset": an optional value
// carries its own flag; TSecr (RFC 7323) and rcvAdv test `.value() == 0`.
class Seq {
public:
    constexpr Seq() = default;

    constexpr explicit Seq(std::uint32_t raw) : v_{raw} {}

    [[nodiscard]] constexpr std::uint32_t value() const { return v_; }

    // Bytes from `from` forward to `to`, modulo 2^32.
    [[nodiscard]] friend constexpr std::uint32_t operator-(Seq to,
                                                           Seq from) {
        return static_cast<std::uint32_t>(to.v_ - from.v_);
    }

    template<std::integral D>
    [[nodiscard]] friend constexpr Seq operator+(Seq lhs,
                                                 D   rhs) {
        return Seq{static_cast<std::uint32_t>(lhs.v_ + static_cast<std::uint32_t>(rhs))};
    }

    template<std::integral D>
    [[nodiscard]] friend constexpr Seq operator-(Seq lhs,
                                                 D   rhs) {
        return Seq{static_cast<std::uint32_t>(lhs.v_ - static_cast<std::uint32_t>(rhs))};
    }

    template<std::integral D>
    constexpr Seq& operator+=(D d) {
        return *this = *this + d;
    }

    template<std::integral D>
    constexpr Seq& operator-=(D d) {
        return *this = *this - d;
    }

    constexpr Seq& operator++() { return *this += 1U; }

    constexpr Seq operator++(int) {
        auto const old = *this;
        ++*this;
        return old;
    }

    [[nodiscard]] friend constexpr bool operator==(Seq,
                                                   Seq) = default;

    friend bool operator<(Seq,
                          Seq)
      = delete("sequence space wraps and has no total order: use seq_lt()/before()");
    friend bool operator>(Seq,
                          Seq)
      = delete("sequence space wraps and has no total order: use seq_gt()/after()");
    friend bool operator<=(Seq,
                           Seq)
      = delete("sequence space wraps and has no total order: use seq_leq()");
    friend bool operator>=(Seq,
                           Seq)
      = delete("sequence space wraps and has no total order: use seq_geq()");

private:
    std::uint32_t v_{};
};

// The signed distance from `from` to `to`: negative when `to` is behind.
// Meaningful only while the two are less than 2^31 apart.
[[nodiscard]] constexpr std::int32_t signedDistance(Seq to,
                                                    Seq from) {
    return static_cast<std::int32_t>(to - from);
}

// Wraparound-safe sequence comparisons: `a` is behind / ahead of `b` by less
// than half the sequence space. Two values exactly 2^31 apart are each
// "before" the other (RFC 1982's undefined case).
[[nodiscard]] constexpr bool seqLt(Seq a,
                                   Seq b) {
    return signedDistance(a, b) < 0;
}

[[nodiscard]] constexpr bool seqLeq(Seq a,
                                    Seq b) {
    return signedDistance(a, b) <= 0;
}

[[nodiscard]] constexpr bool seqGt(Seq a,
                                   Seq b) {
    return seqLt(b, a);
}

[[nodiscard]] constexpr bool seqGeq(Seq a,
                                    Seq b) {
    return seqLeq(b, a);
}

// The names Kvasir::Rollover uses, for code that reads better with them.
[[nodiscard]] constexpr bool before(Seq a,
                                    Seq b) {
    return seqLt(a, b);
}

[[nodiscard]] constexpr bool after(Seq a,
                                   Seq b) {
    return seqGt(a, b);
}

// x lies on the way from first to last, walking forward, both ends included.
// No half-window limit.
[[nodiscard]] constexpr bool inWindow(Seq x,
                                      Seq first,
                                      Seq last) {
    return (x - first) <= (last - first);
}

// ---------------------------------------------------------------------------
// Optional per-connection state.
//
// These live outside TcpConnection so the disabled form can be a genuinely
// empty type: combined with `[[no_unique_address]]` that means a connection
// with the feature off is byte-for-byte the size it was before the feature
// existed. Every access is behind `if constexpr`, so the disabled member is
// never named in code that compiles.
// ---------------------------------------------------------------------------

// RFC 7323 section 3. `recent` is TS.Recent - the newest timestamp from the
// peer that we are willing to echo. Section 4.3's Last.ACK.sent, against which
// it is updated, is the connection's RCV.WUP (TcpConnectionState::rcvWup).
struct TcpTimestampState {
    Seq recent{};   // a timestamp: the TS clock wraps like sequence space
    // Added to our clock before it goes on the wire. Without it the TSval
    // field publishes device uptime to anyone who asks - nmap reads it
    // directly - and makes two connections from the same device trivially
    // linkable. Derived from the same secret as the initial sequence number.
    std::uint32_t offset{0};
    bool          ok{false};   // both ends offered the option
    bool          haveRecent{false};

    void reset() { *this = TcpTimestampState{}; }
};

struct TcpNoTimestampState {
    void reset() {}
};

// One SACK range, half-open: [left, right). The same type on the wire, in the
// scoreboard, and in what the receiver reports - so a block never has to be
// converted between two structurally identical shapes, which is where an
// off-by-one edge would hide.
struct TcpSackBlock {
    Seq left{};
    Seq right{};
};

// RFC 2018 / RFC 6675, sender side. Ranges of sequence space the peer has told
// us arrived even though they are above sndUna - i.e. the parts of the hole
// that do NOT need retransmitting. Kept sorted and coalesced, always strictly
// inside (sndUna, snd_nxt).
template<std::size_t MaxBlocks>
struct TcpSackScoreboard {
    std::array<TcpSackBlock, MaxBlocks> blocks{};
    std::uint8_t                        count{0};
    bool                                ok{false};   // both ends offered SACK-permitted

    // Where the next retransmission looks for a hole: what lies below it and the peer still does not hold was
    // sent again in this recovery (RFC 6675's HighRxt). With the scoreboard it gives that RFC's `pipe`, which
    // replaces NewReno's habit of inflating cwnd by one MSS per duplicate ACK to approximate the same number.
    Seq retxPtr{};
    // RFC 6675's RescueRxt, as the octet after it: NextSeg rule (4) sends its one rescue retransmission "If HighACK
    // is greater than RescueRxt" - once SND.UNA is past this. The entry sets it to the end of the first
    // retransmission (step 4.3: "To prevent ... a premature rescue retransmission"), the rescue to `recover`
    // ("RescueRxt set to RecoveryPoint"): one a recovery.
    Seq rescueAfter{};

    void reset() { *this = TcpSackScoreboard{}; }
};

struct TcpNoSackState {
    void reset() {}
};

// A stand-in for a member that a disabled feature does not need. Paired with
// `[[no_unique_address]]` it occupies no storage at all.
struct TcpAbsent {};

}   // namespace Kvasir::Net

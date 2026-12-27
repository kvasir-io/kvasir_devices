#pragma once
// The TCP option codec: a received segment parsed into `Seg` (header and
// options), the option area built for one we send, and what the options on a
// SYN negotiate - window scale (RFC 7323 s2), timestamps (RFC 7323 s3-5) and
// SACK-permitted (RFC 2018). Also our TSval, which the builder writes.
//
// Static helpers over a TcpConnection, and a private base of the engine
// (Tcp.hpp), which calls them as its own members. The engine collects the
// SACK blocks to report from its out-of-order cache and hands them in.

#include "kvasir/Net/Endian.hpp"
#include "kvasir/Net/Host.hpp"
#include "kvasir/Net/Hot.hpp"
#include "kvasir/Net/NetTraits.hpp"
#include "kvasir/Net/TcpCongestion.hpp"
#include "kvasir/Net/TcpConnection.hpp"
#include "kvasir/Net/TcpOutOfOrder.hpp"
#include "kvasir/Net/TcpTypes.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace Kvasir::Net {

template<ClockLike Clock, NetTraitsLike Traits>
struct TcpOptions {
    using time_point = typename Clock::time_point;
    using Conn       = TcpConnection<Clock, Traits>;
    using SackBlock  = TcpSackBlock;
    using Congestion = TcpCongestion<Clock, Traits>;

    // A receiver may send at most four blocks (the option is capped by the
    // 40-byte option area), so there is never a reason to parse more.
    static constexpr std::size_t maxSackBlocks = Traits::tcpSack ? 4U : 0U;

    struct Seg {
        std::uint16_t sport{};
        std::uint16_t dport{};
        Seq           seq{};
        Seq           ack{};
        std::uint8_t  flags{};
        std::uint16_t window{};
        std::uint16_t mss{};   // 0 if no MSS option
        // Window scale (RFC 7323), only ever present on a SYN. noWscale means
        // the option was absent, which is not the same as a shift of zero.
        std::uint8_t wscale{noWscale};
        // Timestamps (RFC 7323 section 3). `tsPresent` distinguishes "the peer
        // sent zero" from "the peer sent nothing", which matters because TSecr
        // is legitimately zero on the first SYN.
        bool tsPresent{false};
        Seq  tsVal{};
        Seq  tsEcr{};
        // SACK (RFC 2018). `sackPermitted` only ever appears on a SYN.
        bool                                                       sackPermitted{false};
        std::uint8_t                                               sackN{0};
        [[no_unique_address]] std::array<SackBlock, maxSackBlocks> sack{};
        std::span<std::byte>                                       data{};
    };

    // The shift we ask for: just enough that our whole receive buffer fits in
    // the 16-bit window field. A buffer of 64 KiB or less needs none, which is
    // why offering the option changes nothing until the buffers grow.
    static constexpr std::uint8_t ourWscale() {
        std::uint8_t shift = 0;
        std::size_t  want  = Traits::tcpRxBytes;
        while(want > 0xffffU && shift < 14) {
            want >>= 1;
            ++shift;
        }
        return shift;
    }

    // Negotiate from a SYN or SYN-ACK. RFC 7323 section 2.2: scaling is only
    // in effect if BOTH ends sent the option, and it applies to every segment
    // after the SYN - never to the SYN's own window field.
    static void negotiateWscale(Conn&      connection,
                                Seg const& segment) {
        if(segment.wscale == noWscale) {
            connection.wscaleOk = false;
            connection.sndShift = 0;
            connection.rcvShift = 0;
            return;
        }
        connection.wscaleOk = true;
        connection.sndShift = segment.wscale;
        connection.rcvShift = ourWscale();
    }

    // A window field as it appears on the wire, turned back into bytes. "The window field in a segment where the SYN
    // bit is set (i.e., a <SYN> or <SYN,ACK>) MUST NOT be scaled" (RFC 7323 section 2.2): the one that reaches here is
    // the SYN-ACK of a simultaneous open, taken in SYN-RECEIVED.
    static std::uint32_t scaledWindow(Conn const& connection,
                                      Seg const&  segment) {
        bool const scaled = connection.wscaleOk && (segment.flags & tcp_flag::syn) == 0;
        return static_cast<std::uint32_t>(segment.window) << (scaled ? connection.sndShift : 0);
    }

    // ---- timestamps and SACK negotiation ----------------------------------
    //
    // Both are negotiated exactly like window scaling: we offer on our SYN, and
    // the option is in use only if the peer's SYN offered it back. Which means
    // turning either off in the traits can never break interoperability - it
    // only means this end does not ask.
    static void negotiateOptions(Conn&      connection,
                                 Seg const& segment) {
        if constexpr(Traits::tcpTimestamps) {
            connection.ts.ok = segment.tsPresent;
            if(segment.tsPresent) {
                connection.ts.recent     = segment.tsVal;
                connection.ts.haveRecent = true;
            }
        }
        if constexpr(Traits::tcpSack) { connection.sack.ok = segment.sackPermitted; }
    }

    // Our TSval: milliseconds (RFC 7323 section 3 wants a tick between 1 ms and
    // 1 s; ms wrap after 49 days, beyond any MSL) plus a fixed per-connection
    // offset (section 5.4). Without the offset the TSval is the uptime that
    // `nmap -O` reports, and it links two connections from the same device.
    //
    // The clock is read HERE, at composition, not taken from the service
    // pass's `now`. Composition order is wire order (the staging ring is a
    // FIFO), so a monotonic clock plus a constant offset is monotonic on the
    // wire - which PAWS (section 5) assumes. With the pass's `now`, an ACK
    // composed inside the RX batch carried a fresher TSval than the data
    // segment after it; on TCP echo the peer PAWS-dropped 343 segments in ten
    // seconds and every one of the device's retransmissions was spurious.
    //
    // No clamp on top. One was tried; it compared with seqLt (a signed test),
    // so every offset with the high bit set was clamped to zero and two
    // connections sent the same TSval (test_tcp_options).
    static Seq ourTimestamp(Conn const& connection) { return timestampWith(connection.ts.offset); }

    // The same for a sender that holds its offset elsewhere (a half-open in
    // the listen backlog, Tcp::sendHalfOpen).
    [[NET_WARM]]
    static Seq timestampWith(std::uint32_t offset) {
        auto const ms
          = std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now().time_since_epoch())
              .count();
        return Seq{static_cast<std::uint32_t>(ms)} + offset;
    }

    // One received segment's header and options; nothing if it is malformed,
    // which is counted in the host's statistics.
    [[NET_HOT]] static std::optional<Seg> parse(HostContext<Traits>& host,
                                                std::span<std::byte> bytes) {
        // Structural rejections, counted for the same reason the IP ones are:
        // a peer sending segments this stack cannot parse otherwise looks
        // exactly like a peer sending nothing at all.
        if(bytes.size() < 20) {
            ++host.stats.framesDroppedMalformed;
            return std::nullopt;
        }
        std::size_t const doff
          = static_cast<std::size_t>((std::to_integer<std::uint8_t>(bytes[12]) >> 4)) * 4;
        if(doff < 20 || doff > bytes.size()) {
            ++host.stats.framesDroppedMalformed;
            return std::nullopt;
        }

        Seg segment;
        segment.sport  = loadBigEndian<std::uint16_t>(bytes, 0);
        segment.dport  = loadBigEndian<std::uint16_t>(bytes, 2);
        segment.seq    = Seq{loadBigEndian<std::uint32_t>(bytes, 4)};
        segment.ack    = Seq{loadBigEndian<std::uint32_t>(bytes, 8)};
        segment.flags  = std::to_integer<std::uint8_t>(bytes[13]);
        segment.window = loadBigEndian<std::uint16_t>(bytes, 14);
        segment.data   = bytes.subspan(doff);

        // scan options for MSS, window scale, SACK and timestamps
        std::size_t i = 20;
        while(i < doff) {
            std::uint8_t const kind = std::to_integer<std::uint8_t>(bytes[i]);
            if(kind == tcp_option::end) { break; }
            if(kind == tcp_option::nop) {
                ++i;
                continue;
            }
            if(i + 1 >= doff) { break; }
            std::uint8_t const optlen = std::to_integer<std::uint8_t>(bytes[i + 1]);
            if(optlen < 2 || i + optlen > doff) { break; }
            if(kind == tcp_option::mss && optlen == 4) {
                segment.mss = loadBigEndian<std::uint16_t>(bytes, i + 2);
            }
            if constexpr(Traits::tcpWindowScaling) {
                if(kind == tcp_option::wscale && optlen == 3) {
                    // RFC 7323 section 2.3: a shift above 14 must be clamped
                    // rather than rejected, so a peer asking for more than the
                    // sequence space allows still interoperates.
                    auto const shift = std::to_integer<std::uint8_t>(bytes[i + 2]);
                    segment.wscale   = shift > 14 ? std::uint8_t{14} : shift;
                }
            }
            if constexpr(Traits::tcpSack) {
                if(kind == tcp_option::sackPermitted && optlen == 2) {
                    segment.sackPermitted = true;
                }
                if(kind == tcp_option::sack && optlen >= 10 && ((optlen - 2) % 8) == 0) {
                    // A block whose right edge is not above its left is either
                    // a bug or a probe; either way it describes nothing, and
                    // letting it into the scoreboard would create a "hole" of
                    // negative width that the retransmit walk never leaves.
                    std::size_t const reported
                      = std::min<std::size_t>((optlen - 2U) / 8U, maxSackBlocks);
                    for(std::size_t block = 0; block < reported; ++block) {
                        auto const left
                          = Seq{loadBigEndian<std::uint32_t>(bytes, i + 2 + block * 8)};
                        auto const right
                          = Seq{loadBigEndian<std::uint32_t>(bytes, i + 6 + block * 8)};
                        if(!seqGt(right, left)) { continue; }
                        segment.sack[segment.sackN++] = SackBlock{left, right};
                    }
                }
            }
            if constexpr(Traits::tcpTimestamps) {
                if(kind == tcp_option::timestamps && optlen == 10) {
                    segment.tsPresent = true;
                    segment.tsVal     = Seq{loadBigEndian<std::uint32_t>(bytes, i + 2)};
                    segment.tsEcr     = Seq{loadBigEndian<std::uint32_t>(bytes, i + 6)};
                }
            }
            i += optlen;
        }
        return segment;
    }

    // The TCP header's data offset is four bits of 32-bit words, so a header
    // cannot exceed 60 bytes - 40 of options.
    static constexpr std::size_t maxOptionBytes = 40;
    // Everything buildOptions can emit at once must fit: a SYN carries MSS
    // (4) + window scale (3, padded to 4) + SACK-permitted (2, padded to 4)
    // + timestamps (12); a data/ACK segment carries timestamps (12) + a SACK
    // option (2 + 8 per block, padded). buildOptions indexes a fixed array
    // without a bounds check, so the proof that it cannot overflow lives
    // here rather than in arithmetic coincidence.
    static_assert(4U + 4U + 4U + 12U <= maxOptionBytes,
                  "SYN options overflow the option area");
    // The engine's out-of-order cache (Tcp::ooo_), which collects the blocks.
    using OutOfOrder = TcpOutOfOrder<Traits, Conn, maxSackBlocks>;
    static_assert((Traits::tcpTimestamps ? 12U : 0U) + 4U
                      + 8U * (Traits::tcpSack ? OutOfOrder::sackBlocksThatFit : 0U)
                    <= maxOptionBytes,
                  "timestamps plus the SACK blocks that 'fit' overflow the option area");

    // Build the option area for one segment. Returns its length, always a
    // multiple of four.
    //
    // Order follows what is universally deployed - MSS, SACK-permitted,
    // timestamps, window scale - because middleboxes have been observed to
    // mangle unfamiliar arrangements, and there is nothing to gain from being
    // the one stack that orders them differently.
    // What a SYN or SYN-ACK of ours offers, whoever sends it: a connection
    // (buildOptions) or a half-open in the listen backlog (Tcp::sendHalfOpen),
    // so the two cannot drift apart.
    struct SynOffer {
        std::uint16_t mss{};
        bool          sackPermitted{false};
        bool          timestamps{false};
        Seq           tsVal{};
        Seq           tsEcr{};
        bool          windowScale{false};
    };

    // The option area of a SYN or SYN-ACK, in buildOptions' order. Out of
    // line: only handshakes take it, and it keeps the per-segment path small.
    [[gnu::noinline]] static std::size_t synOptions(SynOffer const&             offer,
                                                    std::array<std::byte,
                                                               maxOptionBytes>& out) {
        std::size_t written = 0;
        auto const  put8
          = [&](std::uint8_t value) { out[written++] = static_cast<std::byte>(value); };

        // our MSS, for the family the connection runs over
        put8(tcp_option::mss);
        put8(4);
        storeBigEndian<std::uint16_t>(out, written, offer.mss);
        written += 2;
        if constexpr(Traits::tcpSack) {
            // SACK-permitted goes only on a SYN, and only if we would honour
            // it - on a SYN-ACK that means the peer asked first.
            if(offer.sackPermitted) {
                put8(tcp_option::sackPermitted);
                put8(2);
            }
        }
        if constexpr(Traits::tcpTimestamps) {
            if(offer.timestamps) {
                put8(tcp_option::timestamps);
                put8(10);
                storeBigEndian<std::uint32_t>(out, written, offer.tsVal.value());
                storeBigEndian<std::uint32_t>(out, written + 4, offer.tsEcr.value());
                written += 8;
            }
        }
        if constexpr(Traits::tcpWindowScaling) {
            if(offer.windowScale) {
                put8(tcp_option::nop);   // so the three-byte option ends on a boundary
                put8(tcp_option::wscale);
                put8(3);
                put8(ourWscale());
            }
        }
        for(; (written % 4U) != 0U; ++written) { out[written] = std::byte{tcp_option::end}; }
        return written;
    }

    // `synMss`: the segment size a SYN offers - the caller's, because it is the link's and not only the traits'
    // (Tcp::linkMss).
    static std::size_t buildOptions(Conn&                       connection,
                                    bool                        syn,
                                    std::span<SackBlock const>  sblocks,
                                    [[maybe_unused]] time_point now,
                                    std::uint16_t               synMss,
                                    std::array<std::byte,
                                               maxOptionBytes>& out) {
        if(syn) {
            // Our SYN (active open) offers everything; a SYN-ACK (simultaneous
            // open) what the peer's SYN offered.
            bool const active = connection.state == TcpState::synSent;
            SynOffer   offer{.mss = synMss};
            if constexpr(Traits::tcpSack) { offer.sackPermitted = active || connection.sack.ok; }
            if constexpr(Traits::tcpTimestamps) {
                offer.timestamps = active || connection.ts.ok;
                offer.tsVal      = ourTimestamp(connection);
                offer.tsEcr      = connection.ts.haveRecent ? connection.ts.recent : Seq{};
            }
            offer.windowScale = active || connection.wscaleOk;
            return synOptions(offer, out);
        }

        std::size_t written = 0;

        auto const put8
          = [&](std::uint8_t value) { out[written++] = static_cast<std::byte>(value); };
        auto const put32 = [&](std::uint32_t value) {
            storeBigEndian<std::uint32_t>(out, written, value);
            written += 4;
        };

        if constexpr(Traits::tcpTimestamps) {
            if(connection.ts.ok) {
                // On a non-SYN this is the first option, so two NOPs put the
                // 32-bit values on a four-byte boundary - which is what every
                // other stack does and what receivers are optimised for.
                put8(tcp_option::nop);
                put8(tcp_option::nop);
                put8(tcp_option::timestamps);
                put8(10);
                put32(ourTimestamp(connection).value());
                put32(connection.ts.haveRecent ? connection.ts.recent.value() : 0U);
            }
        }

        if constexpr(Traits::tcpSack) {
            if(!sblocks.empty()) {
                put8(tcp_option::nop);
                put8(tcp_option::nop);
                put8(tcp_option::sack);
                put8(static_cast<std::uint8_t>(2U + 8U * sblocks.size()));
                for(auto const& b : sblocks) {
                    put32(b.left.value());
                    put32(b.right.value());
                }
            }
        }

        // Pad to a four-byte boundary. End-of-Option-List (RFC 793) is exactly
        // what the space after the last real option is.
        for(; (written % 4U) != 0U; ++written) { out[written] = std::byte{tcp_option::end}; }
        return written;
    }
};

}   // namespace Kvasir::Net

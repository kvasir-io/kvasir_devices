#pragma once
// FlowCheck: does a station keep the rules of a TCP flow - the windows, its acknowledgements and when it owes them?
//
// WireCheck judges one frame by itself and OptionCheck the options a handshake agreed on. Neither sees a sender that
// writes past the window its peer offered, a receiver that takes its window back, an acknowledgement of data that
// never arrived or one that never leaves: two of our own ends forgive each other all of that, and every byte still
// arrives. This check is shown every frame of ONE station, those it sent and those it was given, each with the time
// it passed, and rebuilds for each connection from the frames alone what both ends know - the station's SND.MAX, the
// peer's acknowledgements and windows, the data the station was given, what it acknowledged and offered - and holds
// every segment the station sends against it:
//
//   ackBeyondData   RFC 9293 section 3.10.7.4: "If the ACK acknowledges something not yet sent (SEG.ACK > SND.NXT),
//                   then send an ACK, drop the segment, and return" (RFC 5961 section 5.2 repeats it as a MUST). So
//                   the station's acknowledgement never passes the octets it was given in segments whose ACK it could
//                   take, nor does a SACK block (RFC 2018 section 3) report any other.
//   resentBelowAck  RFC 6298 section 5 (5.4): "Retransmit the earliest segment that has not been acknowledged"; what
//                   the peer acknowledged left the retransmission queue (RFC 9293 section 3.10.7.4). A keep-alive of
//                   one octet at SND.NXT-1 is not data (RFC 9293 section 3.8.4).
//   pastTheWindow   RFC 7323 section 2.4, the sender: "The initial transmission MUST be within the window announced
//                   by the most recent <ACK>" (RFC 9293 section 3.8.6.2.1: the usable window ends at SND.UNA +
//                   SND.WND). Only octets never sent before are judged: old data beyond the edge MAY be sent again
//                   (MAY-7), and a closed window is probed with one octet (section 3.8.6.1).
//   shrunkWindow    RFC 9293 section 3.8.6: "A TCP receiver SHOULD NOT shrink the window, i.e., move the right window
//                   edge to the left (SHLD-14)." RFC 7323 section 2.4 excuses less than one unit of the window scale:
//                   the edge falls on a multiple of 2^Rcv.Wind.Shift.
//   repeatedAck     RFC 5681 section 2: a segment without data, with the acknowledgement and the window of the one
//                   before, is a "duplicate" acknowledgement to the peer - three are a loss to it (section 3.2). The
//                   station's are its answers to segments the peer sent (section 3.2: "an immediate duplicate ACK when
//                   an out-of-order segment arrives"); one sent again with nothing new - acknowledgement, window and
//                   SACK blocks as before - answers nothing when no segment of the peer in between may be answered so:
//                   an acknowledgement alone that the station took may not (RFC 9293 section 3.10.7.4, fifth).
//                   Keep-alives and probes of a closed window (SEG.SEQ one below what they number) are exempt
//                   (RFC 9293 3.8.4). A segment the station refuses is owed an answer of its own (RFC 7323 section 5.3,
//                   R1; RFC 9293 section 3.10.7.4), which may leave after the acknowledgement of everything it was
//                   given.
//   ackNotInTime    RFC 9293 section 3.8.6.3: an acknowledgement may be delayed, "in particular, the delay MUST be
//                   less than 0.5 seconds (MUST-40)" (RFC 5681 section 4.2 says the same) - every segment that brings
//                   data or a FIN is answered by a segment of the station within Bounds::delayedAck.
//   ackNotAtOnce    And at once - within Bounds::immediateAck - where an answer cannot wait: "A TCP receiver SHOULD
//                   send an immediate duplicate ACK when an out-of-order segment arrives" and "an immediate ACK when
//                   the incoming segment fills in all or part of a gap" (RFC 5681 section 3.2); "If an incoming
//                   segment is not acceptable, an acknowledgment should be sent in reply" (RFC 9293 section 3.10.7.4:
//                   data that was all acknowledged before, data into a closed window - "When the receiving TCP peer
//                   has a zero window and a segment arrives, it must still send an acknowledgment", section 3.8.6.1).
//
// Where the RFCs leave a choice the check takes the widest reading, so that a finding is a rule broken whichever way
// was chosen: the window a sender may fill is the larger of the two that RFC 9293's update rule (SND.WL1 and SND.WL2,
// section 3.10.7.4) and Linux's (tcp_may_update_window: also from any acknowledgement that moves SND.UNA) leave; data
// counts as given when its segment's acknowledgement was one the station could take, whether or not it fit the window.
// What the peer acknowledged counts for resentBelowAck only from a segment the station had to take whatever its
// RCV.NXT (between its last acknowledgement and the data it was given) - an unacceptable segment's acknowledgement is
// not processed (RFC 9293 section 3.10.7.4, "If the segment is not acceptable ... drop the unacceptable segment and
// return"). A peer whose octets filled the window acknowledges from its right edge, and whether the station took those
// octets it does not say before it acknowledges them: such an acknowledgement counts for a station that is known to
// take it (Bounds::takesAtEdge). What it does not judge: "every second full-sized segment" (SHLD-19 - RFC 9293 itself
// names the receive offloads that acknowledge more at once), congestion control, the handshake and the close. Nor
// does it see a fault the station's frames do not show: an acknowledgement ignored, and the next one covers it
// before anything is sent again.
//
// What a station may have dropped for want of room or of a connection, it is not held to: a gap counts as filled only
// in front of data its last acknowledgement reported holding (SACK blocks; without them the delay applies), and
// nothing is owed until the station sent a segment that is no SYN (the acknowledgement of a passive station's SYN-ACK
// may have found no free connection: Linux's accept queue full, tcp_check_req). A segment older than TS.Recent (RFC
// 7323 section 5.3, R1; kept as R3 says) tells the station nothing.
//
// Nor does an answer leave before the station knows where to send it: without the peer's hardware address it keeps
// the packet until its question is answered (RFC 1122 section 2.3.2.2, "transmit the saved packet when the address
// has been resolved"; RFC 4861 section 7.2.2; Linux: net/core/neighbour.c, __neigh_event_send queues it in
// NUD_INCOMPLETE and __neigh_update sends it). An answer owed to an address the station is resolving waits with it,
// and is owed by Bounds::immediateAck after the resolution ends at the latest (Resolving, below);
// one given up with the resolution is owed no longer (gaveUp).
//
// Like WireCheck and OptionCheck it is written from the RFCs and includes no header of the stack. A frame the station
// was given is believed only when its checksums are right and it is addressed to the station's hardware address (the
// source of what it sends), and a connection is judged only once both of its SYNs were seen. The time is the
// caller's: a simulation's clock, the time of day, a capture's time stamps.

#include "WireCheck.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <span>
#include <string_view>
#include <utility>
#include <vector>

namespace WireCheck {

class FlowCheck {
public:
    using Time = std::chrono::microseconds;   // since whatever epoch the caller keeps

    struct Bounds {
        // RFC 9293 section 3.8.6.3, MUST-40: "less than 0.5 seconds".
        Time delayedAck{std::chrono::milliseconds{500}};
        // An answer that is not to wait (RFC 5681 section 3.2, RFC 9293 section 3.10.7.4): a pass of a device's loop,
        // a scheduler's slice on a host.
        Time immediateAck{std::chrono::milliseconds{50}};
        // How often a connection answers, at the most, what a sender off the path can forge: a segment without octets
        // that it refuses, a SYN, an acknowledgement from too far behind SND.UNA - RFC 5961 section 7 ("An
        // implementation SHOULD include an ACK throttling mechanism"), Linux's tcp_invalid_ratelimit, 500 ms.
        Time limitedAnswers{std::chrono::milliseconds{500}};
        // The caller shows what the station sends as its stack makes it, not as it leaves (StationFlow.hpp):
        // it knew of all it was given before. Otherwise it may have been made before the last run of segments given -
        // a driver reads several frames before it writes what the stack made of the first - and one that sends again
        // what an acknowledgement of that run covers is no fault of the stack's.
        bool asMade{false};
        // The station takes a segment without octets at the right edge of its window too, RCV.NXT + RCV.WND, and one
        // that ends at RCV.NXT (BSD: tcp_input; Linux: tcp_sequence; this stack: Tcp::acceptability). RFC 9293's
        // section 3.10.7.4, table 6, refuses both, and a station may go by it: it sends again what they acknowledge.
        bool takesAtEdge{false};
    };

    static constexpr std::string_view ackBeyondData
      = "an acknowledgement or SACK block over data the station was never given in a segment it "
        "could take (RFC 9293 "
        "section 3.10.7.4, RFC 2018 section 3)";
    static constexpr std::string_view resentBelowAck
      = "data sent again below what the peer acknowledged (RFC 6298 section 5, RFC 9293 section "
        "3.10.7.4)";
    static constexpr std::string_view pastTheWindow
      = "new data past the right edge of the window the peer offered (RFC 7323 section 2.4, RFC "
        "9293 section "
        "3.8.6.2.1)";
    static constexpr std::string_view shrunkWindow
      = "the station moved the right edge of its window to the left (RFC 9293 section 3.8.6, "
        "SHLD-14)";
    static constexpr std::string_view repeatedAck
      = "a pure acknowledgement sent again with nothing new and no segment of the peer in between "
        "(RFC 5681 sections 2 "
        "and 3.2)";
    static constexpr std::string_view ackNotInTime
      = "data or a FIN the station was given went unanswered for longer than an acknowledgement "
        "may be delayed (RFC "
        "9293 section 3.8.6.3, MUST-40)";
    static constexpr std::string_view ackNotAtOnce
      = "an out-of-order, duplicate or unacceptable segment the station was given was not answered "
        "at once (RFC 5681 "
        "section 3.2, RFC 9293 section 3.10.7.4)";

    FlowCheck() = default;

    explicit FlowCheck(Bounds bounds) : bounds_{bounds} {}

    // One frame of the station at time `at`: `sent` when the station put it on the wire, otherwise one it was given.
    // The rule the station broke - with this frame, or by an answer it still owes at `at`; nothing otherwise.
    [[nodiscard]] std::optional<std::string_view> broken(std::span<std::byte const> frame,
                                                         bool                       sent,
                                                         Time                       at) {
        auto const late  = overdue(at);
        auto const found = judge(frame, sent, at);
        return late ? late : found;
    }

    // An answer the station owed and has not sent by `now`: asked between frames, so that one owed by a station that
    // falls silent is still seen. Said once.
    [[nodiscard]] std::optional<std::string_view> overdue(Time now) {
        if(!nextDeadline_ || now <= *nextDeadline_) { return std::nullopt; }
        nextDeadline_.reset();
        std::optional<std::string_view> found;
        for(auto& [key, connection] : connections_) {
            if(!connection.owed || resolving(key)) { continue; }
            if(now > connection.owed->by) {
                if(!found && connection.established) {
                    found = connection.owed->atOnce ? ackNotAtOnce : ackNotInTime;
                }
                connection.owed.reset();
                connection.owedAtCheckpoint.reset();
                continue;
            }
            if(!nextDeadline_ || connection.owed->by < *nextDeadline_) {
                nextDeadline_ = connection.owed->by;
            }
        }
        return found;
    }

    // How many of the station's segments were judged: those behind a handshake shown both ways.
    [[nodiscard]] std::uint64_t judged() const { return judged_; }

    // The station sent segments of a connection, and no SYN of any peer was ever shown: what the station is given is
    // not, and a run without a finding says nothing.
    [[nodiscard]] bool blind() const { return unjudged_ != 0 && !peerSynShown_; }

    // What the caller knows and the frames do not show: the station dropped one it was given since the last
    // checkpoint() for want of room (a counter of its moved). It owes nothing for those frames - it never took them -,
    // only what it owed before them. Without the two, every frame given is taken.
    void checkpoint() {
        for(auto& [key, connection] : connections_) {
            connection.owedAtCheckpoint = connection.owed;
        }
    }

    void excuse() {
        for(auto& [key, connection] : connections_) {
            connection.owed = connection.owedAtCheckpoint;
        }
        findNextDeadline();
    }

    // The station gave up frames that waited for a hardware address, its questions unanswered (a counter of its moved):
    // "If no Neighbor Advertisement is received after MAX_MULTICAST_SOLICIT solicitations, address resolution has
    // failed", the packets queued are not sent (RFC 4861 section 7.2.2; Linux: neigh_invalidate purges arp_queue).
    // What was owed to an address it is resolving may have been among them, and an acknowledgement is not sent again.
    void gaveUp() {
        for(auto& [key, connection] : connections_) {
            if(!resolving(key)) { continue; }
            connection.owed.reset();
            connection.owedAtCheckpoint.reset();
        }
        findNextDeadline();
    }

    // The station gave up one of its addresses (a lease that ended, a prefix withdrawn - RFC 2131 section 4.4.5, RFC
    // 4862 section 5.5.4): nothing more leaves from it, so what its connections owed goes with them. A frame to it
    // later is one to another host (no handshake seen, nothing kept). `address` as in a segment: IPv4 in the first
    // four octets.
    void forget(std::array<std::uint8_t,
                           16> const& address) {
        std::erase_if(connections_, [&](auto const& entry) {
            return std::ranges::equal(address, std::span{entry.first}.first(address.size()));
        });
        findNextDeadline();
    }

    // Connections whose two SYNs are known - what the check can judge at the moment.
    [[nodiscard]] std::size_t known() const {
        return static_cast<std::size_t>(std::ranges::count_if(connections_, [](auto const& entry) {
            return entry.second.ourSyn && entry.second.theirSyn;
        }));
    }

    // A TCP segment as this check reads it from a frame: who sent it to whom, its numbers, its flags and the options
    // that bear on a flow. The simulation's loss ledger reads frames with it too (SimWire.hpp).
    struct Range {
        std::uint32_t left{};
        std::uint32_t right{};   // [left, right)

        bool operator==(Range const&) const = default;
    };

    // The station's address, the other one, the station's port, the other one.
    using Key = std::array<std::uint8_t, 36>;

    struct Segment {
        std::array<std::uint8_t, 16> source{};
        std::array<std::uint8_t, 16> destination{};
        std::uint16_t                sourcePort{};
        std::uint16_t                destinationPort{};
        bool                         v6{false};
        std::uint32_t                seq{};
        std::uint32_t                ack{};
        std::uint16_t                window{};   // as in the header, not scaled
        std::uint32_t                length{};   // of the data
        bool                         syn{false};
        bool                         fin{false};
        bool                         rst{false};
        bool                         ackFlag{false};
        std::optional<std::uint8_t>  windowScale{};   // RFC 7323 section 2.2, in a SYN
        std::optional<std::uint32_t> tsVal{};         // RFC 7323 section 3.2
        std::array<Range, 4>         blocks{};        // RFC 2018 section 3
        std::size_t                  blockCount{0};

        bool operator==(Segment const&) const = default;

        // The sequence space it takes: its data, and one each for SYN and FIN (RFC 9293 section 3.4).
        [[nodiscard]] std::uint32_t span() const {
            return length + (syn ? 1U : 0U) + (fin ? 1U : 0U);
        }

        // The key of its connection, seen from the station that sent it (`sent`) or was given it.
        [[nodiscard]] Key keyFor(bool sent) const {
            Key         key{};
            auto const& ours   = sent ? source : destination;
            auto const& theirs = sent ? destination : source;
            std::ranges::copy(ours, key.begin());
            std::ranges::copy(theirs, key.begin() + 16);
            std::uint16_t const ourPort   = sent ? sourcePort : destinationPort;
            std::uint16_t const theirPort = sent ? destinationPort : sourcePort;
            key[32]                       = static_cast<std::uint8_t>(ourPort >> 8);
            key[33]                       = static_cast<std::uint8_t>(ourPort & 0xff);
            key[34]                       = static_cast<std::uint8_t>(theirPort >> 8);
            key[35]                       = static_cast<std::uint8_t>(theirPort & 0xff);
            return key;
        }
    };

    // The TCP segment in an Ethernet frame, if it is one and whole: unfragmented IPv4 (RFC 791 section 3.1) or IPv6
    // with TCP as its next header (RFC 8200 section 3).
    [[nodiscard]] static std::optional<Segment> read(std::span<std::byte const> frame) {
        Detail::Bytes const bytes{frame};
        if(bytes.size() < 14 + 20 + 20) { return std::nullopt; }
        Segment     segment{};
        std::size_t source      = 0;
        std::size_t destination = 0;
        std::size_t addressSize = 0;
        std::size_t tcp         = 0;
        std::size_t end         = 0;
        if(bytes.u16(12) == 0x0800) {
            std::size_t const header = static_cast<std::size_t>(bytes.u8(14) & 0x0f) * 4;
            if(header < 20 || bytes.u8(14 + 9) != Detail::protocolTcp) { return std::nullopt; }
            if((bytes.u16(14 + 6) & 0x3fff) != 0) { return std::nullopt; }   // a fragment
            source      = 14 + 12;
            destination = 14 + 16;
            addressSize = 4;
            tcp         = 14 + header;
            end         = 14 + bytes.u16(14 + 2);
        } else if(ofIpv6(bytes)) {
            if(bytes.u8(14 + 6) != Detail::protocolTcp) { return std::nullopt; }
            source      = 14 + 8;
            destination = 14 + 24;
            addressSize = 16;
            tcp         = 14 + 40;
            end         = tcp + bytes.u16(14 + 4);
            segment.v6  = true;
        } else {
            return std::nullopt;
        }
        if(end > bytes.size() || tcp + 20 > end) { return std::nullopt; }
        std::size_t const header = static_cast<std::size_t>(bytes.u8(tcp + 12) >> 4) * 4;
        if(header < 20 || tcp + header > end) { return std::nullopt; }
        for(std::size_t i = 0; i < addressSize; ++i) {
            segment.source[i]      = bytes.u8(source + i);
            segment.destination[i] = bytes.u8(destination + i);
        }
        segment.sourcePort       = bytes.u16(tcp);
        segment.destinationPort  = bytes.u16(tcp + 2);
        segment.seq              = word(bytes, tcp + 4);
        segment.ack              = word(bytes, tcp + 8);
        std::uint8_t const flags = bytes.u8(tcp + 13);
        segment.fin              = (flags & 0x01) != 0;
        segment.syn              = (flags & 0x02) != 0;
        segment.rst              = (flags & 0x04) != 0;
        segment.ackFlag          = (flags & 0x10) != 0;
        segment.window           = bytes.u16(tcp + 14);
        segment.length           = static_cast<std::uint32_t>(end - tcp - header);
        // The options: kind, length, value; kind 0 ends the list and kind 1 is one octet (RFC 9293 section 3.1).
        for(std::size_t at = tcp + 20; at < tcp + header;) {
            std::uint8_t const kind = bytes.u8(at);
            if(kind == 0) { break; }
            if(kind == 1) {
                ++at;
                continue;
            }
            std::size_t const length = bytes.u8(at + 1);
            if(length < 2 || at + length > tcp + header) { break; }
            if(kind == 8
               && length == 10) {   // RFC 7323 section 3.2: kind 8, length 10, TSval, TSecr
                segment.tsVal = word(bytes, at + 2);
            }
            if(kind == 3 && length == 3) {   // RFC 7323 section 2.2: kind 3, length 3, shift.cnt
                segment.windowScale
                  = std::min<std::uint8_t>(bytes.u8(at + 2), 14);   // section 2.3: at most 14
            }
            if(kind
               == 5) {   // RFC 2018 section 3: kind 5, then the left and right edge of each block
                for(std::size_t block = at + 2; block + 8 <= at + length && segment.blockCount < 4;
                    block += 8)
                {
                    segment.blocks[segment.blockCount++]
                      = Range{word(bytes, block), word(bytes, block + 4)};
                }
            }
            at += length;
        }
        return segment;
    }

    // An IPv6 packet: the EtherType and the header's version field, 6 (RFC 8200 section 3). A host drops one that says
    // another (Linux: ip6_rcv_core, "hdr->version != 6"), and no checksum covers the field - the pseudo header (section
    // 8.1) leaves it out: a bit flipped there makes a frame the station never took, every checksum right. IPv4's is
    // in its header checksum (intact()).
    [[nodiscard]] static bool ofIpv6(Detail::Bytes const& bytes) {
        return bytes.u16(12) == 0x86dd && (bytes.u8(14) >> 4) == 6;
    }

    static constexpr std::size_t mostConnections = 4096;

    // A TCP segment whose checksums are right: the IPv4 header's (RFC 791 section 3.1) and the segment's over its
    // pseudo header (RFC 9293 section 3.1; RFC 8200 section 8.1). Read as read() reads it.
    [[nodiscard]] static bool intact(std::span<std::byte const> frame) {
        Detail::Bytes const bytes{frame};
        if(!read(frame)) { return false; }
        if(bytes.u16(12) == 0x0800) {
            std::size_t const header = static_cast<std::size_t>(bytes.u8(14) & 0x0f) * 4;
            std::size_t const total  = bytes.u16(14 + 2);
            if(!Detail::sumsToOnes(bytes.from(14).first(header).sum())) { return false; }
            std::uint32_t const pseudo = bytes.from(14 + 12).first(8).sum() + Detail::protocolTcp
                                       + static_cast<std::uint32_t>(total - header);
            return Detail::sumsToOnes(bytes.from(14 + header).first(total - header).sum(pseudo));
        }
        std::size_t const   length = bytes.u16(14 + 4);
        std::uint32_t const pseudo = bytes.from(14 + 8).first(32).sum()
                                   + static_cast<std::uint32_t>(length) + Detail::protocolTcp;
        return Detail::sumsToOnes(bytes.from(14 + 40).first(length).sum(pseudo));
    }

private:
    // The data the station was given, merged, kept while the connection lives: bounded - with more, it stops judging
    // what it no longer knows.
    static constexpr std::size_t mostRanges = 64;

    // A send window as one rule of updating it leaves it (RFC 9293 section 3.10.7.4; Linux's tcp_may_update_window):
    // SND.UNA, SND.WND, SND.WL1, SND.WL2. Its right edge is SND.UNA + SND.WND.
    struct SendWindow {
        std::uint32_t una{};
        std::uint32_t wnd{};
        std::uint32_t wl1{};
        std::uint32_t wl2{};

        [[nodiscard]] std::uint32_t edge() const { return una + wnd; }
    };

    // What the station knew before a run of segments it was given: the peer's acknowledgement it had taken, the
    // right edge of the peer's window, and whether that window was shut.
    struct RunStart {
        std::uint32_t una{};
        std::uint32_t edge{};
        bool          shut{false};
    };

    struct Owed {
        Time by{};
        bool atOnce{false};
    };

    struct Connection {
        bool ourSyn{false};
        bool theirSyn{false};
        bool synchronized{false};   // a segment that is no SYN was seen after both SYNs
        // The station sent a segment that is no SYN: it holds the connection. Until then it may not: the
        // acknowledgement of its SYN-ACK refused for want of room (Linux: the accept queue full, tcp_check_req), and
        // with it what follows - nothing is owed for that.
        bool                        established{false};
        std::uint32_t               iss{};
        std::uint32_t               irs{};
        std::optional<std::uint8_t> ourScaleOffer{};
        std::optional<std::uint8_t> theirScaleOffer{};
        std::uint16_t               theirSynWindow{};
        std::optional<std::uint32_t>
          tsRecent{};   // TS.Recent as the station keeps it (RFC 7323 section 4.3)
        // TS.Recent by section 4.3 (2) as written, which a repeat refused as old moves too (given()).
        std::optional<std::uint32_t> tsRecentAsWritten{};
        std::optional<std::uint32_t> theirSynAck{};

        // The station's sending: one past the furthest sequence number it sent (SND.MAX), the furthest acknowledgement
        // of the peer's it had to take, the window by RFC 9293's rule and by Linux's, and the largest window the peer
        // ever offered.
        std::uint32_t sndMax{};
        std::uint32_t unaTaken{};
        SendWindow    byRfc{};
        SendWindow    byKernel{};
        // By Linux's rule, of a station that refused every segment it may have refused (updateWindows).
        SendWindow refusing{};
        // The furthest acknowledgement the station was given of octets it had sent - SND.UNA is not past it -, and the
        // largest window byRfc held: MAX.SND.WND (RFC 5961 section 5.2) is no smaller.
        std::uint32_t farthestAck{};
        std::uint32_t largestWindow{};

        // The station's receiving: the data it was given (in segments whose acknowledgement it could take), its last
        // acknowledgement and the right edge that one offered, the furthest edge it ever offered, and whether its
        // window was shut.
        std::vector<Range> given{};
        bool               givenForgotten{false};
        std::uint32_t      ourAck{};
        std::uint32_t      ourEdge{};
        std::uint32_t      farthestEdge{};
        bool               edgeKnown{false};   // an acknowledgement of the station's was seen
        // What the station's last acknowledgement reported holding beyond it (RFC 2018 section 4: every ACK that
        // does not acknowledge the highest data received carries the blocks): the gaps it knows of. Data it was
        // given out of order and reported nothing of, it may have dropped for want of room.
        std::vector<Range> reported{};
        bool               windowShut{false};
        // The sequence number past the peer's FIN, once it was given one (theirs).
        std::optional<std::uint32_t> theirFin{};

        // The station's last segment, if it was a pure acknowledgement (repeatedAck), and how many segments of the
        // peer's are still to be answered: each may be, with the same acknowledgement as the one before.
        std::optional<Segment> lastPure{};
        std::uint32_t          answersOwed{0};
        // Beside those, the segments the station refuses - older than TS.Recent, not acceptable, a SYN again -: each is
        // owed an acknowledgement of its own (RFC 7323 section 5.3, R1; RFC 9293 section 3.10.7.4, first), whatever
        // the station's acknowledgement covers. And until when a run of segments given may begin and find them still
        // owed (Bounds::immediateAck after the last).
        std::uint32_t refusalsOwed{0};
        Time          refusalsBy{};
        // The answers under Bounds::limitedAnswers: until when an acknowledgement alone may be one to the last segment
        // that draws one, and when the last that may have been left.
        std::optional<Time> limitedBy{};
        std::optional<Time> limitedAnswerAt{};
        // What the station said last, in a segment of any kind.
        std::optional<Segment> lastSaid{};

        // A SYN of the peer's with another sequence number while the station's SYN-ACK is not yet acknowledged
        // (SYN-RECEIVED): the station refuses it - outside the window it is answered with an acknowledgement and
        // dropped (RFC 9293 section 3.10.7.4, first), inside it challenged (RFC 5961 section 4.2) - or starts the
        // handshake over with it, which its next SYN-ACK shows by acknowledging it. Until then it is not the
        // handshake's.
        std::optional<Segment> laterSyn{};

        // Whether the last segment of the connection was the station's; and what it knew of the peer's
        // acknowledgement and window before the run of segments it was given since.
        bool     lastSent{true};
        RunStart runStart{};
        // The question for the peer's hardware address has just ended: what the station sends next may be what was
        // parked behind it, made before segments it was given meanwhile (resolved).
        bool waited{false};

        // An answer the station owes: by when, and whether it is one owed at once; and as it was at the last
        // checkpoint().
        std::optional<Owed> owed{};
        std::optional<Owed> owedAtCheckpoint{};
    };

    // RFC 9293 section 3.4: sequence numbers compare modulo 2^32.
    [[nodiscard]] static constexpr bool before(std::uint32_t a,
                                               std::uint32_t b) {
        return static_cast<std::int32_t>(a - b) < 0;
    }

    // The later of two sequence numbers.
    [[nodiscard]] static constexpr std::uint32_t later(std::uint32_t a,
                                                       std::uint32_t b) {
        return before(a, b) ? b : a;
    }

    // The right edge of the peer's window, the farthest of what the two rules leave, whether the station took the
    // segments it may have refused or not.
    [[nodiscard]] static std::uint32_t peerEdge(Connection const& connection) {
        return later(later(connection.byRfc.edge(), connection.byKernel.edge()),
                     connection.refusing.edge());
    }

    [[nodiscard]] static std::uint32_t word(Detail::Bytes const& bytes,
                                            std::size_t          at) {
        return (static_cast<std::uint32_t>(bytes.u16(at)) << 16) | bytes.u16(at + 2);
    }

    // The window shifts: what the peer's window fields are shifted by, and the station's. Both only when both SYNs
    // carried the option (RFC 7323 section 2.3: "otherwise, it MUST set both ... to zero").
    [[nodiscard]] static unsigned theirShift(Connection const& connection) {
        return connection.ourScaleOffer && connection.theirScaleOffer ? *connection.theirScaleOffer
                                                                      : 0U;
    }

    [[nodiscard]] static unsigned ourShift(Connection const& connection) {
        return connection.ourScaleOffer && connection.theirScaleOffer ? *connection.ourScaleOffer
                                                                      : 0U;
    }

    static void handshake(Connection&    connection,
                          Segment const& segment,
                          bool           sent) {
        // A SYN without ACK on a connection that was up: the same pair of sockets again, a new handshake.
        if(!segment.ackFlag && connection.synchronized) { connection = Connection{}; }
        if(sent) {
            connection.ourSyn        = true;
            connection.iss           = segment.seq;
            connection.sndMax        = segment.seq + 1;
            connection.ourScaleOffer = segment.windowScale;
            if(segment.ackFlag) {
                // A SYN-ACK: the station's first acknowledgement, its window not scaled (RFC 7323 section 2.2).
                connection.ourAck       = segment.ack;
                connection.ourEdge      = segment.ack + segment.window;
                connection.farthestEdge = connection.ourEdge;
                connection.edgeKnown    = true;
                connection.windowShut   = segment.window == 0;
            }
        } else {
            connection.theirSyn        = true;
            connection.irs             = segment.seq;
            connection.theirScaleOffer = segment.windowScale;
            connection.theirSynWindow  = segment.window;
            connection.tsRecent        = segment.tsVal;   // RFC 7323 section 4.3 (2): from the SYN
            connection.tsRecentAsWritten = segment.tsVal;
            connection.theirSynAck = segment.ackFlag ? std::optional{segment.ack} : std::nullopt;
            connection.given.assign(1, Range{segment.seq, segment.seq + 1});
            connection.givenForgotten = false;
        }
        if(!connection.ourSyn || !connection.theirSyn) { return; }
        // The first window: the peer's SYN's, not scaled, SND.WL1 its SEG.SEQ; SND.UNA what its SYN-ACK acknowledged,
        // or ISS (RFC 9293 section 3.10.7.4, SYN-SENT and SYN-RECEIVED).
        std::uint32_t const una
          = connection.theirSynAck && *connection.theirSynAck == connection.iss + 1
            ? *connection.theirSynAck
            : connection.iss;
        SendWindow const first{.una = una,
                               .wnd = connection.theirSynWindow,
                               .wl1 = connection.irs,
                               .wl2 = una};
        connection.unaTaken      = una;
        connection.byRfc         = first;
        connection.byKernel      = first;
        connection.refusing      = first;
        connection.farthestAck   = una;
        connection.largestWindow = first.wnd;
        connection.runStart = RunStart{.una = una, .edge = first.edge(), .shut = first.wnd == 0};
    }

    // One past the last octet the station was given without a gap, from the peer's SYN on: as far as RCV.NXT can be.
    [[nodiscard]] static std::uint32_t givenTo(Connection const& connection) {
        std::uint32_t end = connection.irs + 1;
        for(auto const& range : connection.given) {
            if(before(end, range.left)) { break; }
            if(before(end, range.right)) { end = range.right; }
        }
        return end;
    }

    // The end of all the data given, out of order too.
    [[nodiscard]] static std::uint32_t givenEnd(Connection const& connection) {
        return connection.given.empty()
                || before(connection.given.back().right, givenTo(connection))
               ? givenTo(connection)
               : connection.given.back().right;
    }

    [[nodiscard]] static bool givenCovers(Connection const& connection,
                                          Range const&      range) {
        std::uint32_t at = range.left;
        for(auto const& data : connection.given) {
            if(!before(at, range.right)) { break; }
            if(before(at, data.left)) { return false; }
            if(before(at, data.right)) { at = data.right; }
        }
        return !before(at, range.right);
    }

    // Kept sorted by the left edge, merged where they touch.
    static void give(Connection& connection,
                     Range       data) {
        if(!before(data.left, data.right) || connection.givenForgotten) { return; }
        auto merged               = merge(connection.given, data);
        connection.givenForgotten = merged.size() > mostRanges;
        connection.given          = std::move(merged);
    }

    // `given` - sorted by the left edge, merged where its ranges touch - with `data` in it, the same way.
    [[nodiscard]] static std::vector<Range> merge(std::vector<Range> const& given,
                                                  Range                     data) {
        std::vector<Range> merged;
        merged.reserve(given.size() + 1);
        bool placed = false;
        for(auto const& range : given) {
            if(!placed && before(data.left, range.left)) {
                append(merged, data);
                placed = true;
            }
            append(merged, range);
        }
        if(!placed) { append(merged, data); }
        return merged;
    }

    // `range`, after every range of `merged`: into the last one, when that one reaches it.
    static void append(std::vector<Range>& merged,
                       Range               range) {
        if(!merged.empty() && !before(merged.back().right, range.left)) {
            if(before(merged.back().right, range.right)) { merged.back().right = range.right; }
            return;
        }
        merged.push_back(range);
    }

    // The frame's own rules.
    [[nodiscard]] std::optional<std::string_view> judge(std::span<std::byte const> frame,
                                                        bool                       sent,
                                                        Time                       at) {
        auto const segment = read(frame);
        if(!segment) {
            resolution(frame, sent, at);
            return std::nullopt;
        }
        // What the station was given is evidence only when it took it: its checksums right. Not more - a frame
        // with a bit flipped in its padding is one no host may send (WireCheck), and a stack takes it all the same.
        if(!sent && !intact(frame)) { return std::nullopt; }
        // Nor is a frame to another hardware address: the station's link drops it (a bit flipped in the Ethernet
        // header, which no checksum here covers). Its own address is the source of what it sends.
        if(sent) {
            std::ranges::copy(frame.subspan(6, 6), ownMac_.begin());
            macKnown_ = true;
        } else if(macKnown_ && (std::to_integer<unsigned>(frame[0]) & 1U) == 0
                  && !std::ranges::equal(frame.first(6), ownMac_))
        {
            return std::nullopt;
        }
        // Bounded: a station that is scanned from a thousand ports forgets, and then judges less.
        if(connections_.size() > mostConnections) { connections_.clear(); }
        // A segment to the peer: the station holds its hardware address.
        if(sent) { resolved(segment->destination, at); }
        Key const key = segment->keyFor(sent);
        if(segment->rst) {
            // The connection ends here (or a challenge ACK follows that nothing is kept for): what it owed with it.
            connections_.erase(key);
            return std::nullopt;
        }
        auto& connection = connections_[key];
        if(segment->syn) {
            peerSynShown_ = peerSynShown_ || !sent;
            // A copy of a SYN the handshake had (doubled, held back, sent again): nothing new to learn from it.
            bool const copy = connection.synchronized
                           && (sent ? connection.ourSyn && segment->seq == connection.iss
                                    : connection.theirSyn && segment->seq == connection.irs);
            // One of the peer's in SYN-RECEIVED with another sequence number (laterSyn).
            bool const later = !sent && connection.ourSyn && connection.theirSyn
                            && !connection.synchronized && segment->seq != connection.irs;
            if(later) {
                connection.laterSyn = *segment;
            } else if(!copy) {
                if(sent && connection.laterSyn && segment->ackFlag
                   && segment->ack == connection.laterSyn->seq + 1)
                {
                    handshake(connection, *connection.laterSyn, false);
                }
                connection.laterSyn.reset();
                handshake(connection, *segment, sent);
            }
            // A SYN of the peer's again is answered with the acknowledgement the station sent before - on a
            // synchronized connection a segment it cannot take, answered like one (RFC 9293 section 3.10.7.4, first;
            // RFC 5961 section 4.2). A copy begins a run of segments given as any other segment does (theirs):
            // counted before the run began, its answer was forgiven with what the station owed before the run.
            if(!sent) {
                if(copy) {
                    beginRun(connection, at);
                    refused(connection, at);
                    connection.limitedBy = at + bounds_.immediateAck;
                } else {
                    ++connection.answersOwed;
                }
            }
            return std::nullopt;
        }
        if(!connection.ourSyn || !connection.theirSyn) {
            // No handshake seen: nothing is known, and nothing is kept for it.
            if(sent) { ++unjudged_; }
            if(!connection.ourSyn && !connection.theirSyn) { connections_.erase(key); }
            return std::nullopt;
        }
        connection.synchronized = true;
        if(sent) { ++judged_; }
        return sent ? ours(connection, *segment, at) : theirs(connection, *segment, at);
    }

    // A segment the station sent.
    [[nodiscard]] std::optional<std::string_view> ours(Connection&    connection,
                                                       Segment const& segment,
                                                       Time           at) {
        // Whatever the station owed, this answers it.
        connection.owed.reset();
        connection.owedAtCheckpoint.reset();
        connection.established = true;

        std::optional<std::string_view> found;
        std::uint32_t const             end = segment.seq + segment.span();
        if(segment.span() != 0) {
            RunStart const known
              = bounds_.asMade && !connection.waited ? knownNow(connection) : connection.runStart;
            bool const keepalive = segment.length <= 1 && !segment.fin
                                && segment.seq + 1 == known.una && known.una == connection.sndMax;
            if(before(segment.seq, known.una) && !keepalive) { found = resentBelowAck; }
            if(before(connection.sndMax, end)) {
                // Octets never sent before: inside the window, or one octet into a shut one (a probe).
                std::uint32_t const edge = later(peerEdge(connection), known.edge);
                bool const          probe
                  = end == edge + 1 && segment.span() == 1
                 && (connection.byRfc.wnd == 0 || connection.byKernel.wnd == 0 || known.shut);
                if(!found && before(edge, end) && !probe) { found = pastTheWindow; }
                connection.sndMax = end;
            }
        }

        if(segment.ackFlag) {
            if(!found && !connection.givenForgotten) {
                if(before(givenTo(connection), segment.ack)) { found = ackBeyondData; }
                for(std::size_t i = 0; i < segment.blockCount && !found; ++i) {
                    auto const& block = segment.blocks[i];
                    if(before(block.left, block.right) && !givenCovers(connection, block)) {
                        found = ackBeyondData;
                    }
                }
            }
            std::uint32_t const window = static_cast<std::uint32_t>(segment.window)
                                      << ourShift(connection);
            std::uint32_t const edge   = segment.ack + window;
            // RFC 7323 section 2.4: less than one unit of the scale is no shrinking.
            std::uint32_t const unit = 1U << ourShift(connection);
            if(!found && connection.edgeKnown && before(edge, connection.farthestEdge)
               && connection.farthestEdge - edge >= unit)
            {
                found = shrunkWindow;
            }
            if(!connection.edgeKnown || before(connection.farthestEdge, edge)) {
                connection.farthestEdge = edge;
            }
            connection.reported.clear();
            for(std::size_t i = 0; i < segment.blockCount; ++i) {
                if(before(segment.ack, segment.blocks[i].left)) {
                    connection.reported.push_back(segment.blocks[i]);
                }
            }
            connection.edgeKnown  = true;
            connection.ourAck     = segment.ack;
            connection.ourEdge    = edge;
            connection.windowShut = window == 0;
        }

        bool const pure = segment.ackFlag && segment.span() == 0;
        if(pure) {
            bool const probe
              = segment.seq + 1 == connection.sndMax || segment.seq + 1 == connection.unaTaken;
            if(!found && connection.lastPure && sameAnswer(*connection.lastPure, segment) && !probe
               && connection.answersOwed == 0 && connection.refusalsOwed == 0)
            {
                found = repeatedAck;
            }
            connection.lastPure = segment;
            if(connection.limitedBy && at <= *connection.limitedBy) {
                connection.limitedAnswerAt = at;
                connection.limitedBy.reset();
            }
            // Which answer it is: one that says nothing new is a refused segment's, if one is owed. One that does -
            // data acknowledged, room - need not be: a window update made before the segment came may still have been
            // in the driver's ring, the answer behind it. A probe asks the peer, it answers nothing.
            bool const nothingNew
              = connection.lastSaid && saysTheSame(*connection.lastSaid, segment);
            if(!probe && nothingNew && connection.refusalsOwed != 0) {
                --connection.refusalsOwed;
            } else if(!probe && connection.answersOwed != 0) {
                --connection.answersOwed;
            }
        } else {
            connection.lastPure.reset();
        }
        if(segment.ackFlag) { connection.lastSaid = segment; }
        connection.lastSent = true;
        return found;
    }

    // Whether two pure acknowledgements are the same (RFC 5681 section 2).
    [[nodiscard]] static bool sameAnswer(Segment const& a,
                                         Segment const& b) {
        return a.seq == b.seq && saysTheSame(a, b);
    }

    // Whether two segments tell the peer the same: acknowledgement, window and SACK blocks.
    [[nodiscard]] static bool saysTheSame(Segment const& a,
                                          Segment const& b) {
        if(a.ack != b.ack || a.window != b.window || a.blockCount != b.blockCount) { return false; }
        for(std::size_t i = 0; i < a.blockCount; ++i) {
            if(a.blocks[i].left != b.blocks[i].left || a.blocks[i].right != b.blocks[i].right) {
                return false;
            }
        }
        return true;
    }

    // What the station knows of the peer from all it was given so far.
    [[nodiscard]] static RunStart knownNow(Connection const& connection) {
        return {.una  = connection.unaTaken,
                .edge = peerEdge(connection),
                .shut = connection.byRfc.wnd == 0 || connection.byKernel.wnd == 0};
    }

    // The first of a run of segments given (the station's last segment was its own): what the station knew before
    // it, for what it sends after the run - a link driver reads several frames before it writes what the stack made
    // of the first.
    void beginRun(Connection& connection,
                  Time        at) const {
        if(!connection.lastSent) { return; }
        connection.runStart = knownNow(connection);
        connection.lastSent = false;
        // Everything given before was acknowledged: whatever was owed for it is answered. Not while data given out of
        // order lies beyond the acknowledgement: each such segment is owed an answer of its own (RFC 5681 section
        // 3.2, "an immediate duplicate ACK"), and the in-order data acknowledged says nothing of those the driver has
        // not written yet. Nor the answers to segments the station refused (refusalsOwed): its acknowledgement of
        // the data is no answer to those, and one the driver has not written yet still comes - a window update the
        // stack made before the refusal on the wire first, the answer after it, the same acknowledgement and window
        // twice (Linux v6.12 too: tcp_validate_incoming answers a pure ACK tcp_paws_discard refuses with
        // tcp_send_dupack, a fresh tcp_send_ack). For Bounds::immediateAck after the last: an answer held back by the
        // station's limit (Linux: tcp_oow_rate_limited) never comes.
        if(!before(connection.ourAck, givenEnd(connection))) {
            connection.answersOwed = 0;
            if(at > connection.refusalsBy) { connection.refusalsOwed = 0; }
        }
    }

    // A segment the station refuses and owes an acknowledgement in reply of its own (refusalsOwed).
    void refused(Connection& connection,
                 Time        at) const {
        ++connection.refusalsOwed;
        connection.refusalsBy = at + bounds_.immediateAck;
    }

    // A segment the station was given.
    [[nodiscard]] std::optional<std::string_view> theirs(Connection&    connection,
                                                         Segment const& segment,
                                                         Time           at) {
        beginRun(connection, at);
        connection.waited           = false;
        std::uint32_t const span    = segment.span();
        std::uint32_t const end     = segment.seq + span;
        std::uint32_t const highest = givenTo(connection);   // RCV.NXT is between ourAck and this
        // Acceptable to the station whatever its RCV.NXT: RFC 9293 section 3.10.7.4, the four cases of the test, at
        // every RCV.NXT from its last acknowledgement to `highest` and the edge it offered last (less a unit of the
        // scale, by which it may have drawn it back).
        std::uint32_t const edge = connection.ourEdge - ((1U << ourShift(connection)) - 1U);
        bool const          taken
          = connection.windowShut
            ? span == 0 && segment.seq == connection.ourAck && connection.ourAck == highest
            : (span == 0 ? !before(segment.seq, highest) && before(segment.seq, edge)
                         : (!before(segment.seq, highest) && before(segment.seq, edge))
                             || (!before(end - 1, highest) && before(end - 1, edge)));

        // RFC 5961 section 5.2: "The ACK value is considered acceptable only if it is in the range of ((SND.UNA -
        // MAX.SND.WND) <= SEG.ACK <= SND.NXT). All incoming segments whose ACK value doesn't satisfy the above
        // condition MUST be discarded and an ACK sent back", data and all (Linux: tcp_ack,
        // SKB_DROP_REASON_TCP_TOO_OLD_ACK) - where a station does so, a MAY. On a wire that reorders, the peer's
        // segments come so: more than a window of the station's data acknowledged by the ones that overtook them.
        bool const tooOld
          = segment.ackFlag
         && before(segment.ack, connection.farthestAck - std::max(connection.largestWindow, 1U));

        // RFC 7323 section 5.3, R1: a segment whose TSval is less than TS.Recent is not acceptable either; R3:
        // TS.Recent takes the TSval of a segment taken that begins at or before Last.ACK.sent - the station's last
        // acknowledgement, known here (Linux: tcp_replace_ts_recent, before(seq, rcv_wup) refused).
        bool const stale
          = segment.tsVal && connection.tsRecent && before(*segment.tsVal, *connection.tsRecent);
        // RFC 7323 section 4.3 (2) as written - "If: SEG.TSval >= TS.Recent and SEG.SEQ <= Last.ACK.sent then
        // SEG.TSval is copied to TS.Recent" - asks no window first, where section 5.3 puts R2 (the window) before R3;
        // appendix H (f)(1) wants a retransmission sent for a lost <ACK> to update it. A station may take that
        // reading for a repeat of data it holds, refused as old (this stack: Tcp::recordRepeat, from one segment
        // behind Last.ACK.sent): a segment the peer sent before the repeat and the repeat overtook is older than
        // TS.Recent then, and R1 drops it whole (Linux v6.12: tcp_validate_incoming, tcp_paws_discard before
        // tcp_ack), its acknowledgement and its window unread. Its acknowledgement counts for resentBelowAck only
        // where neither reading drops it, and its window only where it moves the right edge on (updateWindows): the
        // widest reading. Last.ACK.sent is the station's: in a run of segments it was given, its acknowledgement of
        // the first may not be on the wire yet, so it lies anywhere from its last acknowledgement seen to `highest`.
        // Bounded as an IP datagram bounds a segment: a repeat begins less than 2^16 octets behind Last.ACK.sent.
        bool const staleAsWritten = segment.tsVal && connection.tsRecentAsWritten
                                 && before(*segment.tsVal, *connection.tsRecentAsWritten);
        // Linux's acceptability (net/ipv4/tcp_input.c, tcp_sequence): from RCV.WUP, the RCV.NXT of the last
        // acknowledgement sent - the station's last one on the wire, one its driver still holds may be past it - to
        // the edge it offered with it. A segment of data the station had all of may be taken so, its acknowledgement
        // and window with it.
        bool const takenByKernel
          = !before(end, connection.ourAck) && !before(connection.ourEdge, segment.seq);
        // At the right edge, or ending where RCV.NXT is at the most (Bounds::takesAtEdge): RCV.WUP is not past
        // `highest`, nor RCV.NXT + RCV.WND in front of the edge offered. Octets that begin at that edge are outside.
        bool const takenAtEdge = bounds_.takesAtEdge && !before(end, highest)
                              && (span == 0 ? !before(connection.ourEdge, segment.seq)
                                            : before(segment.seq, connection.ourEdge));
        // `stale` leaves a segment's acknowledgement and window unread: only where the station had to refuse it, so
        // `tsRecent` moves only with a segment it had to take - whatever its RCV.NXT (`taken`). Not with one that
        // `takenByKernel` alone takes, by the last acknowledgement on the wire: the station's own is ahead of it while
        // the driver holds its next one, and a repeat it refused by that one left TS.Recent as it was.
        if(segment.tsVal && !stale && taken && !tooOld && !before(connection.ourAck, segment.seq)) {
            connection.tsRecent = segment.tsVal;
        }
        if(segment.tsVal && !staleAsWritten && segment.ackFlag && !before(highest, segment.seq)
           && before(connection.ourAck - 0x10000U, segment.seq))
        {
            connection.tsRecentAsWritten = segment.tsVal;
        }
        // Refused as old, it tells the station nothing: its acknowledgement and its window neither.
        if(segment.ackFlag && !stale) {
            bool const valid = !before(segment.ack, connection.unaTaken)
                            && !before(connection.sndMax, segment.ack);
            if(valid && (taken || takenAtEdge) && !staleAsWritten) {
                connection.unaTaken = segment.ack;
            }
            if(!before(connection.sndMax, segment.ack)) {
                connection.farthestAck = later(connection.farthestAck, segment.ack);
            }
            updateWindows(connection,
                          segment,
                          taken && !staleAsWritten,
                          takenByKernel && !staleAsWritten);
            connection.largestWindow = std::max(connection.largestWindow, connection.byRfc.wnd);
        }

        // Without the ACK bit a segment is dropped and owed nothing: RFC 9293 section 3.10.7.4, fifth, "if the ACK
        // bit is off, drop the segment and return" - Linux asks that before acceptability (tcp_rcv_established,
        // tcp_rcv_state_process), so one outside the window goes unanswered too. Its data is not given.
        // Past the peer's FIN, which the station acknowledged: in CLOSE-WAIT, CLOSING, LAST-ACK and TIME-WAIT "This
        // should not occur since a FIN has been received from the remote side. Ignore the segment text" (RFC 9293
        // section 3.10.7.4, seventh), and a FIN there changes no state (eighth). An acceptable segment is owed
        // nothing and its data is not given; an old one (a FIN sent again) or one outside the window is still
        // answered (first) - acceptable by either reading: Linux takes one that begins at the right edge
        // (tcp_sequence) and ignores its text there as well (tcp_rcv_state_process, step 7).
        bool const pastTheirFin = connection.theirFin
                               && !before(connection.ourAck, *connection.theirFin)
                               && before(*connection.theirFin, end) && (taken || takenByKernel);
        if(span != 0 && segment.ackFlag && !pastTheirFin) {
            if(segment.fin && taken && !connection.theirFin) { connection.theirFin = end; }
            // What the station owes for it: at once for data out of order, data that fills a gap it reported (one
            // in front of data it said it holds), data it had all acknowledged before and data into its shut window;
            // otherwise within the delay.
            bool const outOfOrder = before(highest, segment.seq);
            bool const fillsGap   = before(connection.ourAck, end)
                                 && std::ranges::any_of(connection.reported, [&](Range const& range) {
                                      return before(segment.seq, range.left);
                                    });
            bool const old        = !before(connection.ourAck, end);
            bool const atOnce     = outOfOrder || fillsGap || old || connection.windowShut;
            Time const by         = at + (atOnce ? bounds_.immediateAck : bounds_.delayedAck);
            // Its acknowledgement from too far back, the station may have dropped it, and its answer is one of
            // Bounds::limitedAnswers: none is owed while the last of those is not that long ago (Linux:
            // tcp_send_challenge_ack asks __tcp_oow_rate_limited first).
            bool const heldBack = tooOld && connection.limitedAnswerAt
                               && at - *connection.limitedAnswerAt < bounds_.limitedAnswers;
            if(!heldBack) {
                if(!connection.owed || by < connection.owed->by) {
                    connection.owed = Owed{.by = by, .atOnce = atOnce};
                }
                if(!nextDeadline_ || by < *nextDeadline_) { nextDeadline_ = by; }
            }
            // Given, when its acknowledgement was one the station could take: none beyond what it sent (RFC 9293
            // section 3.10.7.4; the lower bound of RFC 5961 section 5.2 is a MAY).
            if(!before(connection.sndMax, segment.ack)) { give(connection, {segment.seq, end}); }
        }
        // Each segment of the peer's may be answered - with what the station said before when it brings nothing new
        // to it: data it has no room for, has already or that is out of order, a segment it cannot take or refuses
        // as old (RFC 7323 section 5.3, R1). Counted, not matched to its answer: a link driver reads several frames
        // before it writes what the stack made of the first. One it refuses - by either reading of TS.Recent, or not
        // acceptable by either reading of the window - is owed an answer beyond the run (refusalsOwed). An
        // acknowledgement alone that it took is not answered: RFC 9293 section 3.10.7.4, fifth, answers only one of
        // something not yet sent, RFC 5961 section 5.2 one from too far behind SND.UNA, and RFC 5681 section 3.2 a
        // segment out of order - so at RCV.NXT, known when the station acknowledged all it was given. Counted all
        // the same, it hid an answer sent twice.
        bool const onlyAcknowledges
          = segment.ackFlag && span == 0 && taken && segment.seq == connection.ourAck
         && connection.ourAck == highest && !before(segment.ack, connection.unaTaken)
         && !before(connection.sndMax, segment.ack);
        bool const refusable = stale || staleAsWritten || !(taken || takenByKernel);
        if(tooOld || (span == 0 && refusable)) { connection.limitedBy = at + bounds_.immediateAck; }
        if(segment.ackFlag && refusable) {
            refused(connection, at);
        } else if(!onlyAcknowledges) {
            ++connection.answersOwed;
        }
        return std::nullopt;
    }

    // The peer's window, by both rules. Only from an acknowledgement in [SND.UNA, SND.MAX] (RFC 9293 section
    // 3.10.7.4: "If SND.UNA =< SEG.ACK =< SND.NXT, the send window should be updated"). From a segment the station
    // may have refused (`rfcTook` false: not acceptable at every RCV.NXT it can have by RFC 9293's test, `kernelTook`
    // false: not by Linux's; either: older than TS.Recent), only what moves the right edge on - SND.WL1 and SND.WL2
    // with it, not otherwise: had it been refused, the edge would stand where it was, and the next update be taken.
    // Where it moves the edge on it moves SND.WL1 too, and a segment sent later that begins before it - a repeat with
    // a window of its own - is taken only by a station that refused it: the window of that one is kept beside
    // (`refusing`), by Linux's rule alone, which moves the edge on wherever RFC 9293's does.
    static void updateWindows(Connection&    connection,
                              Segment const& segment,
                              bool           rfcTook,
                              bool           kernelTook) {
        auto const rfc    = connection.byRfc;
        auto const kernel = connection.byKernel;
        updateWindows(connection, segment, connection.byRfc, connection.byKernel);
        if(kernelTook) {
            auto unread = connection.byRfc;
            updateWindows(connection, segment, unread, connection.refusing);
        }
        if(!rfcTook && !before(rfc.edge(), connection.byRfc.edge())) { connection.byRfc = rfc; }
        if(!kernelTook && !before(kernel.edge(), connection.byKernel.edge())) {
            connection.byKernel = kernel;
        }
    }

    static void updateWindows(Connection const& connection,
                              Segment const&    segment,
                              SendWindow&       rfc,
                              SendWindow&       kernel) {
        std::uint32_t const window  = static_cast<std::uint32_t>(segment.window)
                                   << theirShift(connection);
        auto const          inRange = [&](SendWindow const& send) {
            return !before(segment.ack, send.una) && !before(connection.sndMax, segment.ack);
        };
        // RFC 9293: "If (SND.WL1 < SEG.SEQ or (SND.WL1 = SEG.SEQ and SND.WL2 =< SEG.ACK)), set SND.WND <- SEG.WND".
        if(inRange(rfc)) {
            rfc.una = segment.ack;
            if(before(rfc.wl1, segment.seq)
               || (rfc.wl1 == segment.seq && !before(segment.ack, rfc.wl2)))
            {
                rfc.wnd = window;
                rfc.wl1 = segment.seq;
                rfc.wl2 = segment.ack;
            }
        }
        // Linux 6.12, net/ipv4/tcp_input.c, tcp_may_update_window: after(ack, snd_una) || after(ack_seq, snd_wl1)
        // || (ack_seq == snd_wl1 && (nwin > snd_wnd || !nwin)); tcp_update_wl sets snd_wl1 alone.
        if(inRange(kernel)) {
            if(before(kernel.una, segment.ack) || before(kernel.wl1, segment.seq)
               || (segment.seq == kernel.wl1 && (window > kernel.wnd || window == 0)))
            {
                kernel.wnd = window;
                kernel.wl1 = segment.seq;
            }
            kernel.una = segment.ack;
        }
    }

    // The earliest answer any connection still owes.
    void findNextDeadline() {
        nextDeadline_.reset();
        for(auto const& [key, connection] : connections_) {
            if(connection.owed && (!nextDeadline_ || connection.owed->by < *nextDeadline_)) {
                nextDeadline_ = connection.owed->by;
            }
        }
    }

    // A question for a hardware address the station asked every station (RFC 826: an ARP request to the broadcast
    // address; RFC 4861 section 7.2.2: a Neighbor Solicitation to the solicited-node multicast address) and that is
    // not answered yet: the address asked for and the station's own that asked (where the answer is addressed). A
    // question to one station is the reachability probe of an entry the station holds and sends with (RFC 4861
    // section 7.3.3, Linux's NUD_PROBE), no resolution. Answered by what every host takes: an ARP reply from the
    // address to the one that asked, to the station's hardware address, naming a hardware address of one station
    // (RFC 826; RFC 1812 section 3.3.2); a valid Neighbor Advertisement for the address (RFC 4861 section 7.1.2:
    // hop limit 255, its checksum right, the Solicited flag clear when sent to a group) with the target's link-layer
    // address, to the one that asked or to all nodes (section 7.2.5: an INCOMPLETE entry takes it whatever the
    // Solicited flag says, which picks REACHABLE or STALE only, and sends what was queued; without the option it
    // stays INCOMPLETE; Linux: net/ipv6/ndisc.c, ndisc_recv_na). Or by a segment the station sends there, which it
    // could not without one.
    using Address16 = std::array<std::uint8_t, 16>;

    struct Resolving {
        Address16 theirs{};
        Address16 ours{};
    };

    // Whether the connection of `key` is to an address the station is resolving.
    [[nodiscard]] bool resolving(Key const& key) const {
        return std::ranges::any_of(resolving_, [&](Resolving const& question) {
            return std::ranges::equal(question.theirs, std::span{key}.subspan(16, 16));
        });
    }

    // A frame that is no TCP segment: a question for a hardware address the station asks, or the answer it is given.
    void resolution(std::span<std::byte const> frame,
                    bool                       sent,
                    Time                       at) {
        if(sent) {
            if(auto const question = askedEveryone(frame)) {
                if(resolving_.size() > mostConnections) { resolving_.clear(); }
                std::erase_if(resolving_, [&](Resolving const& earlier) {
                    return earlier.theirs == question->theirs;
                });
                resolving_.push_back(*question);
            }
            return;
        }
        auto const destination = frame.first(std::min<std::size_t>(frame.size(), 6));
        bool const toUs        = macKnown_ && std::ranges::equal(destination, ownMac_);
        // An advertisement to all nodes answers every question for its target (RFC 4861 section 7.2.6); it comes
        // to their group's hardware address (RFC 2464 section 7) or, like any packet, to the station's.
        bool const toAllNodes = std::ranges::equal(destination, allNodesMac);
        if(!toUs && !toAllNodes) { return; }
        if(auto const answer = answered(frame)) {
            bool const anyone = answer->ours == allNodes;
            if(!toUs && !anyone) { return; }
            auto const asked = std::ranges::find_if(resolving_, [&](Resolving const& question) {
                return question.theirs == answer->theirs
                    && (anyone || question.ours == answer->ours);
            });
            if(asked != resolving_.end()) { resolved(answer->theirs, at); }
        }
    }

    // The resolution of `address` ended at `at`: every answer owed there is owed by Bounds::immediateAck from now on
    // at the latest, and the packets that waited for it leave.
    void resolved(Address16 const& address,
                  Time             at) {
        if(std::erase_if(resolving_,
                         [&](Resolving const& question) { return question.theirs == address; })
           == 0)
        {
            return;
        }
        for(auto& [key, connection] : connections_) {
            if(!std::ranges::equal(address, std::span{key}.subspan(16, 16))) { continue; }
            connection.waited = true;
            if(connection.owed) {
                connection.owed->by = std::max(connection.owed->by, at + bounds_.immediateAck);
            }
        }
        findNextDeadline();
    }

    static constexpr std::size_t ethernet = 14;

    // ff02::1 (RFC 4291 section 2.7.1) and its hardware address (RFC 2464 section 7: 33:33 and its last 32 bits).
    static constexpr Address16 allNodes{0xff, 0x02, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1};
    static constexpr std::array<std::byte, 6> allNodesMac{std::byte{0x33},
                                                          std::byte{0x33},
                                                          std::byte{0},
                                                          std::byte{0},
                                                          std::byte{0},
                                                          std::byte{1}};

    [[nodiscard]] static bool unicastHardware(Detail::Bytes const& bytes,
                                              std::size_t          at) {
        bool zero = true;
        for(std::size_t i = 0; i < 6; ++i) { zero = zero && bytes.u8(at + i) == 0; }
        return (bytes.u8(at) & 1U) == 0 && !zero;
    }

    // RFC 826 over Ethernet and IPv4: EtherType 0x0806, hardware type 1, protocol 0x0800, lengths 6 and 4; the
    // operation (1 request, 2 reply).
    [[nodiscard]] static bool arpOf(Detail::Bytes const& bytes,
                                    std::uint16_t        operation) {
        return bytes.size() >= ethernet + 28 && bytes.u16(12) == 0x0806 && bytes.u16(ethernet) == 1
            && bytes.u16(ethernet + 2) == 0x0800 && bytes.u8(ethernet + 4) == 6
            && bytes.u8(ethernet + 5) == 4 && bytes.u16(ethernet + 6) == operation;
    }

    // ICMPv6 right behind the IPv6 header (RFC 8200 section 3), of `type` and code 0, hop limit 255 (RFC 4861
    // sections 7.1.1, 7.1.2): where its message begins; 0 otherwise. 24 octets of message at least: the target.
    [[nodiscard]] static std::size_t neighborDiscovery(Detail::Bytes const& bytes,
                                                       std::uint8_t         type) {
        constexpr std::size_t icmp = ethernet + 40;
        if(bytes.size() < icmp + 24 || !ofIpv6(bytes)
           || bytes.u8(ethernet + 6) != Detail::protocolIcmpv6 || bytes.u8(ethernet + 7) != 255
           || bytes.u8(icmp) != type || bytes.u8(icmp + 1) != 0)
        {
            return 0;
        }
        return icmp;
    }

    template<std::size_t Count>
    [[nodiscard]] static Address16 address(Detail::Bytes const& bytes,
                                           std::size_t          at) {
        Address16 octets{};
        for(std::size_t i = 0; i < Count; ++i) { octets[i] = bytes.u8(at + i); }
        return octets;
    }

    // A question the station sent to every station: what it asked for and from which of its addresses.
    [[nodiscard]] static std::optional<Resolving> askedEveryone(std::span<std::byte const> frame) {
        Detail::Bytes const bytes{frame};
        if((bytes.u8(0) & 1U) == 0) { return std::nullopt; }
        if(arpOf(bytes, 1)) {
            return Resolving{.theirs = address<4>(bytes, ethernet + 24),
                             .ours   = address<4>(bytes, ethernet + 14)};
        }
        auto const icmp = neighborDiscovery(bytes, 135);
        if(icmp == 0) { return std::nullopt; }
        return Resolving{.theirs = address<16>(bytes, icmp + 8),
                         .ours   = address<16>(bytes, ethernet + 8)};
    }

    // The answer to a question the station was given: who answered, and to which of its addresses.
    [[nodiscard]] static std::optional<Resolving> answered(std::span<std::byte const> frame) {
        Detail::Bytes const bytes{frame};
        if(arpOf(bytes, 2)) {
            if(!unicastHardware(bytes, ethernet + 8)) { return std::nullopt; }
            return Resolving{.theirs = address<4>(bytes, ethernet + 14),
                             .ours   = address<4>(bytes, ethernet + 24)};
        }
        auto const icmp = neighborDiscovery(bytes, 136);
        if(icmp == 0) { return std::nullopt; }
        // Sent to a group, the Solicited flag is clear (RFC 4861 section 7.1.2).
        bool const toGroup = bytes.u8(ethernet + 24) == 0xff;
        if(toGroup && (bytes.u8(icmp + 4) & 0x40U) != 0) { return std::nullopt; }
        std::size_t const   length = bytes.u16(ethernet + 4);
        std::uint32_t const pseudo = bytes.from(ethernet + 8).first(32).sum()
                                   + static_cast<std::uint32_t>(length) + Detail::protocolIcmpv6;
        if(icmp + length > bytes.size()
           || !Detail::sumsToOnes(bytes.from(icmp).first(length).sum(pseudo)))
        {
            return std::nullopt;
        }
        // The options (RFC 4861 section 4.6): type, length in units of 8 octets; type 2 the target's link-layer
        // address.
        bool linkLayer = false;
        for(std::size_t at = icmp + 24; at + 2 <= icmp + length && bytes.u8(at + 1) != 0;
            at += std::size_t{8} * bytes.u8(at + 1))
        {
            linkLayer
              = linkLayer
             || (bytes.u8(at) == 2 && bytes.u8(at + 1) == 1 && unicastHardware(bytes, at + 2));
        }
        if(!linkLayer) { return std::nullopt; }
        return Resolving{.theirs = address<16>(bytes, icmp + 8),
                         .ours   = address<16>(bytes, ethernet + 24)};
    }

    std::array<std::byte, 6>  ownMac_{};
    bool                      macKnown_{false};
    Bounds                    bounds_{};
    std::map<Key, Connection> connections_{};
    std::optional<Time>       nextDeadline_{};
    std::vector<Resolving>    resolving_{};
    std::uint64_t             judged_{0};
    std::uint64_t             unjudged_{0};
    bool                      peerSynShown_{false};
};

}   // namespace WireCheck

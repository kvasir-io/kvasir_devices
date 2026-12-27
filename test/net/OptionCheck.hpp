#pragma once
// OptionCheck: does a station use the TCP options its handshake agreed on - and no others?
//
// WireCheck judges one frame by itself. Whether a segment may carry a timestamp or a selective acknowledgement is
// not in the segment: it was settled by the two SYNs. This check remembers. It is shown every frame of ONE station,
// those it sent and those it was given, keeps for each connection what the two SYNs offered, and judges every
// segment the station sends afterwards:
//
//   RFC 7323 section 3.2   "MAY send a TSopt in <SYN,ACK> only if it received a TSopt in the initial <SYN>";
//                          once both SYNs carried it "the TSopt MUST be sent in every non-<RST> segment for the
//                          duration of the connection"; and a connection that did not agree on it has no use for
//                          one - the receiver "MUST" ignore it, twelve octets of every segment for nothing.
//   RFC 7323 section 5.4   PAWS at the peer "puts a strong monotonicity requirement on the sender's timestamp
//                          clock": a segment stamped earlier than one before it is dropped there as an old duplicate.
//                          So the station's TSval never goes back on a connection (modulo 2^32, section 5.2) - a RST
//                          aside, which PAWS never judges (section 5.2: "RST segments ... are not subject to PAWS").
//   RFC 2018 section 4     "If the data receiver has not received a SACK-Permitted option for a given connection,
//                          it MUST NOT send SACK options on that connection."
//   RFC 2018 section 8     reneging: data a SACK block reported, then not acknowledged when the acknowledgement
//                          reaches it. The RFC permits it ("discouraged, but may be used if the receiver runs out
//                          of buffer space"); this stack promises never to (TcpOutOfOrder.hpp, OooBlock::told), and
//                          Linux answers it with a timeout and the whole window again. So the check holds the stack
//                          to that promise: an acknowledgement that stops at or inside a range the station reported
//                          is a finding. (Linux sees the same: TcpExt.TCPSACKReneging.)
//   RFC 6675 section 5.1   "In order to avoid memory deadlocks, the TCP receiver is allowed to discard data that has
//                          already been selectively acknowledged." The stack's one exception to the promise above:
//                          it holds the octet at its acknowledgement back while the reported data behind does not
//                          fit - the acknowledgement one octet short of a reported range, inside data it received -
//                          and once the peer sends that octet again it takes what fits. So an acknowledgement may then
//                          stop inside the reported ranges that data reaches (it goes in with what is parked behind
//                          it) until it has passed them. An acknowledgement inside received data that is no such hold
//                          (it had no room for the rest) licenses nothing: a stack that took the resend into reported
//                          data from there would renege without having held anything back.
//
// Like WireCheck it is written from the RFCs and includes no header of the stack. A frame the station was given is
// believed only when WireCheck finds nothing wrong with it (a damaged SYN is not a handshake), and a connection is
// judged only once both of its SYNs were seen: what the check does not know it does not judge.

#include "WireCheck.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <span>
#include <string_view>
#include <vector>

namespace WireCheck {

class OptionCheck {
public:
    // One frame of the station: `sent` when the station put it on the wire, otherwise one it was given. The rule
    // a sent segment breaks; nothing for every other frame.
    [[nodiscard]] std::optional<std::string_view> broken(std::span<std::byte const> frame,
                                                         bool                       sent) {
        auto const segment = read(frame, sent);
        if(!segment) { return std::nullopt; }
        if(!sent) {
            // What somebody else sent is evidence only when it is a frame a host may send.
            Mac from{};
            for(std::size_t i = 0; i < from.size(); ++i) {
                from[i] = std::to_integer<std::uint8_t>(frame[6 + i]);
            }
            if(WireCheck::broken(frame, from)) { return std::nullopt; }
        }
        // Bounded: a station that is scanned from a thousand ports forgets, and then judges less.
        if(connections_.size() > mostConnections) { connections_.clear(); }
        auto& connection = connections_[segment->key];

        if(segment->syn) {
            // A SYN without ACK on a connection that was up: the same pair of sockets again, a new handshake.
            if(!segment->ack && connection.synchronized) { connection = Connection{}; }
            // Not for crossing SYNs: there "both sides MAY send a TSopt in the <SYN,ACK> segment".
            bool const answer
              = sent && segment->ack && connection.theirs.seen && !connection.ours.seen;
            if(answer && segment->timestamps && !connection.theirs.timestamps) {
                return "a SYN-ACK with the timestamp option in answer to a SYN without it (RFC "
                       "7323 section "
                       "3.2)";
            }
            if(sent && segment->timestamps) {
                if(connection.ourTsVal && before(segment->tsVal, *connection.ourTsVal)) {
                    return wentBack;
                }
                connection.ourTsVal = segment->tsVal;
            }
            (sent ? connection.ours : connection.theirs)
              = Offer{.seen          = true,
                      .timestamps    = segment->timestamps,
                      .sackPermitted = segment->sackPermitted};
            return std::nullopt;
        }

        if(!connection.ours.seen || !connection.theirs.seen) {
            // No handshake seen: nothing is known, and nothing is kept for it.
            if(!connection.ours.seen && !connection.theirs.seen) {
                connections_.erase(segment->key);
            }
            return std::nullopt;
        }
        connection.synchronized = true;
        if(!sent) {
            if(segment->length == 0) { return std::nullopt; }
            Range const data{segment->seq,
                             segment->seq + static_cast<std::uint32_t>(segment->length)};
            // The octet the station holds back at its acknowledgement, sent once more: the ranges it reaches.
            if(connection.holding && within(connection.acknowledged, data)) {
                if(auto const reach = toldReachedBy(connection, data.right)) {
                    if(!connection.mayStopInsideUntil
                       || before(*connection.mayStopInsideUntil, *reach))
                    {
                        connection.mayStopInsideUntil = reach;
                    }
                }
            }
            if(connection.received.size() >= mostRanges) {
                connection.received.erase(connection.received.begin());
            }
            connection.received.push_back(data);
            return std::nullopt;
        }

        bool const agreed = connection.ours.timestamps && connection.theirs.timestamps;
        if(agreed && !segment->rst && !segment->timestamps) {
            return "a segment without the timestamp option on a connection that agreed on it (RFC "
                   "7323 "
                   "section 3.2)";
        }
        if(!agreed && segment->timestamps) {
            return "a timestamp option on a connection that did not agree on it (RFC 7323 section "
                   "3.2)";
        }
        if(segment->timestamps && !segment->rst) {
            if(connection.ourTsVal && before(segment->tsVal, *connection.ourTsVal)) {
                return wentBack;
            }
            connection.ourTsVal = segment->tsVal;
        }
        if(segment->sackBlocks && !connection.theirs.sackPermitted) {
            return "selective acknowledgements to a peer that did not permit them (RFC 2018 "
                   "section 4)";
        }
        if(segment->rst || !segment->ack) { return std::nullopt; }
        std::uint32_t const ack = segment->ackNumber;
        // An acknowledgement inside data the station was sent, one octet short of a range it reported: it holds the
        // octet there back. What lies below the acknowledgement is of no more use.
        std::erase_if(connection.received,
                      [&](Range const& data) { return !before(ack, data.right); });
        connection.holding
          = std::ranges::any_of(connection.received,
                                [&](Range const& data) { return within(ack, data); })
         && std::ranges::any_of(connection.told,
                                [&](Range const& range) { return range.left == ack + 1; });
        connection.acknowledged = ack;
        bool const mayStopInside
          = connection.mayStopInsideUntil && before(ack, *connection.mayStopInsideUntil);
        if(!mayStopInside) { connection.mayStopInsideUntil.reset(); }
        // Every range reported before: wholly acknowledged now, still above the acknowledgement - or reneged.
        std::size_t kept    = 0;
        bool        reneged = false;
        for(auto const& range : connection.told) {
            if(!before(ack, range.right)) { continue; }   // acknowledged: retired
            if(!before(ack, range.left)) { reneged = true; }
            connection.told[kept++] = range;
        }
        connection.told.resize(kept);
        if(reneged && !mayStopInside) {
            return "an acknowledgement that stops at or inside data a SACK block reported: "
                   "reneging (RFC 2018 "
                   "section 8; this stack promises never to)";
        }
        // This segment's blocks: what the station says it holds. (A D-SACK at or below the acknowledgement, RFC
        // 2883, is retired by the next segment's acknowledgement like any range it has passed.)
        for(std::size_t index = 0; index < segment->blockCount; ++index) {
            auto const& block = segment->blocks[index];
            if(!before(block.left, block.right)) { continue; }
            if(connection.told.size() >= mostRanges) {
                connection.told.erase(connection.told.begin());
            }
            connection.told.push_back(block);
        }
        return std::nullopt;
    }

    // Everything it keeps: also the connections of which it has seen one SYN so far.
    [[nodiscard]] std::size_t remembered() const { return connections_.size(); }

    // Connections whose two SYNs are known - what the check can judge at the moment.
    [[nodiscard]] std::size_t known() const {
        std::size_t count = 0;
        for(auto const& [key, connection] : connections_) {
            if(connection.ours.seen && connection.theirs.seen) { ++count; }
        }
        return count;
    }

    // A segment in a frame the station sent, as this check reads it - its key (the station's address, the other one,
    // the station's port, the other one), its acknowledgement and its SACK blocks: for a station's own check of what
    // it reported (SimNet.hpp, Station::checkReported). Nothing for a frame that is no whole TCP segment.
    [[nodiscard]] static auto sentSegment(std::span<std::byte const> frame) {
        return read(frame, true);
    }

    static constexpr std::size_t mostConnections = 4096;

private:
    static constexpr std::string_view wentBack
      = "a timestamp of the station's went back on a connection (RFC 7323 section 5.4)";

    // The station's address, the other one, the station's port, the other one.
    using Key = std::array<std::uint8_t, 36>;

    struct Offer {
        bool seen{false};
        bool timestamps{false};
        bool sackPermitted{false};
    };

    // A range of the other station's sequence space, [left, right).
    struct Range {
        std::uint32_t left{};
        std::uint32_t right{};
    };

    // Ranges the station reported in SACK blocks, kept while not acknowledged: bounded, the oldest forgotten.
    static constexpr std::size_t mostRanges = 64;

    struct Connection {
        Offer ours{};
        Offer theirs{};
        bool  synchronized{false};   // a segment that is no SYN was seen after both SYNs
        // The latest TSval the station sent on the connection, a RST's aside (RFC 7323 section 5.4).
        std::optional<std::uint32_t> ourTsVal{};
        std::vector<Range>           told{};
        // The peer's data the station was sent and has not acknowledged (bounded, the oldest forgotten), what the
        // station acknowledged last, whether that lies inside such data one octet short of a reported range - the
        // octet there held back - and, once the peer sent that octet again, up to where the acknowledgement may stop
        // inside reported data (RFC 6675 section 5.1).
        std::vector<Range>           received{};
        std::uint32_t                acknowledged{};
        bool                         holding{false};
        std::optional<std::uint32_t> mayStopInsideUntil{};
    };

    struct Segment {
        Key                  key{};
        bool                 syn{false};
        bool                 ack{false};
        bool                 rst{false};
        bool                 timestamps{false};
        std::uint32_t        tsVal{};   // with `timestamps`: the TSval, octets 2 to 5 of the option
        bool                 sackPermitted{false};
        bool                 sackBlocks{false};
        std::uint32_t        seq{};
        std::size_t          length{0};   // of the data
        std::uint32_t        ackNumber{};
        std::array<Range, 4> blocks{};   // RFC 2018 section 3: at most four fit the option area
        std::size_t          blockCount{0};
    };

    // RFC 9293 section 3.4: sequence numbers compare modulo 2^32.
    [[nodiscard]] static constexpr bool before(std::uint32_t a,
                                               std::uint32_t b) {
        return static_cast<std::int32_t>(a - b) < 0;
    }

    // Whether `at` lies in [range.left, range.right).
    [[nodiscard]] static constexpr bool within(std::uint32_t at,
                                               Range const&  range) {
        return !before(at, range.left) && before(at, range.right);
    }

    // The right edge of the farthest range the station has reported, not seen acknowledged, that begins at or before
    // `end`: what data ending there reaches, with what is parked behind it. None without one.
    [[nodiscard]] static std::optional<std::uint32_t> toldReachedBy(Connection const& connection,
                                                                    std::uint32_t     end) {
        std::optional<std::uint32_t> farthest;
        for(auto const& range : connection.told) {
            if(before(end, range.left)) { continue; }
            if(!farthest || before(*farthest, range.right)) { farthest = range.right; }
        }
        return farthest;
    }

    // The TCP segment in an Ethernet frame, if it is one and whole: unfragmented IPv4 (RFC 791 section 3.1) or
    // IPv6 with TCP as its next header (RFC 8200 section 3).
    [[nodiscard]] static std::optional<Segment> read(std::span<std::byte const> frame,
                                                     bool                       sent) {
        Detail::Bytes const bytes{frame};
        if(bytes.size() < 14 + 20 + 20) { return std::nullopt; }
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
        } else if(bytes.u16(12) == 0x86dd) {
            if(bytes.u8(14 + 6) != Detail::protocolTcp) { return std::nullopt; }
            source      = 14 + 8;
            destination = 14 + 24;
            addressSize = 16;
            tcp         = 14 + 40;
            end         = tcp + bytes.u16(14 + 4);
        } else {
            return std::nullopt;
        }
        if(end > bytes.size() || tcp + 20 > end) { return std::nullopt; }
        std::size_t const header = static_cast<std::size_t>(bytes.u8(tcp + 12) >> 4) * 4;
        if(header < 20 || tcp + header > end) { return std::nullopt; }

        Segment           segment{};
        std::size_t const ours   = sent ? source : destination;
        std::size_t const theirs = sent ? destination : source;
        for(std::size_t i = 0; i < addressSize; ++i) {
            segment.key[i]      = bytes.u8(ours + i);
            segment.key[16 + i] = bytes.u8(theirs + i);
        }
        std::size_t const ourPort   = tcp + (sent ? 0U : 2U);
        std::size_t const theirPort = tcp + (sent ? 2U : 0U);
        segment.key[32]             = bytes.u8(ourPort);
        segment.key[33]             = bytes.u8(ourPort + 1);
        segment.key[34]             = bytes.u8(theirPort);
        segment.key[35]             = bytes.u8(theirPort + 1);

        std::uint8_t const flags = bytes.u8(tcp + 13);
        segment.seq = (static_cast<std::uint32_t>(bytes.u16(tcp + 4)) << 16) | bytes.u16(tcp + 6);
        segment.length = end - tcp - header;
        segment.ackNumber
          = (static_cast<std::uint32_t>(bytes.u16(tcp + 8)) << 16) | bytes.u16(tcp + 10);
        segment.syn = (flags & 0x02) != 0;
        segment.rst = (flags & 0x04) != 0;
        segment.ack = (flags & 0x10) != 0;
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
            if(kind == 4) { segment.sackPermitted = true; }   // RFC 2018 section 2
            if(kind
               == 5) {   // RFC 2018 section 3: kind 5, then the left and right edge of each block
                segment.sackBlocks = true;
                for(std::size_t block = at + 2; block + 8 <= at + length && segment.blockCount < 4;
                    block += 8)
                {
                    segment.blocks[segment.blockCount++] = Range{
                      (static_cast<std::uint32_t>(bytes.u16(block)) << 16) | bytes.u16(block + 2),
                      (static_cast<std::uint32_t>(bytes.u16(block + 4)) << 16)
                        | bytes.u16(block + 6)};
                }
            }
            if(kind == 8
               && length == 10) {   // RFC 7323 section 3.2: kind 8, length 10, TSval, TSecr
                segment.timestamps = true;
                segment.tsVal
                  = (static_cast<std::uint32_t>(bytes.u16(at + 2)) << 16) | bytes.u16(at + 4);
            } else if(kind == 8) {
                segment.timestamps = true;
            }
            at += length;
        }
        return segment;
    }

    std::map<Key, Connection> connections_{};
};

}   // namespace WireCheck

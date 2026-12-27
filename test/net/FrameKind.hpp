#pragma once
// What kind of frame a station put on the wire, for a bad wire that spoils only one kind (SimWire::select, net_bridge
// --a-to-b-only): the window update a receiver sends when its window opens, the acknowledgements of a direction, its
// data, its handshake - so that the precondition of a bug ("the update that reopened the window was lost") holds on
// every seed, and not on one seed in five.
//
//     syn,fin,rst,data,ack,dup-ack,window-update,tcp,other     (any of them, separated by commas)
//
// The kinds of a TCP segment (RFC 9293 section 3.1, read by FlowCheck::read), each frame of as many as fit:
//   syn, fin, rst    the flag set;
//   data             one octet of data or more;
//   ack              a pure acknowledgement: the ACK flag, no data, none of SYN, FIN and RST;
//   dup-ack          an `ack` with the acknowledgement number and the window of the segment its sender sent before
//                    on the same connection - RFC 5681 section 2's duplicate acknowledgement, (b) to (e), seen from
//                    the sender's side;
//   window-update    an `ack` with that acknowledgement number and ANOTHER window: what moves only the window's right
//                    edge (RFC 9293 section 3.10.7.4, the SND.WL1/SND.WL2 update) - the reopening of a shut one;
//   tcp              every TCP segment.
// `other` is every frame that is not a TCP segment FlowCheck can read (ARP, ICMP, UDP, a fragment). The window is the
// header's, unscaled: both segments are of one connection, so one shift applies to both.
//
// A classifier keeps the last acknowledgement and window of each connection it has seen frames of - one direction's
// sender, so one classifier per port of the wire. std only, and nothing of the stack.

#include "FlowCheck.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string_view>
#include <vector>

namespace NetSim {

enum class FrameKind : std::uint16_t {
    syn          = 1U << 0U,
    fin          = 1U << 1U,
    rst          = 1U << 2U,
    data         = 1U << 3U,
    ack          = 1U << 4U,
    dupAck       = 1U << 5U,
    windowUpdate = 1U << 6U,
    tcp          = 1U << 7U,
    other        = 1U << 8U,
};

// A set of kinds. Empty: none (a frame is of none of them).
struct FrameKinds {
    std::uint16_t bits{0};

    [[nodiscard]] constexpr bool has(FrameKind kind) const {
        return (bits & static_cast<std::uint16_t>(kind)) != 0;
    }

    [[nodiscard]] constexpr bool meets(FrameKinds other) const { return (bits & other.bits) != 0; }

    constexpr void add(FrameKind kind) { bits |= static_cast<std::uint16_t>(kind); }

    [[nodiscard]] constexpr bool operator==(FrameKinds const&) const = default;
};

// "window-update,ack" -> those kinds; nothing for an empty text, an unknown word or an empty item.
[[nodiscard]] inline std::optional<FrameKinds> parseFrameKinds(std::string_view text) {
    struct Word {
        std::string_view name;
        FrameKind        kind;
    };

    static constexpr std::array<Word, 9> words{
      {{"syn", FrameKind::syn},
       {"fin", FrameKind::fin},
       {"rst", FrameKind::rst},
       {"data", FrameKind::data},
       {"ack", FrameKind::ack},
       {"dup-ack", FrameKind::dupAck},
       {"window-update", FrameKind::windowUpdate},
       {"tcp", FrameKind::tcp},
       {"other", FrameKind::other}}
    };
    if(text.empty()) { return std::nullopt; }
    FrameKinds kinds{};
    while(true) {
        auto const comma = text.find(',');
        auto const item  = text.substr(0, comma);
        auto const known
          = std::ranges::find_if(words, [&](Word const& word) { return word.name == item; });
        if(known == words.end()) { return std::nullopt; }
        kinds.add(known->kind);
        if(comma == std::string_view::npos) { return kinds; }
        text = text.substr(comma + 1);
    }
}

class FrameClassifier {
public:
    // The kinds of a frame one sender put on the wire; remembers its acknowledgement and window for the next.
    [[nodiscard]] FrameKinds of(std::span<std::byte const> frame) {
        FrameKinds kinds{};
        auto const segment = WireCheck::FlowCheck::read(frame);
        if(!segment) {
            kinds.add(FrameKind::other);
            return kinds;
        }
        kinds.add(FrameKind::tcp);
        if(segment->syn) { kinds.add(FrameKind::syn); }
        if(segment->fin) { kinds.add(FrameKind::fin); }
        if(segment->rst) { kinds.add(FrameKind::rst); }
        if(segment->length != 0) { kinds.add(FrameKind::data); }
        Last&      last   = lastOf(*segment);
        bool const before = last.seen && segment->ackFlag && last.ackFlag;
        if(segment->ackFlag && segment->length == 0 && !segment->syn && !segment->fin
           && !segment->rst)
        {
            kinds.add(FrameKind::ack);
            if(before && last.ack == segment->ack) {
                kinds.add(last.window == segment->window ? FrameKind::dupAck
                                                         : FrameKind::windowUpdate);
            }
        }
        last.seen    = true;
        last.ackFlag = segment->ackFlag;
        last.ack     = segment->ack;
        last.window  = segment->window;
        return kinds;
    }

private:
    struct Last {
        std::array<std::uint8_t, 16> source{};
        std::array<std::uint8_t, 16> destination{};
        std::uint16_t                sourcePort{};
        std::uint16_t                destinationPort{};
        bool                         v6{false};
        bool                         seen{false};
        bool                         ackFlag{false};
        std::uint32_t                ack{};
        std::uint16_t                window{};
    };

    // Connections the classifier remembers: the oldest gives way to a new one past this.
    static constexpr std::size_t remembered = 64;

    [[nodiscard]] Last& lastOf(WireCheck::FlowCheck::Segment const& segment) {
        auto const same = [&](Last const& last) {
            return last.v6 == segment.v6 && last.sourcePort == segment.sourcePort
                && last.destinationPort == segment.destinationPort && last.source == segment.source
                && last.destination == segment.destination;
        };
        if(auto const found = std::ranges::find_if(connections_, same); found != connections_.end())
        {
            return *found;
        }
        if(connections_.size() == remembered) { connections_.erase(connections_.begin()); }
        return connections_.emplace_back(Last{.source          = segment.source,
                                              .destination     = segment.destination,
                                              .sourcePort      = segment.sourcePort,
                                              .destinationPort = segment.destinationPort,
                                              .v6              = segment.v6});
    }

    std::vector<Last> connections_{};
};

}   // namespace NetSim

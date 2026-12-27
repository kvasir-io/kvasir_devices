#pragma once

// What a station's stack makes, followed from the stack to the wire.
//
// Between the two lies the driver's staging ring (TxStagingRing): a frame waits there while more of the peer's segments
// are read. On the wire, one made before a segment came looks like the answer to that segment, and an answer behind it
// like one too many. So FlowCheck is shown what a station sends as the stack makes it, not as it leaves
// (StationFlow.hpp): it judges by what the station knew, and needs no excuse for the wait.
//
// What it no longer sees then is a driver that loses a frame it took, or keeps it. That is MadeFrames' part. It asks no
// clock: the ring is a queue, and a frame that leaves before one that was made earlier says that the earlier one never
// will. An acknowledgement may take the place of an older one of its connection (TxStagingRing::supersede), nothing
// else may.
//
// std only, like FlowCheck.

#include "FlowCheck.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <iterator>
#include <optional>
#include <span>
#include <string_view>
#include <utility>
#include <vector>

namespace WireCheck {

class MadeFrames {
public:
    static constexpr std::string_view lost
      = "a frame the driver took from the stack never reached the wire, and nobody counted it";
    static constexpr std::string_view kept
      = "a frame the driver took from the stack stays in its staging ring, and the link refuses "
        "nothing";
    static constexpr std::string_view unmade = "a frame on the wire that the stack did not make so";

    // `passes`: what a pass writes at the most empties a full ring in so many.
    explicit MadeFrames(std::size_t passes) : passes_{passes} {}

    // The stack made a frame and the driver took it.
    void made(std::span<std::byte const> bytes) {
        frames_.push_back({
          .bytes = {bytes.begin(), bytes.end()},
          .plain = plainAck(bytes)
        });
        most_ = std::max(most_, frames_.size());
    }

    // The ring holds `count` frames, asked before the next is made and before one leaves. One fewer than were made and
    // did not leave: the newest acknowledgement took the place of the older one of its connection (never the front's,
    // which a driver may have begun with).
    void holds(std::size_t count) {
        if(frames_.size() != count + 1) { return; }
        auto const& newest = frames_.back().plain;
        for(std::size_t i = frames_.size() - 1; i-- > 1;) {
            auto const& older = frames_[i].plain;
            if(newest && older && standsFor(*newest, *older)) {
                frames_[i] = std::move(frames_.back());
                frames_.pop_back();
                return;
            }
        }
    }

    // A frame left for the wire: the oldest, or those before it never will.
    [[nodiscard]] std::optional<std::string_view> left(std::span<std::byte const> bytes) {
        auto const found = std::ranges::find_if(frames_, [&](Frame const& frame) {
            return std::ranges::equal(frame.bytes, bytes);
        });
        if(found == frames_.end()) { return unmade; }
        bool const next = found == frames_.begin();
        frames_.erase(frames_.begin(), std::next(found));
        passDropped();
        return next ? std::nullopt : std::optional{lost};
    }

    // The frames in the ring were dropped, and the driver counted them.
    void dropped() { frames_.clear(); }

    // Those `which` names were, and counted (TxStagingRing::drop): each keeps its place until the ones before it left.
    template<typename Which>
    void dropped(Which&& which) {
        for(auto& frame : frames_) {
            if(!frame.bytes.empty() && which(std::span<std::byte const>{frame.bytes})) {
                frame = Frame{};
            }
        }
        passDropped();
    }

    // A pass is over. `empty`: the driver's ring is; `held`: it could not write all it may in a pass, the link took no
    // more.
    [[nodiscard]] std::optional<std::string_view> passed(bool empty,
                                                         bool held) {
        if(empty) {
            if(frames_.empty()) { return std::nullopt; }
            frames_.clear();
            return lost;
        }
        if(held || frames_.empty()) { return std::nullopt; }
        for(auto& frame : frames_) { ++frame.passes; }
        // The pass it was made in may have written already.
        if(frames_.front().passes <= passes_ + 1) { return std::nullopt; }
        for(auto& frame : frames_) { frame.passes = 0; }
        return kept;
    }

    // The most that waited at once.
    [[nodiscard]] std::size_t most() const { return most_; }

private:
    using Segment = FlowCheck::Segment;

    void passDropped() {
        while(!frames_.empty() && frames_.front().bytes.empty()) { frames_.pop_front(); }
    }

    struct Frame {
        std::vector<std::byte> bytes{};
        std::optional<Segment>
                    plain{};   // an acknowledgement and nothing else: no octet, no SACK block
        std::size_t passes{0};
    };

    [[nodiscard]] static std::optional<Segment> plainAck(std::span<std::byte const> bytes) {
        auto segment = FlowCheck::read(bytes);
        if(!segment || !segment->ackFlag || segment->rst || segment->span() != 0
           || segment->blockCount != 0)
        {
            return std::nullopt;
        }
        return segment;
    }

    // Whether the peer learns from `newer` all that `older` said.
    [[nodiscard]] static bool standsFor(Segment const& newer,
                                        Segment const& older) {
        return newer.keyFor(true) == older.keyFor(true)
            && static_cast<std::int32_t>(newer.ack - older.ack) >= 0
            && static_cast<std::int32_t>(newer.seq - older.seq) >= 0;
    }

    std::size_t       passes_;
    std::size_t       most_{0};
    std::deque<Frame> frames_{};
};

}   // namespace WireCheck

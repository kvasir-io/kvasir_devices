#pragma once

// FlowCheck and MadeFrames on a station's link driver (FdLink, drivers/Linux/FdLink.hpp): the one is shown what the
// stack sends as it makes it, the other that it leaves (why: MadeFrames.hpp).

#include "FlowCheck.hpp"
#include "MadeFrames.hpp"
#include "kvasir/Net/Host.hpp"

#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <span>
#include <string_view>
#include <utility>
#include <vector>

namespace WireCheck {

// It stands between the stack and the driver's staging ring from its constructor on, which has to run before the driver
// is attached. The driver's observer hands every frame on the wire to onWire().
template<typename Eth>
class StationFlow {
public:
    using Time = FlowCheck::Time;
    using Now  = Time (*)();
    // A rule that was broken, and by which frame (empty: by none, when a pass was over).
    using Found = std::function<void(std::string_view rule, std::span<std::byte const> frame)>;

    StationFlow(Eth&              eth,
                FlowCheck::Bounds bounds,
                Now               now,
                Found             found)
      : flows{[&] {
          bounds.asMade      = true;
          bounds.takesAtEdge = true;
          return bounds;
      }()}
      , eth_{eth}
      , now_{now}
      , found_{std::move(found)}
      , stage_{eth.stack.host.packetSink} {
        eth.stack.host.packetSink = Sink::template bind<&StationFlow::made>(*this);
    }

    StationFlow(StationFlow const&)            = delete;
    StationFlow& operator=(StationFlow const&) = delete;

    FlowCheck flows;

    void onWire(std::span<std::byte const> bytes,
                bool                       sent) {
        if(!sent) {
            say(flows.broken(bytes, false, now_()), bytes);
            return;
        }
        follow();
        say(frames_.left(bytes), bytes);
    }

    // After a pass of the station's. `turn`: its driver was polled in it and could write; behind a device whose bus is
    // busy it cannot in each.
    void passed(bool turn = true) {
        follow();
        std::uint32_t const refused = eth_.health().txRefused;
        bool const          held    = std::exchange(refused_, refused) != refused || !turn;
        say(frames_.passed(eth_.txStage.empty(), held), {});
    }

    // The most that waited in the ring at once.
    [[nodiscard]] std::size_t most() const { return frames_.most(); }

private:
    using Traits = typename Eth::Traits;
    using Sink   = Kvasir::Net::PacketSink<Traits>;

    bool made(Kvasir::Net::Packet<Traits>&& packet) {
        follow();
        auto const bytes = packet.data();
        frame_.assign(bytes.begin(), bytes.end());
        std::uint32_t const injected = eth_.health().injectedDrops;
        if(!stage_(std::move(packet))) { return false; }
        // A fault injected: dropped as if the wire ate it, and counted.
        if(eth_.health().injectedDrops == injected) { frames_.made(frame_); }
        say(flows.broken(frame_, true, now_()), frame_);
        return true;
    }

    // What became of the ring since: the driver dropped it as the link went down (Health::stageLost), the stack what
    // left from an address taken from it (NetCounters::stagedSourceGone; this driver begins with no frame), or put
    // an acknowledgement in the place of an older one.
    void follow() {
        std::uint32_t const lost = eth_.health().stageLost;
        if(std::exchange(lost_, lost) != lost) { frames_.dropped(); }
        auto const&         host = eth_.stack.host;
        std::uint32_t const gone = host.stats.stagedSourceGone;
        if(std::exchange(gone_, gone) != gone) {
            frames_.dropped(
              [&](std::span<std::byte const> frame) { return host.sourceGone(frame); });
        }
        frames_.holds(eth_.txStage.size());
    }

    void say(std::optional<std::string_view> rule,
             std::span<std::byte const>      frame) {
        if(rule) { found_(*rule, frame); }
    }

    static constexpr std::size_t batch  = static_cast<std::size_t>(Eth::transmitBatchFrames);
    static constexpr std::size_t passes = (Traits::txStagingFrames + batch - 1) / batch;

    Eth&                   eth_;
    Now                    now_;
    Found                  found_;
    Sink                   stage_;   // the driver's own
    MadeFrames             frames_{passes};
    std::vector<std::byte> frame_{};
    std::uint32_t          refused_{0};
    std::uint32_t          lost_{0};
    std::uint32_t          gone_{0};
};

}   // namespace WireCheck

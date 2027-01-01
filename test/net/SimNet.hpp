#pragma once
// SimNet: several nodes of this stack on one wire, in one process, on one clock that moves only when it is told to.
//
//   Wire      (SimWire.hpp) a hub. Each port is one end of a socket pair that keeps frame boundaries - or of a pair
//             of queues in memory that behaves the same (MemoryFrames.hpp); the other end is what a station's
//             link driver reads and writes. What a port sends goes through that port's
//             Impairment (Impairment.hpp) and then to every other port.
//   Station   a Node on the real Linux link driver (FdLink) - the code a board runs, from the driver's staging ring
//             up - with every frame it sends judged by WireCheck as it leaves, by OptionCheck against what the
//             connection's handshake agreed on, by FlowCheck, as the stack makes it, against the windows,
//             acknowledgements and answers of the flow so far, by MadeFrames that it leaves at all, and once
//             watchNeighbors() is called by NeighborCheck against how long a hardware address an ARP packet named
//             may be used.
//   run()     the loop: every station's pass, the wire's pass, one millisecond of the clock.
//
// Nothing here reads the real clock or draws a number the seed does not decide, and one thread does everything in an
// order the program fixes: the same seed is the same run, frame for frame, on every machine. A run that fails is
// repeated with its seed, and written out as a capture (Wire::capture) for Wireshark.
//
// What two of our own stacks prove by talking to each other: that a transfer ends, that it ends with the right
// bytes or a reported failure, that nothing is left held, that every frame is accounted for, and that both address
// families behave alike. What they cannot prove is the form of a frame - two ends that share a mistake agree on it.
// That is WireCheck's part here, and the Linux kernel's and Wireshark's in the live checks.

#include "FlowCheck.hpp"
#include "HostEnvironment.hpp"
#include "NeighborCheck.hpp"
#include "OptionCheck.hpp"
#include "SimWire.hpp"
#include "StationFlow.hpp"
#include "TestKey.hpp"
#include "WireCheck.hpp"
#include "kvasir/Net/Node.hpp"
#include "kvasir/Net/drivers/Linux/FdLink.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

namespace NetSim {

// The link driver's traits for a station: FdLink as it is, reading and writing what the wire's ports are made of.
template<typename Io_>
struct StationTraits : Kvasir::Linux::DefaultTraits {
    using Io = Io_;
    // Frames a poll reads at most: the link's own bound, or the Io's where a device's budget is to end the pass.
    static constexpr int receiveBatchFrames = [] {
        if constexpr(requires { Io::receiveBatchFrames; }) {
            return Io::receiveBatchFrames;
        } else {
            return Kvasir::Linux::DefaultTraits::receiveBatchFrames;
        }
    }();
};

// A station of the simulation: a Node on FdLink with the manual clock - the milliseconds of every test, or a finer
// one where the bottleneck takes several frames in one (test_sim_shared_ring). `LinkIo`: what its link reads and
// writes through, the wire's Io or one in front of it (DeviceIo: a device's bus, DeviceTime.hpp).
template<typename Config,
         typename Io     = SocketIo,
         typename Clock_ = NetFuzz::FuzzClock,
         typename LinkIo = Io>
class Station {
public:
    using Clock = Clock_;
    using Eth   = Kvasir::Linux::FdLink<Clock, Config, StationTraits<LinkIo>>;
    using Node  = Kvasir::Net::Node<Eth>;

    // `mac` replaces Config::mac: several stations of one configuration need a hardware address each.
    Station(Wire<Clock,
                 Io>&                              wire,
            std::uint64_t                          key,
            std::optional<Kvasir::Net::MacAddress> mac = std::nullopt)
      : node{{.hostname = Config::hostname},
             NetFuzz::testKey(key)}
      , port{wire.addPort()} {
        eth().observer = decltype(eth().observer)::template bind<&Station::frame>(*this);
        eth().attach(wire.stationEnd(port), mac);
        // As if its test had ended already: the simulations are about what comes after it.
        eth().host.v6LinkLocal = Kvasir::Net::linkLocalFromMac(eth().host.mac);
    }

    Station(Station const&)            = delete;
    Station& operator=(Station const&) = delete;

    Node        node;
    std::size_t port;

    [[nodiscard]] Eth& eth() { return node.eth(); }

    [[nodiscard]] auto& stack() { return node.eth().stack; }

    [[nodiscard]] auto const& stats() { return node.eth().host.stats; }

    // The rule the first frame WireCheck refused had broken; nothing while every frame sent was one a host may send.
    [[nodiscard]] std::optional<std::string> const& wireFinding() const { return finding_; }

    // RFC 2018 section 8, as this stack promises it (TcpOutOfOrder.hpp, OooBlock::told): data a SACK block reported
    // stays until rcvNxt has passed it - given up, the peer finds it missing only at its retransmission timer. What
    // counts as reported: every range a SACK option of a segment the station sent carried, taken as the frame left
    // (frame()), and every block the stack marks as reported (its own marks, also of an acknowledgement that did not
    // leave), taken after each pass. Asked after every pass, of every range reported since its connection began: all
    // of it that rcvNxt has not passed is still parked, in blocks of its connection that cover it - a block given up
    // in the very pass that reported it, or trimmed shorter, is a finding - or its connection has ended. (Where the
    // acknowledgement may stop is OptionCheck's part, on the wire.)
    void checkReported() {
        if(finding_) { return; }
        auto const& table  = stack().tcp.outOfOrder();
        auto const  blocks = table.blocks();
        if(table.holdsAny()
           != std::ranges::any_of(blocks, [](auto const& block) { return block.owner != nullptr; }))
        {
            finding_ = "the count of parked blocks is not the table's";
            return;
        }
        for(auto const& block : blocks) {
            if(block.owner != nullptr && block.told) {
                noteReported(*block.owner, block.seq, block.seq + block.len);
            }
        }
        std::erase_if(reported_, [](Reported const& range) {
            auto const& connection = *range.owner;
            return connection.state == Kvasir::Net::TcpState::closed || connection.iss != range.iss
                || Kvasir::Net::seqLeq(range.end, connection.rcvNxt);
        });
        for(auto const& range : reported_) {
            if(!stillParked(blocks, range)) {
                finding_ = "reported data given up before rcvNxt passed it (RFC 2018 section 8)";
                return;
            }
        }
    }

    // An answer FlowCheck holds the station to and that it has not sent by now: asked after every pass, so that one
    // owed by a station that fell silent is seen without a frame after it. What the station dropped in the pass for
    // want of room - no packet, no chunk, no place in its out-of-order table - it owes no answer for
    // (FlowCheck::excuse): the frames do not show that, its counters do.
    void checkFlows() {
        if(finding_) { return; }
        auto const& stats   = stack().host.stats;
        auto const  dropped = std::uint64_t{stats.packetPoolExhausted} + stats.tcpRxNoChunk
                            + stats.tcpRxShortAccept + stats.tcpOutOfOrderDropped
                            + stats.tcpOutOfOrderEvicted;
        if(dropped != dropped_) {
            flow_.flows.excuse();
            dropped_ = dropped;
        }
        // An answer among the frames that waited for the peer's hardware address went with them (FlowCheck::gaveUp).
        auto const unresolved
          = std::uint64_t{stats.neighborResolutionFailed} + stats.neighborParkedDropped;
        if(unresolved != unresolved_) {
            flow_.flows.gaveUp();
            unresolved_ = unresolved;
        }
        flow_.flows.checkpoint();
        if(auto const rule = flow_.flows.overdue(flowTime())) { finding_ = std::string{*rule}; }
        flow_.passed(std::is_same_v<LinkIo, Io>);
    }

    // Whether FlowCheck judged anything the station sent (FlowCheck::judged).
    [[nodiscard]] bool flowsJudged() const { return flow_.flows.judged() != 0; }

    // The station no longer holds `address`: FlowCheck::forget.
    void forgetFlowsOf(Kvasir::Net::IpAddr const& address) {
        std::array<std::uint8_t, 16> octets{};
        std::ranges::transform(address.bytes, octets.begin(), [](std::byte b) {
            return std::to_integer<std::uint8_t>(b);
        });
        flow_.flows.forget(octets);
    }

    // From now on, every frame the station sends to a hardware address an ARP packet it received named - not one of
    // `stations` - is judged by NeighborCheck, against the bounds of the station's own traits; a frame past them is
    // the wire finding. On a wire that corrupts frames: ARP has no checksum, and a flipped sender address is learned.
    // `demandDetection`: judged by the bounds of unreachability detection even where the traits switch it off - what
    // shows the difference it makes.
    void watchNeighbors(std::span<Kvasir::Net::MacAddress const> stations,
                        bool                                     demandDetection = false) {
        using Traits = typename Eth::Traits;
        neighbors_.emplace(WireCheck::NeighborCheck::Bounds{
          .detection         = Traits::neighborReachability || demandDetection,
          .reachableTime     = Traits::neighborReachableTime,
          .delayFirstProbe   = Traits::neighborDelayFirstProbe,
          .maxUnicastSolicit = Traits::neighborMaxProbes,
          .retransTimer      = Traits::arpRequestRetry,
          .lifetime          = Traits::arpEntryTtl});
        for(auto const& station : stations) { neighbors_->station(wireMac(station)); }
    }

    // Told of every frame the link hands the station's stack, just before the stack reads it: what a check that
    // judges a segment by the station's state at that moment needs (ProbeCrossings, RtoAudit.hpp: RCV.WUP). The
    // wire's delivery is earlier - the station may acknowledge in between.
    using Received = std::function<void(std::span<std::byte const> frame)>;

    void onReceived(Received observer) { received_ = std::move(observer); }

    // "One frame in, one outcome": every frame the stack was given moved exactly one of its outcome counters.
    [[nodiscard]] bool accounted() { return stats().outcomeSum() == stats().framesReceived; }

    // Take the link away and say what is still held then - packets not back in the pool, connections not closed,
    // handshakes still waiting. Empty: nothing, as it has to be. The station is of no use afterwards.
    [[nodiscard]] std::string held() {
        (void)eth().detach();
        auto const now = Clock::now();
        stack().serviceFast(now);
        stack().serviceSlow(now);
        std::size_t open = 0;
        for(auto const& connection : stack().tcp.conns) {
            if(connection.state != Kvasir::Net::TcpState::closed) { ++open; }
        }
        std::size_t waiting = 0;
        for(auto const& half : stack().tcp.backlog.entries) {
            if(half.active) { ++waiting; }
        }
        using Pool                  = Kvasir::Net::PacketPool<typename Eth::Traits>;
        std::size_t const available = stack().pool.available();
        if(open == 0 && waiting == 0 && available == Pool::totalSlots) { return {}; }
        return std::to_string(available) + " of " + std::to_string(Pool::totalSlots)
             + " packets are back in the pool, " + std::to_string(open) + " connections are open, "
             + std::to_string(waiting) + " handshakes wait";
    }

private:
    void frame(std::span<std::byte const> bytes,
               Kvasir::Linux::Direction   direction) {
        bool const sent = direction == Kvasir::Linux::Direction::out;
        if(!sent && received_) { received_(bytes); }
        // The options a segment may carry were settled by the two SYNs: that check sees both directions.
        if(auto const rule = options_.broken(bytes, sent); rule && !finding_) {
            finding_ = std::string{*rule};
        }
        // And the windows, the acknowledgements and their timing: that one, too, but it saw what is sent as the stack
        // made it.
        flow_.onWire(bytes, sent);
        if(neighbors_ && !finding_) {
            auto const now
              = std::chrono::floor<std::chrono::milliseconds>(Clock::now().time_since_epoch());
            if(!sent) {
                neighbors_->received(bytes, now);
            } else if(auto rule = neighbors_->sent(bytes, now)) {
                finding_ = std::move(rule);
            }
        }
        if(!sent || finding_) { return; }
        noteSent(bytes);
        if(auto const rule = WireCheck::broken(bytes, wireMac(eth().host.mac))) {
            finding_ = std::string{*rule};
        }
    }

    [[nodiscard]] static WireCheck::FlowCheck::Time flowTime() {
        return std::chrono::duration_cast<WireCheck::FlowCheck::Time>(
          Clock::now().time_since_epoch());
    }

    [[nodiscard]] static WireCheck::Mac wireMac(Kvasir::Net::MacAddress const& mac) {
        WireCheck::Mac octets{};
        for(std::size_t i = 0; i < octets.size(); ++i) {
            octets[i] = std::to_integer<std::uint8_t>(mac.octets[i]);
        }
        return octets;
    }

    // A range reported: whose (the connection, and which of its lives: our ISS), and where, [seq, end).
    using Connection =
      typename std::remove_cvref_t<decltype(std::declval<Node&>().eth().stack.tcp)>::Conn;

    struct Reported {
        Connection const* owner;
        Kvasir::Net::Seq  iss;
        Kvasir::Net::Seq  seq;
        Kvasir::Net::Seq  end;
    };

    // Kept with the range of the same connection it overlaps or touches, as one: a range reported again, or grown.
    void noteReported(Connection const& owner,
                      Kvasir::Net::Seq  seq,
                      Kvasir::Net::Seq  end) {
        if(!Kvasir::Net::seqLt(seq, end)) { return; }
        for(auto& range : reported_) {
            if(range.owner == &owner && range.iss == owner.iss
               && Kvasir::Net::seqLeq(range.seq, end) && Kvasir::Net::seqLeq(seq, range.end))
            {
                if(Kvasir::Net::seqLt(seq, range.seq)) { range.seq = seq; }
                if(Kvasir::Net::seqGt(end, range.end)) { range.end = end; }
                return;
            }
        }
        reported_.push_back({&owner, owner.iss, seq, end});
    }

    // The ranges a segment the station sends reports in its SACK option (RFC 2018 section 3), as it leaves: of the
    // connection its addresses and ports name.
    void noteSent(std::span<std::byte const> bytes) {
        auto const segment = WireCheck::OptionCheck::sentSegment(bytes);
        if(!segment || segment->blockCount == 0) { return; }
        auto const& key = segment->key;
        bool const v6 = bytes[12] == std::byte{0x86} && bytes[13] == std::byte{0xdd};   // EtherType
        Kvasir::Net::IpAddr theirs{};
        theirs.family = v6 ? Kvasir::Net::IpFamily::v6 : Kvasir::Net::IpFamily::v4;
        for(std::size_t i = 0; i < (v6 ? 16U : 4U); ++i) {
            theirs.bytes[i] = std::byte{key[16 + i]};
        }
        auto const portAt = [&](std::size_t at) {
            return static_cast<std::uint16_t>((key[at] << 8) | key[at + 1]);
        };
        for(auto const& connection : stack().tcp.conns) {
            if(connection.state == Kvasir::Net::TcpState::closed
               || connection.localPort != portAt(32) || connection.remotePort != portAt(34)
               || !(connection.remoteIp == theirs))
            {
                continue;
            }
            for(std::size_t i = 0; i < segment->blockCount; ++i) {
                noteReported(connection,
                             Kvasir::Net::Seq{segment->blocks[i].left},
                             Kvasir::Net::Seq{segment->blocks[i].right});
            }
            return;
        }
    }

    // Whether all of `range` that rcvNxt has not passed lies in blocks of its connection still parked.
    template<typename Blocks>
    [[nodiscard]] static bool stillParked(Blocks const&   blocks,
                                          Reported const& range) {
        auto const&      connection = *range.owner;
        Kvasir::Net::Seq at
          = Kvasir::Net::seqGt(range.seq, connection.rcvNxt) ? range.seq : connection.rcvNxt;
        while(Kvasir::Net::seqLt(at, range.end)) {
            auto const covering = std::ranges::find_if(blocks, [&](auto const& block) {
                return block.owner == range.owner && Kvasir::Net::seqLeq(block.seq, at)
                    && Kvasir::Net::seqGt(block.seq + block.len, at);
            });
            if(covering == blocks.end()) { return false; }
            at = covering->seq + covering->len;
        }
        return true;
    }

    std::optional<std::string> finding_{};
    Received                   received_{};
    WireCheck::OptionCheck     options_{};
    // An acknowledgement owed at once within half the station's delay for one that may wait (Traits::tcpDelayedAck):
    // one the delay held is late. Where the connections share the link's ring, data that fills part of a hole keeps
    // the turn's rules (Tcp::processIncomingData): the delay and a pass or two.
    static constexpr std::chrono::microseconds atOnce
      = Eth::Traits::tcpLinkRxBytes != 0
        ? std::chrono::microseconds{Eth::Traits::tcpDelayedAck} + std::chrono::milliseconds{10}
        : std::chrono::microseconds{Eth::Traits::tcpDelayedAck} / 2;
    WireCheck::StationFlow<Eth> flow_{
      node.eth(),
      WireCheck::FlowCheck::Bounds{.immediateAck   = atOnce,
                                   .limitedAnswers = Eth::Traits::tcpOutOfWindowAckInterval},
      &Station::flowTime,
      [this](std::string_view rule, std::span<std::byte const>) {
          if(!finding_) { finding_ = std::string{rule}; }
                                   }
    };
    std::uint64_t                           dropped_{0};
    std::uint64_t                           unresolved_{0};
    std::optional<WireCheck::NeighborCheck> neighbors_{};
    std::vector<Reported>                   reported_{};
};

// The simulation's loop: `pass()` - every station's own pass, in the order the caller wrote them - then the
// wire's, then the clock; until `done()` says so (true) or `limit` of simulated time has gone by (false).
// A station is polled `turns` times a pass: the link driver takes a bounded batch of frames a turn, and the wire
// is to be the bottleneck where a test says so, not the driver's batch.
//
// The clock moves a millisecond a pass - or, with a `stride` longer than that, in longer steps while nothing
// happens: a pass in which no frame was taken from a station or handed to one, with none under way, leaves only
// timers to wait for, and every such pass in a row doubles the step, up to `stride`. The first frame makes it a
// millisecond again. A timer then fires up to a stride late, as on a device whose loop was held up, and a run
// that is mostly waiting - a linger of ten seconds, a retransmission timeout - is some hundred passes instead of
// ten thousand. That is for a fuzzer (fuzz_sim); a test that asks about time keeps the millisecond.
template<typename Io,
         typename Pass,
         typename Done>
[[nodiscard]] bool run(Wire<NetFuzz::FuzzClock,
                            Io>&                 wire,
                       std::chrono::milliseconds limit,
                       Pass&&                    pass,
                       Done&&                    done,
                       unsigned                  turns  = 4,
                       std::chrono::milliseconds stride = std::chrono::milliseconds{1}) {
    using Clock                   = NetFuzz::FuzzClock;
    auto const                end = Clock::now() + limit;
    std::chrono::milliseconds step{1};
    for(;;) {
        auto const before = wire.moved();
        for(unsigned turn = 0; turn < turns; ++turn) { pass(); }
        wire.pass(Clock::now());
        if(done()) { return true; }
        if(Clock::now() >= end) { return false; }
        bool const idle = wire.moved() == before && wire.quiet();
        step            = idle ? std::min(stride, step * 2) : std::chrono::milliseconds{1};
        // Never past the limit: the last step is what is left of it.
        Clock::advance(std::min<std::chrono::milliseconds>(step, end - Clock::now()));
    }
}

}   // namespace NetSim

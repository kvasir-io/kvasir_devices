#pragma once
// LinkSilence<Clock, Traits> - "transmitting without receiving": the stack's own check that frames still come IN.
//
// It is there for the failure no driver bound sees: the chip, the PHY and the bus all answer, the link reads up,
// frames go out - and nothing comes back (a receive path that died behind a link that still reads up, an
// association the access point dropped without a word). Every driver watchdog is satisfied by that state.
//
// NetStack::serviceSlow looks every few milliseconds while the driver runs. What it reads are two flags the hot
// paths set, one store each per frame: a frame handed up (NetStack::onFrame, noteReceived) and a frame handed to the
// driver (HostContext::sentSinceLook).
//
// What counts, and why a quiet but healthy link does not trip it:
//   * received: ANY frame the driver hands up - a broadcast, a frame for another station, a malformed one. Each
//     proves the receive path works, whoever sent it.
//   * sent: any frame, our own periodic ones included (DAD and RS, ARP, mDNS, DHCP, the multicast re-reports):
//     on an idle network they are exactly what goes out while nothing comes in. The window counts from the first
//     frame out that nothing answered.
//   * silence is no verdict by itself: once frames have gone out for `window` (Traits::linkSilence) with nothing
//     in, the stack ASKS - an ARP request and a Neighbor Solicitation for the neighbour it heard from last
//     (NeighborCache::probeLastHeard), RFC 4861's MAX_MULTICAST_SOLICIT times (Traits::ndpRetries, 3),
//     RetransTimer apart (Traits::ndpRetry, 1 s; RFC 4861 section 10). A neighbour that is there answers, and the
//     answer is a received frame: an idle but healthy link pays one ARP request and one NS per window.
//   * armed only once a frame has arrived on this link (since the last link loss): a link nobody ever spoke on
//     proves nothing by staying silent. With no neighbour learned there is nobody to ask, and the window starts
//     over instead of ending in a verdict.
// Probes that all go unanswered are the verdict: counted (link_silent_restarts), and the driver restarts its chip
// through its own restart path (NetStack::silentLinkRestart, which every driver asks after serviceSlow). Each
// verdict without a frame in between doubles the next window, up to 8 x: a link that stays deaf is retried for
// ever, more and more rarely. Where it is no fault - the one neighbour we talked to has left and nobody else on the
// link says anything - the restart is harmless: nothing on the link answers anything, so no conversation is lost,
// and after the doubling it is one restart in 8 windows (four minutes at the default 30 s).
//
// Not watched where silence is the normal state: an access point with no station left (the radio driver switches
// the watch off for that role, NetStack::watchSilence).
//
// RFC 4861 section 7.3 does the same per neighbour (Neighbor Unreachability Detection: REACHABLE_TIME, then
// probes); this does it for the link as a whole, because the question here is not "is that host there" but "does
// anything at all still reach us". After a verdict `silenced()` stays true until a frame arrives: Node's
// Tick::live, the stack's liveness for a Health check, is false meanwhile.

#include "kvasir/Net/NetTraits.hpp"

#include <array>
#include <chrono>
#include <cstdint>

namespace Kvasir::Net {

// What one look (LinkSilence::look) asks of the stack.
enum class SilenceStep : std::uint8_t {
    none,      // nothing
    probe,     // ask the neighbour heard from last (an ARP request, a Neighbor Solicitation)
    restart,   // the probes went unanswered: the driver restarts its chip
};

template<ClockLike Clock, NetTraitsLike Traits>
class LinkSilence {
public:
    using time_point = typename Clock::time_point;

    // Traits::linkSilence of zero compiles the watch out: no flag is set on any frame, look() is never called.
    static constexpr bool enabled = Traits::linkSilence.count() != 0;
    // RFC 4861 section 10: MAX_MULTICAST_SOLICIT transmissions, RetransTimer apart (the probes are an ARP request
    // and a multicast NS, as a resolution is).
    static constexpr std::uint8_t probeCount    = Traits::ndpRetries;
    static constexpr auto         probeInterval = Traits::ndpRetry;
    // The window doubles per verdict without a frame in between, to 2^maxBackoff x.
    static constexpr std::uint8_t maxBackoff = 3;

    static_assert(!enabled || probeCount > 0,
                  "LinkSilence: Traits::ndpRetries of 0 leaves nobody asked");

    // A frame was handed up. One store; NetStack::onFrame.
    [[gnu::always_inline]] void noteReceived() { received_ = true; }

    // One look, `sent` saying whether a frame went out since the last one.
    [[nodiscard]] SilenceStep look(time_point now,
                                   bool       sent) {
        if(received_) {
            // Something reached us: the receive path works, whatever came before.
            received_  = false;
            heard_     = true;
            silenced_  = false;
            sending_   = false;
            probesOut_ = 0;
            backoff_   = 0;
            return SilenceStep::none;
        }
        if(!watching_ || !heard_) { return SilenceStep::none; }
        if(!sending_) {
            // The first frame out with nothing heard since starts the window.
            if(sent) {
                sending_ = true;
                since_   = now;
            }
            return SilenceStep::none;
        }
        if(now - since_ < window()) { return SilenceStep::none; }
        if(probesOut_ != 0 && now < nextProbe_) { return SilenceStep::none; }
        if(probesOut_ < probeCount) {
            ++probesOut_;
            nextProbe_ = now + probeInterval;
            return SilenceStep::probe;
        }
        // Every probe out, the last one's answer time over, nothing in.
        silenced_  = true;
        sending_   = false;
        probesOut_ = 0;
        if(backoff_ < maxBackoff) { ++backoff_; }
        return SilenceStep::restart;
    }

    // The probe step found no neighbour to ask: no verdict, the window starts over with the next frame out.
    void nobodyToAsk() {
        sending_   = false;
        probesOut_ = 0;
    }

    // The link was lost: what was heard belongs to the old one.
    void reset() {
        received_  = false;
        heard_     = false;
        silenced_  = false;
        sending_   = false;
        probesOut_ = 0;
        backoff_   = 0;
    }

    // On by default; off where silence is the normal state (an access point with no station). Switched on again -
    // a station associated anew on the same network - the window goes on: a new association that is deaf too is
    // asked at once, and one that hears answers its first probe. Not started again there: the DHCP client's silence
    // (NetStack::dhcpSilence) makes the association anew after a window of its own, 30 s doubled to 8 x as this
    // one is, and comes before this one's three probes - a window started again at each association never ended
    // once both were at 8 x, and a link that stayed deaf was not restarted again (test_cyw43_association).
    void watch(bool on) {
        watching_ = on;
        if(!on) {
            silenced_  = false;
            sending_   = false;
            probesOut_ = 0;
        }
    }

    // A verdict stands and nothing has arrived since.
    [[nodiscard]] bool silenced() const { return silenced_; }

    // The window now: Traits::linkSilence, doubled per verdict without a frame in between.
    // A table, not a shift: `linkSilence << backoff_` is a 64-bit shift, a library call on the Cortex-M0+.
    [[nodiscard]] std::chrono::milliseconds window() const {
        static constexpr std::array<std::chrono::milliseconds, maxBackoff + 1> windows{
          Traits::linkSilence,
          Traits::linkSilence * 2,
          Traits::linkSilence * 4,
          Traits::linkSilence * 8};
        static_assert(maxBackoff == 3, "LinkSilence: one row of the table per doubling");
        return windows[backoff_];
    }

private:
    time_point   since_{};       // the first frame out that nothing answered
    time_point   nextProbe_{};   // the next probe, or the end of the last one's answer time
    std::uint8_t probesOut_{0};
    std::uint8_t backoff_{0};
    bool         received_{false};
    bool         heard_{false};   // a frame since the link came up
    bool         sending_{false};
    bool         silenced_{false};
    bool         watching_{true};
};

}   // namespace Kvasir::Net

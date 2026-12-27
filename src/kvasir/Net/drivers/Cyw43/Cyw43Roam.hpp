#pragma once
// A station that roams: what the chip's events about it mean, and when the network is told.
//
// The firmware roams BY ITSELF. It watches its access point and the others of the same network, picks another
// one when that looks better, and reassociates - no command from the host starts it and no link-down is reported:
// to the driver the link was up all along. It says so in events (their numbers and words from the manufacturer's
// host driver, Infineon wifi-host-driver whd_events_int.h):
//
//     32  ROAM_PREP   "before attempting to roam"
//      9  REASSOC     "802.11 REASSOC request", with a status: 0 is success
//    125  BSSID       "to report change in BSSID while roaming"
//     46  PSK_SUP     the key exchange with the new access point (status 6: keyed), on a secured network
//
// Seen in that order on a mesh of five access points, a dozen times an hour, between them the association
// elements (87, 88) and JOIN (1), which carry nothing needed here.
//
// What a roam leaves undone is everybody else's knowledge of where the station is. The bridges and access points
// of the network forward frames for it to where they last HEARD it, and that is the old access point until a frame
// of the station's own has gone out through the new one: a station that roams while it has nothing to say is
// unreachable until it speaks (seen: 10 to 24 s, ended by its own next frame). So the roam is a moment to speak -
// NetStack::attachmentChanged - and the tracker below says when that moment is:
//
//   - on a secured network after the key exchange, because what is sent before the keys are in is lost; when
//     the exchange reports nothing for `keyWait`, then: a failed one has its own event and ends in a rejoin;
//   - on an open network when the reassociation succeeded;
//   - and once more `announceInterval` later (RFC 5227: ANNOUNCE_NUM 2, ANNOUNCE_INTERVAL 2 seconds - the first
//     announcement of a station that has just changed its access point is the one most likely to be lost).
//
// An attempt that fails (a reassociation with a status other than 0), or that reports nothing at all for
// `attemptWait`, is counted and changes nothing: either the chip is still with its old access point, or the link
// is lost and the events for that (LINK, DEAUTH, DISASSOC) take the driver's rejoin path, which begins with
// reset() here.
//
// Nothing here touches the chip or the stack: events in, "now" out. The driver holds one and does what it says.

#include "kvasir/Net/drivers/Cyw43/Cyw43Ll.hpp"

#include <array>
#include <chrono>
#include <cstdint>

namespace Kvasir::CYW43 {

template<typename Clock>
class RoamTracker {
public:
    using time_point = typename Clock::time_point;
    using Address    = std::array<std::uint8_t, 6>;

    // What an event was to the roam.
    enum class Step : std::uint8_t {
        nothing,        // not a roam's event, or one that changes nothing
        began,          // the chip is about to try
        reassociated,   // it is with another access point now (the announcement follows, see service())
        failed,         // the attempt ended without one
    };

    // What is due now.
    enum class Due : std::uint8_t {
        nothing,
        changed,   // a roam is complete: NetStack::attachmentChanged
        repeat,    // its announcement once more: NetStack::announcePresence
        gaveUp,    // an attempt that reported nothing: count it
    };

    static constexpr int                       announcements = 2;
    static constexpr std::chrono::milliseconds announceInterval{2000};
    // The key exchange after a reassociation. A join's own takes tens of milliseconds on this chip; a second is
    // "it will not report".
    static constexpr std::chrono::milliseconds keyWait{1000};
    static constexpr std::chrono::milliseconds attemptWait{10000};

    // An event of the RUNNING station (a join's own REASSOC or BSSID is not a roam: the driver sends none here
    // before it runs). `secured`: the network has a key exchange.
    Step onEvent(EventMsg const& event,
                 bool            secured) {
        switch(event.type) {
        case Event::roamPrep:
            state_   = State::attempting;
            waiting_ = Waiting::unset;
            return Step::began;
        case Event::reassoc:
            if(event.status != 0) { return abandon(); }
            return arrive(event, secured);
        case Event::bssid:
            // Some firmware says only this. With a reassociation before it, it changes nothing but the address.
            if(event.status != 0) { return Step::nothing; }
            if(state_ == State::attempting) { return arrive(event, secured); }
            accessPoint_ = event.address;
            return Step::nothing;
        default: return Step::nothing;
        }
    }

    // The supplicant reports the keys in. Also what a join's own key exchange says: nothing while no roam waits.
    void onKeyed() {
        if(state_ == State::keying) { complete(); }
    }

    // Once a pass of the running station.
    Due service(time_point now) {
        if(waiting_ == Waiting::unset) {
            waitUntil_ = now + (state_ == State::keying ? keyWait : attemptWait);
            waiting_   = Waiting::set;
        }
        if(state_ == State::keying && now >= waitUntil_) { complete(); }
        if(state_ == State::attempting && now >= waitUntil_) {
            state_   = State::idle;
            waiting_ = Waiting::none;
            return Due::gaveUp;
        }
        if(completed_) {
            completed_   = false;
            repeatsLeft_ = announcements - 1;
            repeatAt_    = now + announceInterval;
            return Due::changed;
        }
        if(repeatsLeft_ > 0 && now >= repeatAt_) {
            --repeatsLeft_;
            repeatAt_ = now + announceInterval;
            return Due::repeat;
        }
        return Due::nothing;
    }

    // The link was lost or is being joined anew: whatever a roam had begun is over, and so are its announcements
    // (the join announces by itself).
    void reset() { *this = RoamTracker{}; }

    [[nodiscard]] bool roaming() const { return state_ != State::idle; }

    // The address the last reassociation (or BSSID event) carried: the access point the station is with.
    [[nodiscard]] Address const& accessPoint() const { return accessPoint_; }

private:
    enum class State : std::uint8_t { idle, attempting, keying };
    enum class Waiting : std::uint8_t { none, unset, set };

    Step arrive(EventMsg const& event,
                bool            secured) {
        accessPoint_ = event.address;
        if(secured) {
            state_   = State::keying;
            waiting_ = Waiting::unset;
        } else {
            complete();
        }
        return Step::reassociated;
    }

    Step abandon() {
        state_   = State::idle;
        waiting_ = Waiting::none;
        return Step::failed;
    }

    void complete() {
        state_     = State::idle;
        waiting_   = Waiting::none;
        completed_ = true;
    }

    State      state_{State::idle};
    Waiting    waiting_{Waiting::none};
    bool       completed_{false};
    int        repeatsLeft_{0};
    time_point waitUntil_{};
    time_point repeatAt_{};
    Address    accessPoint_{};
};

}   // namespace Kvasir::CYW43

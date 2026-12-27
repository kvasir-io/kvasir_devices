// A station that roams (Cyw43Roam.hpp): the chip's events about it, read off the wire, and when the tracker says
// the network is to be told.
//
// The event numbers and the message's layout are the firmware's, taken from the manufacturer's host driver
// (Infineon wifi-host-driver, whd_events_int.h), not from the driver under test:
//   WLC_E_REASSOC = 9 "802.11 REASSOC request", WLC_E_ROAM_PREP = 32 "before attempting to roam", WLC_E_BSSID =
//   125 "to report change in BSSID while roaming", WLC_E_PSK_SUP = 46; WLC_E_STATUS_SUCCESS = 0, _FAIL = 1;
//   struct whd_event_msg: uint16 version, uint16 flags, uint32 event_type, uint32 status, uint32 reason, uint32
//   auth_type, uint32 datalen, a six-octet addr ("Station address (if applicable)"), char ifname[16], uint8
//   ifidx, uint8 bsscfgidx - the address at octet 24, big-endian numbers.
// The announcement's timing is RFC 5227's: ANNOUNCE_NUM 2, ANNOUNCE_INTERVAL 2 seconds.

#include "kvasir/Net/drivers/Cyw43/Cyw43Ll.hpp"
#include "kvasir/Net/drivers/Cyw43/Cyw43Roam.hpp"

#include <array>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <vector>

namespace {

using namespace std::chrono_literals;

int failures = 0;

void check(bool        ok,
           char const* what) {
    std::printf("  %-88s %s\n", what, ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

struct FakeClock {
    using duration   = std::chrono::microseconds;
    using rep        = duration::rep;
    using period     = duration::period;
    using time_point = std::chrono::time_point<FakeClock>;
};

// Never reached: the parser does not touch the bus.
struct FakeSpi {};

struct FakePin {};

using Ll      = Kvasir::CYW43::Ll<FakeClock, FakeSpi, FakePin, FakePin>;
using Tracker = Kvasir::CYW43::RoamTracker<FakeClock>;
using Step    = Tracker::Step;
using Due     = Tracker::Due;
using Event   = Kvasir::CYW43::Event;
using Address = std::array<std::uint8_t, 6>;

constexpr Address oldAp{0x02, 0x11, 0x22, 0x33, 0x44, 0x55};
constexpr Address newAp{0x02, 0x66, 0x77, 0x88, 0x99, 0xaa};

FakeClock::time_point at(std::chrono::milliseconds sinceStart) {
    return FakeClock::time_point{std::chrono::duration_cast<FakeClock::duration>(sinceStart)};
}

Kvasir::CYW43::EventMsg event(std::uint32_t number,
                              std::uint32_t status,
                              Address       address = newAp) {
    Kvasir::CYW43::EventMsg message{};
    message.type    = static_cast<Event>(number);
    message.status  = status;
    message.address = address;
    return message;
}

// ---- the wire ---------------------------------------------------------------------------------------------

void be32(std::vector<std::uint8_t>& b,
          std::size_t                at,
          std::uint32_t              v) {
    for(std::size_t i = 0; i < 4; ++i) {
        b[at + i] = static_cast<std::uint8_t>((v >> (8 * (3 - i))) & 0xffU);
    }
}

// An event as the chip sends it: the SDPCM header (size, its complement, sequence, channel 1, next length, header
// length 12), a BDC header of four octets, an Ethernet frame of the Broadcom ethertype 0x886c whose own header
// ends with the OUI 00:10:18 and a subtype (24 octets in all), then the message.
std::vector<std::uint8_t> eventFrame(std::uint32_t  number,
                                     std::uint32_t  status,
                                     std::uint32_t  reason,
                                     Address const& address) {
    constexpr std::size_t     sdpcm   = 12;
    constexpr std::size_t     bdc     = 4;
    constexpr std::size_t     wrapper = 24;
    constexpr std::size_t     message = 48;
    std::vector<std::uint8_t> b(sdpcm + bdc + wrapper + message);
    auto const                size    = static_cast<std::uint16_t>(b.size());
    auto const                inverse = static_cast<std::uint16_t>(0xffffU - size);
    b[0]                              = static_cast<std::uint8_t>(size & 0xffU);
    b[1]                              = static_cast<std::uint8_t>(size >> 8U);
    b[2]                              = static_cast<std::uint8_t>(inverse & 0xffU);
    b[3]                              = static_cast<std::uint8_t>(inverse >> 8U);
    b[5]                              = 1;       // the event channel
    b[7]                              = sdpcm;   // header length
    b[9]                              = 1;       // bus credit
    b[sdpcm]                          = 0x20;    // BDC version 2, no extra header words
    std::size_t const e               = sdpcm + bdc;
    b[e + 12]                         = 0x88;
    b[e + 13]                         = 0x6c;
    b[e + 19]                         = 0x00;
    b[e + 20]                         = 0x10;
    b[e + 21]                         = 0x18;
    std::size_t const m               = e + wrapper;
    be32(b, m + 4, number);
    be32(b, m + 8, status);
    be32(b, m + 12, reason);
    for(std::size_t i = 0; i < address.size(); ++i) { b[m + 24 + i] = address[i]; }
    b[m + 46] = 0;   // ifidx
    return b;
}

std::uint16_t sizeOf(std::vector<std::uint8_t> const& frame) {
    return static_cast<std::uint16_t>(frame.size());
}

void testTheEventsAreReadOffTheWire() {
    std::printf("the roam's events, as the chip sends them\n");
    Ll         ll{};
    auto       frame = eventFrame(9, 0, 0, newAp);
    auto const pkt   = ll.parseSdpcm(frame, sizeOf(frame));
    check(pkt.kind == Kvasir::CYW43::RxPacket::Kind::event, "an event frame is an event");
    check(pkt.event.type == Event::reassoc, "number 9 is the reassociation");
    check(pkt.event.status == 0 && pkt.event.reason == 0, "status and reason as sent");
    check(pkt.event.address == newAp, "the address is the message's `addr`, octets 24 to 29");

    auto       prep    = eventFrame(32, 0, 0, oldAp);
    auto const prepPkt = ll.parseSdpcm(prep, sizeOf(prep));
    check(prepPkt.event.type == Event::roamPrep, "number 32 is the roam being prepared");
    auto       changed    = eventFrame(125, 0, 0, newAp);
    auto const changedPkt = ll.parseSdpcm(changed, sizeOf(changed));
    check(changedPkt.event.type == Event::bssid && changedPkt.event.address == newAp,
          "number 125 is the changed BSSID, with its address");
    auto       failed    = eventFrame(9, 1, 0, newAp);
    auto const failedPkt = ll.parseSdpcm(failed, sizeOf(failed));
    check(failedPkt.event.status == 1, "a failed reassociation says so in its status");
}

// ---- the tracker ------------------------------------------------------------------------------------------

void testASecuredRoamAnnouncesAfterTheKeysAndOnceMore() {
    std::printf("a roam on a secured network\n");
    Tracker tracker;
    check(tracker.service(at(0ms)) == Due::nothing && !tracker.roaming(), "nothing before a roam");
    check(tracker.onEvent(event(32, 0, oldAp), true) == Step::began && tracker.roaming(),
          "ROAM_PREP: the attempt began");
    check(tracker.service(at(10ms)) == Due::nothing, "an attempt announces nothing");
    check(tracker.onEvent(event(9, 0), true) == Step::reassociated,
          "REASSOC, status 0: reassociated");
    check(tracker.accessPoint() == newAp, "with the access point the event names");
    check(tracker.service(at(20ms)) == Due::nothing, "nothing yet: the keys are not in");
    check(tracker.onEvent(event(125, 0), true) == Step::nothing, "BSSID after it changes nothing");
    check(tracker.service(at(30ms)) == Due::nothing, "still nothing");
    tracker.onKeyed();
    check(!tracker.roaming(), "keyed: the roam is over");
    check(tracker.service(at(40ms)) == Due::changed, "and now the attachment has changed");
    check(tracker.service(at(41ms)) == Due::nothing, "once");
    check(tracker.service(at(2039ms)) == Due::nothing, "nothing before two seconds are over");
    check(tracker.service(at(2040ms)) == Due::repeat,
          "two seconds later the announcement once more");
    check(tracker.service(at(4100ms)) == Due::nothing
            && tracker.service(at(60000ms)) == Due::nothing,
          "and never again: two announcements");
}

void testAnOpenNetworkAnnouncesAtOnce() {
    std::printf("a roam on an open network\n");
    Tracker tracker;
    (void)tracker.onEvent(event(32, 0, oldAp), false);
    check(tracker.onEvent(event(9, 0), false) == Step::reassociated && !tracker.roaming(),
          "no key exchange to wait for");
    check(tracker.service(at(5ms)) == Due::changed, "the attachment has changed at once");
    check(tracker.service(at(2005ms)) == Due::repeat, "and is announced once more");
}

void testKeysThatReportNothingDoNotHoldTheAnnouncement() {
    std::printf("a key exchange that reports nothing\n");
    Tracker tracker;
    (void)tracker.onEvent(event(32, 0, oldAp), true);
    (void)tracker.onEvent(event(9, 0), true);
    check(tracker.service(at(100ms)) == Due::nothing, "the wait begins at the first pass after it");
    check(tracker.service(at(1099ms)) == Due::nothing, "nothing for a second");
    check(tracker.service(at(1100ms)) == Due::changed,
          "then the announcement, keys reported or not");
}

void testAFailedReassociationAnnouncesNothing() {
    std::printf("a roam that fails\n");
    Tracker tracker;
    (void)tracker.onEvent(event(32, 0, oldAp), true);
    check(tracker.onEvent(event(9, 1), true) == Step::failed && !tracker.roaming(),
          "REASSOC with a status other than 0: the attempt failed");
    tracker.onKeyed();
    check(tracker.service(at(10ms)) == Due::nothing && tracker.service(at(20000ms)) == Due::nothing,
          "nothing is announced, then or later");
    check(tracker.accessPoint() == Address{}, "and no access point was taken from it");
}

void testAnAttemptThatReportsNothingIsGivenUp() {
    std::printf("an attempt without a result\n");
    Tracker tracker;
    (void)tracker.onEvent(event(32, 0, oldAp), true);
    check(tracker.service(at(0ms)) == Due::nothing && tracker.service(at(9999ms)) == Due::nothing,
          "ten seconds of patience");
    check(tracker.service(at(10000ms)) == Due::gaveUp && !tracker.roaming(),
          "then it is given up, once");
    check(tracker.service(at(10001ms)) == Due::nothing, "and nothing follows");
}

void testTheKeysOfAJoinAreNoRoam() {
    std::printf("what is no roam\n");
    Tracker tracker;
    tracker.onKeyed();
    check(tracker.service(at(0ms)) == Due::nothing,
          "a key exchange with no roam before it (the join's own)");
    check(tracker.onEvent(event(125, 0), true) == Step::nothing
            && tracker.service(at(1ms)) == Due::nothing,
          "a BSSID report with no attempt before it");
    check(tracker.accessPoint() == newAp, "... which still says where the station is");
    check(tracker.onEvent(event(16, 0), true) == Step::nothing, "any other event");
}

void testABssidReportAloneCompletesAnAttempt() {
    std::printf("firmware that reports only the new BSSID\n");
    Tracker tracker;
    (void)tracker.onEvent(event(32, 0, oldAp), false);
    check(tracker.onEvent(event(125, 0), false) == Step::reassociated,
          "ROAM_PREP, then BSSID: reassociated");
    check(tracker.service(at(1ms)) == Due::changed, "and announced");
    Tracker refused;
    (void)refused.onEvent(event(32, 0, oldAp), false);
    check(refused.onEvent(event(125, 1), false) == Step::nothing && refused.roaming(),
          "a BSSID report with a status other than 0 is none");
}

void testALostLinkEndsTheRoam() {
    std::printf("reset: the link was lost, or is joined anew\n");
    Tracker tracker;
    (void)tracker.onEvent(event(32, 0, oldAp), true);
    (void)tracker.onEvent(event(9, 0), true);
    tracker.reset();
    tracker.onKeyed();
    check(!tracker.roaming() && tracker.service(at(5000ms)) == Due::nothing,
          "a roam that waited for its keys announces nothing after a reset");
    Tracker announcing;
    (void)announcing.onEvent(event(9, 0), false);
    (void)announcing.service(at(0ms));
    announcing.reset();
    check(announcing.service(at(2000ms)) == Due::nothing, "nor is a pending repeat sent");
}

void testASecondRoamBeginsItsOwnAnnouncements() {
    std::printf("a second roam before the first one's repeat\n");
    Tracker tracker;
    (void)tracker.onEvent(event(9, 0), false);
    check(tracker.service(at(0ms)) == Due::changed, "the first");
    (void)tracker.onEvent(event(32, 0), false);
    (void)tracker.onEvent(event(9, 0, oldAp), false);
    check(tracker.service(at(1000ms)) == Due::changed, "the second, a second later");
    check(tracker.service(at(2000ms)) == Due::nothing, "the first one's repeat is not sent");
    check(tracker.service(at(3000ms)) == Due::repeat, "the second one's is, two seconds after it");
    check(tracker.service(at(9000ms)) == Due::nothing, "and that is all");
}

}   // namespace

int main() {
    testTheEventsAreReadOffTheWire();
    testASecuredRoamAnnouncesAfterTheKeysAndOnceMore();
    testAnOpenNetworkAnnouncesAtOnce();
    testKeysThatReportNothingDoNotHoldTheAnnouncement();
    testAFailedReassociationAnnouncesNothing();
    testAnAttemptThatReportsNothingIsGivenUp();
    testTheKeysOfAJoinAreNoRoam();
    testABssidReportAloneCompletesAnAttempt();
    testALostLinkEndsTheRoam();
    testASecondRoamBeginsItsOwnAnnouncements();
    if(failures != 0) {
        std::printf("FAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("all checks passed\n");
    return 0;
}

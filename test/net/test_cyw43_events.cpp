// What Cyw43Raw makes of the chip's events about an association: the three steps of a join, why one failed, when the
// link is lost and when the join is to be made again.
//
// The events reach the handler directly here (Cyw43RawTestAccess, the driver's one friend), one at a time, in a state
// the test chooses. What is tested is the handler's rules; the path of an event through the bus and what the state
// machine then does is test_cyw43_association's.
//
// The numbers are the firmware's, taken from the manufacturer's host driver (Infineon wifi-host-driver,
// whd_events_int.h / whd_events.h), not from the driver under test:
//   WLC_E_SET_SSID = 0, WLC_E_AUTH = 3, WLC_E_DEAUTH_IND = 6, WLC_E_DISASSOC = 11, WLC_E_DISASSOC_IND = 12,
//   WLC_E_LINK = 16, WLC_E_PSK_SUP = 46, WLC_E_ICV_ERROR = 49 ("WEP ICV error occurred"), WLC_E_ESCAN_RESULT = 69;
//   WLC_E_STATUS_SUCCESS = 0, _FAIL = 1, _TIMEOUT = 2, _NO_NETWORKS = 3, _ABORT = 4, _NO_ACK = 5, _UNSOLICITED = 6;
//   the supplicant's states WLC_SUP_KEYED = 6, WLC_SUP_KEYXCHANGE_WAIT_M1 = 4, _WAIT_M3 = 8, _WAIT_G1 = 10 and its
//   reason WLC_E_SUP_WPA_PSK_TMO = 15 ("WPA PSK 4-way handshake timeout"), each without the offset that header adds
//   for its own callers.
// That a link event's flag bit 0 says "up" is the reading of the reference driver for this chip (georgerobotics
// cyw43-driver, cyw43_ctrl.c: `ev->flags & 1`); the manufacturer's header names the field and lists no bits.
//
//   * a frame that failed its integrity check ends nothing: no loss, no rejoin, counted and said;
//   * a link that goes down, a deauthentication, a disassociation: the link is lost, counted once per loss;
//   * a link that comes up while a join is being made clears a loss recorded before it - and only then;
//   * the three steps of a join each set their flag; an authentication that did not complete is no failure, one
//     that was refused is bad credentials; a key exchange that timed out asks for the join again, counted;
//   * a network that is not there and a join that failed otherwise are told apart;
//   * the end of a scan: the driver has scanned, also after 65,536 of them.
#include "LogCapture.hpp"
// LogCapture first: it replaces the log macros the driver's header is about to use.
#include "Cyw43Harness.hpp"
#include "TestKey.hpp"
#include "kvasir/Net/NetStack.hpp"
#include "kvasir/Net/drivers/Cyw43/Cyw43Raw.hpp"

#include <array>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <string>
#include <string_view>

// The driver's friend: its event handler, and the state the handler reads and writes.
struct Cyw43RawTestAccess {
    template<typename D>
    static void event(D&                             driver,
                      Kvasir::CYW43::EventMsg const& message) {
        driver.onEvent(message);
    }

    template<typename D>
    static void joining(D& driver) {
        driver.s = D::State::joinWait;
    }

    template<typename D>
    static void running(D& driver) {
        driver.s = D::State::run;
    }

    template<typename D>
    static bool isRunning(D& driver) {
        return driver.s == D::State::run;
    }

    // Every state of the access point, and every one in which the end of an association is that of a network left:
    // after disconnect(), and in a join up to its own link-up.
    template<typename D>
    static constexpr std::array accessPoint{D::State::apCfg,
                                            D::State::apPmk,
                                            D::State::apStart,
                                            D::State::apRun};
    template<typename D>
    static constexpr std::array leaving{D::State::idle,
                                        D::State::joinCfg,
                                        D::State::pmkDelay,
                                        D::State::joinSsid,
                                        D::State::joinWait};

    template<typename D>
    static void enter(D&                driver,
                      typename D::State state) {
        driver.s = state;
    }

    // One pass of the station's states: where a recorded loss is acted on.
    template<typename D>
    static void pass(D& driver) {
        driver.pollStation(Cyw43Test::Clock::now());
    }

    template<typename D>
    static bool& linkLost(D& driver) {
        return driver.linkLost;
    }

    template<typename D>
    static bool& rejoin(D& driver) {
        return driver.pendRejoin;
    }

    template<typename D>
    static std::uint8_t& steps(D& driver) {
        return driver.joinFlags;
    }

    template<typename D>
    static auto& error(D& driver) {
        return driver.joinError;
    }

    // A sweep the chip is making: what startScan() leaves behind once the chip took the request.
    template<typename D>
    static void scanning(D& driver) {
        driver.scanning_ = true;
    }

    template<typename D>
    static constexpr std::uint8_t authenticated = D::joinAuth;
    template<typename D>
    static constexpr std::uint8_t linked = D::joinLink;
    template<typename D>
    static constexpr std::uint8_t keyed = D::joinKeyed;
};

namespace {

int failures = 0;
int checks   = 0;

void check(bool               ok,
           std::string const& what) {
    ++checks;
    if(!ok) {
        std::printf("    [FAIL] %s\n", what.c_str());
        ++failures;
    }
}

void checkEqual(long               got,
                long               want,
                std::string const& what) {
    ++checks;
    if(got != want) {
        std::printf("    [FAIL] %s (got %ld, want %ld)\n", what.c_str(), got, want);
        ++failures;
    }
}

using namespace Kvasir::Net;
namespace C  = Kvasir::CYW43;
using Access = Cyw43RawTestAccess;

struct Sizing : Kvasir::Net::BaseNetTraits {
    static constexpr Kvasir::Net::TcpSizing     tcp{.connections = 2,
                                                    .listeners   = 1,
                                                    .rxBytes     = 2048,
                                                    .txBytes     = 2048,
                                                    .oooBlocks   = 4};
    static constexpr Kvasir::Net::PacketSizing  packets{.count = 16, .largeSlots = 1};
    static constexpr Kvasir::Net::UdpSizing     udp{.sockets = 4, .rxDatagrams = 4};
    static constexpr Kvasir::Net::ServiceSizing services{.txStagingFrames = 4};
};

struct Config {
    using Traits = Kvasir::Net::ResolvedTraits<Sizing>;

    static constexpr Kvasir::Net::MacAddress mac = "de:ad:be:ef:00:05"_mac;

    static constexpr std::string_view hostname = "cyw43-events";

    static constexpr Kvasir::Net::StaticIpConfig ipConfig{"192.0.2.68"_ip,
                                                          "192.0.2.1"_gateway,
                                                          "255.255.255.0"_subnet_mask};
};

using Driver = Cyw43Raw<Cyw43Test::Clock,
                        Cyw43Test::Spi,
                        Cyw43Test::ChipSelect,
                        Cyw43Test::Power,
                        Cyw43Test::HostWake,
                        Config>;

// The firmware's numbers (header comment).
constexpr std::uint32_t setSsid     = 0;
constexpr std::uint32_t auth        = 3;
constexpr std::uint32_t deauthInd   = 6;
constexpr std::uint32_t disassoc    = 11;
constexpr std::uint32_t disassocInd = 12;
constexpr std::uint32_t link        = 16;
constexpr std::uint32_t pskSup      = 46;
constexpr std::uint32_t icvError    = 49;
constexpr std::uint32_t escanResult = 69;

constexpr std::uint32_t success     = 0;
constexpr std::uint32_t failed      = 1;
constexpr std::uint32_t timedOut    = 2;
constexpr std::uint32_t noNetworks  = 3;
constexpr std::uint32_t aborted     = 4;
constexpr std::uint32_t noAck       = 5;
constexpr std::uint32_t unsolicited = 6;

constexpr std::uint32_t supKeyed       = 6;
constexpr std::uint32_t supWaitM1      = 4;
constexpr std::uint32_t supWaitM3      = 8;
constexpr std::uint32_t supWaitG1      = 10;
constexpr std::uint32_t supPskTimeout  = 15;
constexpr std::uint16_t linkUp         = 0x0001;
constexpr std::uint16_t linkDown       = 0x0000;
constexpr std::uint32_t reasonLeaving  = 8;   // IEEE 802.11 reason code 8: the station is leaving
constexpr std::uint32_t reasonInactive = 4;   // ... 4: disassociated for inactivity
constexpr std::uint32_t reasonKeysTimedOut = 15;   // ... 15: the 4-way handshake timed out

C::EventMsg message(std::uint32_t type,
                    std::uint32_t status = success,
                    std::uint32_t reason = 0,
                    std::uint16_t flags  = 0) {
    C::EventMsg out{};
    out.type   = static_cast<C::Event>(type);
    out.status = status;
    out.reason = reason;
    out.flags  = flags;
    return out;
}

struct Fixture {
    std::unique_ptr<Driver> driver{std::make_unique<Driver>(NetFuzz::testKey())};

    Fixture() {
        Cyw43Test::Clock::reset();
        Cyw43Test::Chip::clear();
        Cyw43Test::Spi::clear();
        LogCapture::lines.clear();
        // What the case before said and did not ask for: this one counts its own lines.
        for(auto const* said : {"cyw43: link down",
                                "cyw43: deauth/disassoc",
                                "cyw43: the access point's link went down"})
        {
            (void)UcLogShim::taken(said);
        }
    }

    void event(std::uint32_t type,
               std::uint32_t status = success,
               std::uint32_t reason = 0,
               std::uint16_t flags  = 0) {
        Access::event(*driver, message(type, status, reason, flags));
    }

    [[nodiscard]] bool lost() { return Access::linkLost(*driver); }

    [[nodiscard]] bool rejoin() { return Access::rejoin(*driver); }

    [[nodiscard]] long steps() { return Access::steps(*driver); }

    [[nodiscard]] bool noError() { return Access::error(*driver) == Driver::JoinError::none; }
};

constexpr long authenticated = Access::authenticated<Driver>;
constexpr long linked        = Access::linked<Driver>;
constexpr long keyed         = Access::keyed<Driver>;

// ---------------------------------------------------------------------------
// a frame that failed its integrity check
// ---------------------------------------------------------------------------

void testAFrameThatFailedItsIntegrityCheckEndsNothing() {
    Fixture f;
    Access::running(*f.driver);
    Access::steps(*f.driver) = static_cast<std::uint8_t>(authenticated | linked | keyed);
    f.event(icvError, success, 0);
    check(!f.lost(), "the link is not lost");
    check(!f.rejoin(), "no join is asked for");
    checkEqual(f.steps(), authenticated | linked | keyed, "the association's steps stand");
    check(f.noError(), "and it is no join error");
    checkEqual(f.driver->health().integrityErrors, 1, "it is counted");
    checkEqual(f.driver->health().linkLosses, 0, "and not as a lost link");
    // LogCapture's warning macro hands the line to the shim's verdict as well as recording it.
    checkEqual(static_cast<long>(UcLogShim::taken("cyw43: a frame failed its integrity check")),
               1,
               "the warning reached the host tests' verdict on warnings");
    check(LogCapture::last("cyw43: a frame failed its integrity check")
            .contains("the association stands"),
          "and said: the line names the event and what follows from it");
    f.event(icvError, failed, 7);
    checkEqual(f.driver->health().integrityErrors,
               2,
               "every one of them is counted, whatever its status");
    check(!f.lost() && !f.rejoin(), "and none ends anything");
}

void testAFrameThatFailedItsIntegrityCheckDuringAJoinLeavesTheJoinAlone() {
    Fixture f;
    Access::joining(*f.driver);
    f.event(auth);
    f.event(icvError);
    checkEqual(f.steps(), authenticated, "the join is where it was");
    check(!f.rejoin() && !f.lost() && f.noError(), "nothing is started over");
}

// ---------------------------------------------------------------------------
// the link is lost
// ---------------------------------------------------------------------------

void testALinkThatGoesDownIsLostOnce() {
    Fixture f;
    Access::running(*f.driver);
    Access::steps(*f.driver) = static_cast<std::uint8_t>(authenticated | linked | keyed);
    f.event(link, success, 0, linkDown);
    check(f.lost(), "the link is lost");
    checkEqual(f.steps(), authenticated | keyed, "the link step is taken back, the others stand");
    check(UcLogShim::taken("cyw43: link down") == 1, "and said, as an error");
    checkEqual(f.driver->health().linkLosses,
               1,
               "counted as it is read: `run` may be left another way before it acts on it");
    f.event(link, success, 0, linkDown);
    f.event(deauthInd, success, reasonLeaving);
    check(!f.rejoin(),
          "the loss is acted on by the link service, not as a rejoin of a join under way");
    Access::pass(*f.driver);
    checkEqual(f.driver->health().linkLosses,
               1,
               "one loss, and the pass that acts on it adds none");
    check(!Access::isRunning(*f.driver), "which joins again");
    // The chip's own link-down, a moment behind the deauthentication.
    f.event(link, success, 0, linkDown);
    Access::pass(*f.driver);
    checkEqual(f.driver->health().linkLosses,
               1,
               "what follows about the same loss is not counted again");
}

void testADeauthenticationOrADisassociationIsALostLink() {
    for(auto const type : {deauthInd, disassoc, disassocInd}) {
        Fixture    f;
        auto const what = " (event " + std::to_string(type) + ")";
        Access::running(*f.driver);
        f.event(type, success, reasonInactive);
        check(f.lost(), "the link is lost" + what);
        check(UcLogShim::taken("cyw43: deauth/disassoc") == 1, "said as an error" + what);
        check(LogCapture::last("cyw43: deauth/disassoc").contains(std::to_string(type)),
              "with the event's number" + what);
        checkEqual(f.driver->health().linkLosses, 1, "counted" + what);
        Access::pass(*f.driver);
        check(!Access::isRunning(*f.driver) && f.driver->health().linkLosses == 1,
              "and the station joins again, with that one loss" + what);
    }
}

// ---------------------------------------------------------------------------
// an end that is no loss
// ---------------------------------------------------------------------------

// To an access point the same three events say that a client has gone.
void testAClientThatLeavesTheAccessPointIsNoLostLink() {
    for(auto const state : Access::accessPoint<Driver>) {
        for(auto const type : {deauthInd, disassoc, disassocInd}) {
            Fixture    f;
            auto const what = " (state " + std::to_string(static_cast<int>(state)) + ", event "
                            + std::to_string(type) + ")";
            Access::enter(*f.driver, state);
            f.event(type, success, reasonLeaving);
            check(!f.lost() && !f.rejoin(), "nothing is lost and no join asked for" + what);
            checkEqual(f.driver->health().linkLosses, 0, "nothing counted" + what);
            checkEqual(static_cast<long>(UcLogShim::taken("cyw43: deauth/disassoc")),
                       0,
                       "no error said" + what);
            check(LogCapture::last("cyw43: a client left the access point")
                    .contains(std::to_string(type)),
                  "but that a client left" + what);
            LogCapture::lines.clear();
            f.event(type, success, reasonLeaving);
            check(!f.lost() && f.driver->health().linkLosses == 0
                    && UcLogShim::taken("cyw43: deauth/disassoc") == 0
                    && !LogCapture::last("cyw43: a client left the access point").empty(),
                  "the second one that leaves is handled as the first" + what);
        }
    }
}

// The access point's own link: said, and nothing a station would have to join again for.
void testAnAccessPointsLinkThatGoesDownIsNoLostStation() {
    for(auto const state : Access::accessPoint<Driver>) {
        Fixture    f;
        auto const what = " (state " + std::to_string(static_cast<int>(state)) + ")";
        Access::enter(*f.driver, state);
        f.event(link, success, 0, linkDown);
        check(!f.lost() && !f.rejoin(), "nothing is lost and no join asked for" + what);
        checkEqual(f.driver->health().linkLosses, 0, "nothing counted" + what);
        checkEqual(static_cast<long>(UcLogShim::taken("cyw43: the access point's link went down")),
                   1,
                   "but said" + what);
        checkEqual(static_cast<long>(UcLogShim::taken("cyw43: link down")),
                   0,
                   "not as a station's" + what);
    }
}

// A network left on purpose: disconnect(), or connect() to another one, whose join the report comes in.
void testANetworkLeftOnPurposeIsNoLostLink() {
    for(auto const state : Access::leaving<Driver>) {
        Fixture    f;
        auto const what = " (state " + std::to_string(static_cast<int>(state)) + ")";
        Access::enter(*f.driver, state);
        f.event(disassoc, success, reasonLeaving);
        f.event(link, success, 0, linkDown);
        check(f.lost(), "the end is recorded, for the join to clear" + what);
        checkEqual(static_cast<long>(UcLogShim::taken("cyw43: deauth/disassoc")
                                     + UcLogShim::taken("cyw43: link down")),
                   0,
                   "no error said" + what);
        check(!LogCapture::last("cyw43: off the network left").empty()
                && !LogCapture::last("cyw43: link down on the network left").empty(),
              "both reports in the log" + what);
        checkEqual(f.driver->health().linkLosses, 0, "nothing counted" + what);
    }
    Fixture f;
    Access::joining(*f.driver);
    f.event(disassoc, success, reasonLeaving);
    f.event(link, success, 0, linkDown);
    f.event(auth);
    f.event(link, success, 0, linkUp);
    f.event(pskSup, supKeyed);
    Access::running(*f.driver);
    Access::steps(*f.driver) = static_cast<std::uint8_t>(authenticated | linked | keyed);
    check(!f.lost(), "the join it was left for has nothing to act on");
    checkEqual(f.driver->health().linkLosses, 0, "and counts nothing");
}

// The access point refuses the keys (a wrong passphrase): it ends an association that never was a link.
void testAnAssociationEndedBeforeItsKeysIsNoLostLink() {
    Fixture f;
    Access::joining(*f.driver);
    f.event(auth);
    f.event(link, success, 0, linkUp);
    f.event(deauthInd, success, reasonKeysTimedOut);
    f.event(link, success, 0, linkDown);
    check(f.lost(), "the end stands: it is this join's own");
    checkEqual(static_cast<long>(UcLogShim::taken("cyw43: deauth/disassoc")
                                 + UcLogShim::taken("cyw43: link down")),
               2,
               "and is said as an error");
    checkEqual(f.driver->health().linkLosses, 0, "but no link was there to lose");
}

// A join asked for by the driver itself (no DHCP reply, keys that timed out) is no loss of the link.
void testAJoinAskedForIsNoLostLink() {
    Fixture f;
    Access::running(*f.driver);
    Access::rejoin(*f.driver) = true;
    Access::pass(*f.driver);
    check(!Access::isRunning(*f.driver) && !f.rejoin(), "the station joins again");
    checkEqual(f.driver->health().linkLosses, 0, "and has lost nothing");
}

void testALinkEventThatReportsAFailureChangesNothing() {
    Fixture f;
    Access::running(*f.driver);
    Access::steps(*f.driver) = static_cast<std::uint8_t>(authenticated | linked | keyed);
    f.event(link, failed, 0, linkDown);
    check(!f.lost(), "no loss");
    checkEqual(f.steps(), authenticated | linked | keyed, "and no step taken back");
    Access::joining(*f.driver);
    Access::steps(*f.driver) = 0;
    f.event(link, failed, 0, linkUp);
    checkEqual(f.steps(), 0, "nor a step made");
}

// ---------------------------------------------------------------------------
// a loss recorded before a join
// ---------------------------------------------------------------------------

// The chip ends the old association when it is given the network to join, and reports that after the join has
// begun. The new association's own link-up clears that report: left standing, it ended the new association in the
// pass that completed it.
void testALinkThatComesUpDuringAJoinClearsALossRecordedBeforeIt() {
    Fixture f;
    Access::joining(*f.driver);
    f.event(disassoc, success, reasonLeaving);   // the old association, reported late
    f.event(link, success, 0, linkDown);
    check(f.lost(), "the old association's end is recorded");
    f.event(auth);
    f.event(link, success, 0, linkUp);
    check(!f.lost(), "the new association's link clears it");
    checkEqual(f.steps(), authenticated | linked, "and is a step of the join");
    f.event(pskSup, supKeyed);
    checkEqual(f.steps(), authenticated | linked | keyed, "which then completes");
    check(!f.lost() && !f.rejoin() && f.noError(), "with nothing left over to end it");
}

// Only a join's link-up does that. A link event that says "up" while the station runs is no new association: a loss
// recorded then stands until the link service has acted on it.
void testALinkUpOutsideAJoinLeavesALossStanding() {
    Fixture f;
    Access::running(*f.driver);
    f.event(deauthInd, success, reasonInactive);
    check(f.lost(), "the link is lost");
    f.event(link, success, 0, linkUp);
    check(f.lost(), "and a link-up report does not take that back");
}

// A loss that comes AFTER the join's link-up is the new association's own, and stands.
void testALossAfterTheJoinsLinkUpStands() {
    Fixture f;
    Access::joining(*f.driver);
    f.event(link, success, 0, linkUp);
    f.event(deauthInd, success, reasonInactive);
    check(f.lost(), "the link is lost");
}

// ---------------------------------------------------------------------------
// the steps of a join, and why one fails
// ---------------------------------------------------------------------------

void testEveryStepOfAJoinSetsItsFlag() {
    Fixture f;
    Access::joining(*f.driver);
    f.event(auth);
    checkEqual(f.steps(), authenticated, "authenticated");
    f.event(link, success, 0, linkUp);
    checkEqual(f.steps(), authenticated | linked, "linked");
    f.event(pskSup, supKeyed);
    checkEqual(f.steps(), authenticated | linked | keyed, "keyed");
    check(f.noError() && !f.rejoin() && !f.lost(), "and nothing else");
}

void testAnAuthenticationThatDidNotCompleteIsNoFailure() {
    for(auto const status : {timedOut, aborted, noAck, unsolicited}) {
        Fixture    f;
        auto const what = " (status " + std::to_string(status) + ")";
        Access::joining(*f.driver);
        f.event(auth, status);
        check(f.noError(), "no join error: the chip tries again by itself" + what);
        check(!f.rejoin(), "and no rejoin" + what);
        checkEqual(f.steps(), 0, "nor a step" + what);
    }
}

// An abort is the chip's own doing: said as that, not as a refusal, nor as a time that ran out.
void testAnAbortedAuthenticationIsNamedAsOne() {
    Fixture f;
    Access::joining(*f.driver);
    f.event(auth, aborted);
    check(!LogCapture::last("cyw43: auth aborted by the chip").empty(), "named");
    check(LogCapture::last("cyw43: auth rejected").empty()
            && LogCapture::last("cyw43: auth did not complete").empty(),
          "and as nothing else");
}

void testAnAuthenticationThatWasRefusedIsBadCredentials() {
    Fixture f;
    Access::joining(*f.driver);
    f.event(auth, failed);
    check(Access::error(*f.driver) == Driver::JoinError::badauth,
          "the credentials are taken for wrong");
    checkEqual(f.steps(), 0, "and no step is made");
}

void testAKeyExchangeThatTimedOutAsksForTheJoinAgain() {
    for(auto const state : {supWaitM1, supWaitM3, supWaitG1}) {
        Fixture    f;
        auto const what = " (supplicant state " + std::to_string(state) + ")";
        Access::joining(*f.driver);
        f.event(pskSup, state, supPskTimeout);
        check(f.rejoin(), "the join is to be made again" + what);
        check(f.noError(), "without a join error: the passphrase was not refused" + what);
        checkEqual(f.driver->health().pskTimeouts, 1, "counted" + what);
        check(!LogCapture::last("cyw43: key exchange timed out").empty(), "and said" + what);
        check(LogCapture::last("cyw43: key exchange timed out").contains("a wrong passphrase")
                == (state == supWaitM3),
              "with what it may mean, where our own message stayed unanswered" + what);
    }
}

void testASupplicantThatRefusesIsBadCredentials() {
    {
        Fixture f;
        Access::joining(*f.driver);
        f.event(pskSup, supWaitM3, 0);   // the same state, another reason
        check(Access::error(*f.driver) == Driver::JoinError::badauth,
              "a refusal is bad credentials");
        check(!f.rejoin(), "and not a rejoin");
        checkEqual(f.driver->health().pskTimeouts, 0, "nor a timeout");
    }
    {
        Fixture f;
        Access::joining(*f.driver);
        f.event(pskSup,
                7,
                supPskTimeout);   // WLC_SUP_TIMEOUT: a state the timeout rule does not name
        check(Access::error(*f.driver) == Driver::JoinError::badauth,
              "the timeout reason in another state is one too");
    }
}

void testANetworkThatIsNotThereIsToldFromAJoinThatFailed() {
    {
        Fixture f;
        Access::joining(*f.driver);
        f.event(setSsid, noNetworks, 0);
        check(Access::error(*f.driver) == Driver::JoinError::nonet, "no such network");
    }
    {
        Fixture f;
        Access::joining(*f.driver);
        f.event(setSsid, failed, 0);
        check(Access::error(*f.driver) == Driver::JoinError::fail, "a join that failed");
    }
    {
        Fixture f;
        Access::joining(*f.driver);
        f.event(setSsid, noNetworks, 1);
        check(Access::error(*f.driver) == Driver::JoinError::fail,
              "\"no networks\" with a reason is a failure, not an absent network");
    }
    {
        Fixture f;
        Access::joining(*f.driver);
        f.event(setSsid, success, 0);
        check(f.noError(), "and a join that was taken is no error");
    }
}

// ---------------------------------------------------------------------------
// the end of a scan
// ---------------------------------------------------------------------------

// "Has a sweep ever ended" (scannedOnce) - what a page asks before it shows the list, and starts a sweep by itself
// when the answer is no. It was the count of sweeps (scanGeneration) not being 0: a 16-bit count, at 0 again after
// 65,536 of them, and then the driver had never scanned.
void testTheDriverHasScannedAlsoAfter65536Sweeps() {
    Fixture f;
    check(!f.driver->scannedOnce(), "before any sweep ended it has not scanned");
    bool always = true;
    for(long sweep = 0; sweep < 65'536; ++sweep) {
        Access::scanning(*f.driver);
        f.event(escanResult, success);
        always = always && f.driver->scannedOnce() && !f.driver->scanning();
        if(sweep % 1024 == 0) { LogCapture::lines.clear(); }
    }
    check(always, "after each sweep's end it has scanned");
    check(f.driver->scannedOnce(), "also after the 65,536th");
}

}   // namespace

int main() {
    // Provoked on purpose: the faults this test drives the chip model and its link through, each said by the
    // driver as it meets it.
    UcLogShim::allow(
      "cyw43: a frame failed its integrity check (status {} reason {}) - the association");
    UcLogShim::allow("cyw43: link down");
    UcLogShim::allow("cyw43: the access point's link went down");
    UcLogShim::allow("cyw43: connection lost - rejoining");
    UcLogShim::allow("cyw43: deauth/disassoc (type {} status {} reason {})");
    UcLogShim::allow("cyw43: auth did not complete (status {} reason {}) - the chip tries again");
    UcLogShim::allow("cyw43: auth rejected (status {} reason {})");
    UcLogShim::allow("cyw43: auth aborted by the chip (status {} reason {}) - it tries again");
    UcLogShim::allow("cyw43: supplicant refused us (status {} reason {})");
    UcLogShim::allow("cyw43: set ssid failed status {} reason {}");
    std::printf("a frame that failed its integrity check\n");
    testAFrameThatFailedItsIntegrityCheckEndsNothing();
    testAFrameThatFailedItsIntegrityCheckDuringAJoinLeavesTheJoinAlone();
    std::printf("the link is lost\n");
    testALinkThatGoesDownIsLostOnce();
    testADeauthenticationOrADisassociationIsALostLink();
    testAClientThatLeavesTheAccessPointIsNoLostLink();
    testAnAccessPointsLinkThatGoesDownIsNoLostStation();
    testANetworkLeftOnPurposeIsNoLostLink();
    testAnAssociationEndedBeforeItsKeysIsNoLostLink();
    testAJoinAskedForIsNoLostLink();
    testALinkEventThatReportsAFailureChangesNothing();
    std::printf("a loss recorded before a join\n");
    testALinkThatComesUpDuringAJoinClearsALossRecordedBeforeIt();
    testALinkUpOutsideAJoinLeavesALossStanding();
    testALossAfterTheJoinsLinkUpStands();
    std::printf("the steps of a join, and why one fails\n");
    testEveryStepOfAJoinSetsItsFlag();
    testAnAuthenticationThatDidNotCompleteIsNoFailure();
    testAnAbortedAuthenticationIsNamedAsOne();
    testAnAuthenticationThatWasRefusedIsBadCredentials();
    testAKeyExchangeThatTimedOutAsksForTheJoinAgain();
    testASupplicantThatRefusesIsBadCredentials();
    testANetworkThatIsNotThereIsToldFromAJoinThatFailed();

    std::printf("the end of a scan\n");
    testTheDriverHasScannedAlsoAfter65536Sweeps();

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("all checks passed\n");
    return 0;
}

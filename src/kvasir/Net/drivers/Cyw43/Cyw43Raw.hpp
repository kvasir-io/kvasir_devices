#pragma once
// CYW43439 WLAN driver with the software TCP/IP stack (Kvasir::Net::NetStack)
// on top - the WiFi counterpart to W5500Raw. Public API is identical, so
// application code (main loop, TcpConnectionPool, ...) compiles unchanged:
//
//   poll() / ready() / host / udpBind / tcpListen / tcp_accept / ...
//
// WiFi credentials are provided programmatically (never via Config or build
// flags): call connect(ssid, passphrase) from application code; an empty
// passphrase joins an open network. The driver brings the chip up on its own
// and joins as soon as credentials are available.
//
// Bring-up (power -> firmware download -> WLC config -> WPA2 join) runs as a
// non-blocking state machine driven from poll(); individual ioctls are
// blocking but complete in well under a millisecond on the happy path.
//
// The chip is put in "allmulti" mode so IPv6 NDP (33:33:..) and application
// multicast reach the software stack, mirroring the W5500 MACRAW setup where
// the hardware filter is off and filtering happens in software.

#include "kvasir/Devices/Log.hpp"
#include "kvasir/Io/Claims.hpp"
#include "kvasir/Net/CounterFields.hpp"
#include "kvasir/Net/FaultInjection.hpp"
#include "kvasir/Net/Hot.hpp"
#include "kvasir/Net/Instant.hpp"
#include "kvasir/Net/LinkDriver.hpp"
#include "kvasir/Net/NetStack.hpp"
#include "kvasir/Net/TxStagingRing.hpp"
#include "kvasir/Net/drivers/Cyw43/Cyw43Credentials.hpp"
#include "kvasir/Net/drivers/Cyw43/Cyw43Firmware.hpp"
#include "kvasir/Net/drivers/Cyw43/Cyw43Ll.hpp"
#include "kvasir/Net/drivers/Cyw43/Cyw43Roam.hpp"
#include "kvasir/Net/drivers/Cyw43/Cyw43Scan.hpp"
#include "kvasir/Util/Backoff.hpp"
#include "kvasir/Util/Link.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <expected>
#include <optional>
#include <ranges>
#include <span>
#include <string_view>
#include <utility>

// ---------------------------------------------------------------------------
// What the five hardware parameters have to be.
//
// They used to be five bare `typename`s in a row, which meant the compiler
// happily accepted them in the wrong order and reported it as a hundred lines
// of instantiation backtrace somewhere inside the bus layer. Naming the role
// each one plays turns that into one line at the point of the mistake.
// ---------------------------------------------------------------------------

// A GPIO this driver drives itself: chip select, WL_REG_ON, host wake. Stated
// as the expressions the driver actually uses, so anything that satisfies the
// Kvasir register factories works and nothing else has to.
template<typename Pin>
concept Cyw43PinLike = requires(Pin pin) {
    apply(set(pin));
    apply(clear(pin));
};

// The bus: two static calls, a write and a write + read under one chip select. Where the
// radio's pins cannot reach the SPI peripheral this is the PIO half-duplex gSPI
// (Kvasir::CYW43::PioSpi); on a board with real SPI wiring a queued master through
// Kvasir::CYW43::QueuedSpi (Cyw43QueuedSpi.hpp).
// `holdDataLow`/`releaseData` are deliberately NOT required: they only exist on the PIO
// variant, where the data line doubles as the gSPI-vs-SDIO mode strap, and the driver probes
// for them with `requires`.
template<typename Spi>
concept Cyw43SpiLike = requires(std::span<std::byte const> tx, std::span<std::byte> rx) {
    { Spi::write(tx) } -> std::same_as<bool>;
    { Spi::transceive(tx, rx) } -> std::same_as<bool>;
};

// A concept that accepts everything is documentation, not a constraint. These
// pin that both actually reject.
static_assert(!Cyw43PinLike<int>,
              "Cyw43PinLike must reject a non-pin");
static_assert(!Cyw43SpiLike<int>,
              "Cyw43SpiLike must reject a non-bus");

// ---------------------------------------------------------------------------
// Which radio roles are compiled in.
//
// Both roles ship by default, because a device that can be switched at runtime
// is what most of this driver is for. But an access point drags in bsscfg
// configuration, a PMK path and a DHCP/RA server that a pure sensor never
// executes, and a station drags in the whole WPA2 supplicant handshake that a
// pure access point never executes - so on a part where flash is the binding
// constraint, saying "this device is only ever a station" should actually
// remove the other one rather than merely never calling it.
//
// Put one of these in the driver Config to opt out:
//
//     struct NetCfg {
//         static constexpr Kvasir::CYW43::Roles wifiRoles{.access_point = false};
//         ...
//     };
//
// A disabled role keeps its API - connect()/startAp() still exist and return
// `ConfigError::roleDisabled` - so application code stays compilable and the
// failure is a value you can log, not a build break in somebody else's file.
// ---------------------------------------------------------------------------

namespace Kvasir::CYW43 {

struct Roles {
    bool station     = true;
    bool accessPoint = true;
};

// Stand-in for storage a disabled role does not need. With
// `[[no_unique_address]]` it occupies nothing.
struct AbsentRole {};

// What one pass of the transmit drain came to (Cyw43Raw::drainTx).
enum class TxDrain : std::uint8_t {
    progress,   // a frame left, or nothing waited
    waiting,    // frames wait and none could leave, within the bound
    stalled,    // ... past it: the chip is to be restarted
};

// Hand the staged frames to the chip until it takes no more (`send` false: no bus credit right now), and bound how
// long it may take none at all. `progressAt` is the caller's: when transmit last made progress, not set until frames
// first waited; the bound clears it. Not the clock's epoch for "not set": progress made at the epoch - where a test
// clock starts - read as none, and the bound ran from the first pass that waited instead.
//
// The fault `send_ok_lost` withholds the credit here - the radio's lost completion. It is asked on every look and
// used up where the bound answers it, so one count is one stall, however many passes the wait takes; with nothing
// staged it waits for a frame.
template<typename Stage,
         typename Send,
         typename Faults,
         typename Clock,
         typename Bound>
[[NET_HOT]] TxDrain drainStaged(Stage&                       stage,
                                Send&&                       send,
                                Faults&                      faults,
                                Kvasir::Net::Instant<Clock>& progressAt,
                                typename Clock::time_point   now,
                                Bound                        stallTimeout) {
    bool sentAny = false;
    while(auto* frame = stage.front()) {
        if(faults.armed(Kvasir::Net::FaultKind::sendOkLost)) { break; }
        if(!send(*frame)) { break; }   // no bus credit right now - retry next poll
        stage.pop();
        sentAny = true;
    }
    if(sentAny || stage.front() == nullptr) {
        // Progress, or nothing to send: the clock only runs while frames are waiting and none can leave.
        progressAt = now;
        return TxDrain::progress;
    }
    if(!progressAt.set()) {
        progressAt = now;
        return TxDrain::waiting;
    }
    if(now - progressAt.at() <= stallTimeout) { return TxDrain::waiting; }
    // An injected withheld credit ends here; not armed, this does nothing.
    (void)faults.fire(Kvasir::Net::FaultKind::sendOkLost);
    progressAt.clear();
    return TxDrain::stalled;
}

}   // namespace Kvasir::CYW43

// Spi: a Cyw43SpiLike bus (the PIO-based Kvasir::CYW43::PioSpi where the pins cannot reach an SPI
// peripheral; on boards with proper SPI wiring a queued master through Kvasir::CYW43::QueuedSpi).
// Cs/Pwr are manually driven GPIOs (like W5500Raw's Cs/Rst); Irq is the chip's host-wake input
// (the shared DATA pin on a single-data-line bus).
template<Kvasir::Net::ClockLike Clock_,
         Cyw43SpiLike           Spi,
         Cyw43PinLike           Cs,
         Cyw43PinLike           Pwr,
         Cyw43PinLike           Irq,
         typename Config_>
struct Cyw43Raw
  : Kvasir::Net::LinkDriverBase<Cyw43Raw<Clock_, Spi, Cs, Pwr, Irq, Config_>,
                                Kvasir::Net::NetStack<Clock_, Config_>> {
    // Startup: CS, WL_REG_ON and the host-wake input are driven or read here and configured
    // in the application's pin list (or by the PIO SPI, for the shared DATA pin); a pin
    // missing everywhere is a build error (kvasir/StartUp/Resources.hpp).
    using Claims = Kvasir::Io::PinClaims<Cs, Pwr, Irq>;

    using Config = Config_;
    // TC6-specific link options on this driver are a config error, not a
    // no-op: they would compile fine and configure nothing, and a PLCA role
    // the running image silently lacks is the misconfiguration every PLCA
    // document here warns produces a mute node.
    static_assert(
      !requires { Config::tc6Link; },
      "Config::tc6Link is TC6-specific (LAN8650) - this driver ignores it");
    static_assert(Kvasir::Net::validateMacIsAValue<Config>());
    using Clock  = Clock_;
    using Ll     = Kvasir::CYW43::Ll<Clock, Spi, Cs, Irq>;
    using Stack  = Kvasir::Net::NetStack<Clock, Config>;
    using Traits = Kvasir::Net::net_traits_of_t<Config>;

    static constexpr bool hasDhcp    = Stack::hasDhcp;
    static constexpr bool wantDhcpv6 = Stack::wantDhcpv6;

    // ----- which roles are compiled in (see Kvasir::CYW43::Roles) ------------
    static constexpr Kvasir::CYW43::Roles roles() {
        if constexpr(requires { Config::wifiRoles; }) {
            return Config::wifiRoles;
        } else {
            return Kvasir::CYW43::Roles{};
        }
    }

    static constexpr bool stationRole = roles().station;
    static constexpr bool apRole      = roles().accessPoint;
    // Both roles off would be a radio that can never do anything, which is
    // always a configuration mistake rather than an intent.
    static_assert(stationRole || apRole,
                  "Cyw43Raw: at least one of Roles::station / Roles::access_point must be "
                  "enabled - with both off the radio has nothing to bring up.");

    // ----- the software stack ----------------------------------------------
    Stack                             stack;
    Kvasir::Net::HostContext<Traits>& host{stack.host};

    // The application API - openUdp, connectTcp, tcpListen, accept, the multicast joins - is LinkDriverBase's
    // (LinkDriver.hpp), the same on every driver.

    Ll ll{};

    // `key`: the stack's 128-bit secret (NetStack's constructor; from the platform's entropy, EntropyPool.hpp).
    explicit Cyw43Raw(Kvasir::Net::SecretKey key) : stack{key} {
        stack.host.packetSink
          = Kvasir::Net::PacketSink<Traits>::template bind<&Cyw43Raw::stagePacket>(*this);
        stack.host.stagesInto(txStage);
        ll.onEvent = Ll::EventSink::template bind<&Cyw43Raw::onEvent>(*this);
        ll.onData  = Ll::DataSink::template bind<&Cyw43Raw::onData>(*this);
    }

    // Why a join attempt failed. `nonet` and `badauth` are worth telling a
    // user apart: one means "move closer or check the name", the other "the
    // passphrase is wrong", and only the second is hopeless without new
    // credentials.
    enum class JoinError : std::uint8_t { none, fail, nonet, badauth };

    // Credentials, and what can be wrong with them, live in
    // Cyw43Credentials.hpp: none of it touches the radio. The application reaches
    // them through its driver type, `Eth::ConfigError` and `Eth::describe(...)`,
    // as it does every other part of the driver's API.
    using ConfigError = Kvasir::CYW43::ConfigError;

    static constexpr std::string_view describe(ConfigError e) { return Kvasir::CYW43::describe(e); }

    using Result = std::expected<void, ConfigError>;

    // Which role the radio plays. Both are compiled in and each keeps its own
    // credentials, so a device can be switched between them at runtime.
    enum class Mode : std::uint8_t { station, accessPoint };

    // Start whichever role is named, using the settings already given to
    // configureStation() / configureAp(). Lets an application choose its
    // boot role from a typed constant instead of a bool and a ternary.
    [[nodiscard]] Result startRole(Mode role) {
        return role == Mode::accessPoint ? startAp() : connect();
    }

private:
    // =======================================================================
    // Internals. Nothing below here is part of the interface: the bring-up
    // state machine, the join bookkeeping and the chip configuration tables
    // are all reachable only through the members above and the application
    // API at the bottom. They used to be public, which meant an application
    // could assign to `s` and leave the chip half-configured.
    // =======================================================================

    // ----- outbound frame queue (pool packets, released after transmit) -----
    Kvasir::Net::TxStagingRing<Traits> txStage{};

    [[NET_HOT]] bool stagePacket(Kvasir::Net::Packet<Traits>&& frame) {
        // Fault injection: drop the frame as if the air ate it. Counted in
        // injected_drops, not tx_drops - the fault case is judged on a
        // counter real backpressure cannot move.
        if(faults().fire(Kvasir::Net::FaultKind::txDrop)) {
            ++health_.injectedDrops;
            return true;
        }
        if(txStage.push(std::move(frame))) { return true; }
        // A full staging ring is the backpressure signal the stack expects
        // (TCP retransmits, UDP accepts the loss) - but it was invisible here,
        // while the wired driver has counted it all along.
        ++health_.txDrops;
        return false;
    }

    // ----- join state (driven by async events) ------------------------------
    static constexpr std::uint8_t joinAuth  = 0x01;
    static constexpr std::uint8_t joinLink  = 0x02;
    static constexpr std::uint8_t joinKeyed = 0x04;
    static constexpr std::uint8_t joinAll   = joinAuth | joinLink | joinKeyed;

    // A join that produces no events at all (AP out of range, or firmware
    // wedged after a deauth storm) must not stall the state machine: bound
    // the wait, and if enough consecutive attempts fail, power-cycle the chip
    // rather than retrying a broken radio forever.
    static constexpr auto joinTimeout        = std::chrono::milliseconds{8000};
    static constexpr auto retryBackoff       = std::chrono::milliseconds{1000};
    static constexpr auto badAuthBackoff     = std::chrono::milliseconds{10000};
    static constexpr auto linkLossSettle     = std::chrono::milliseconds{200};
    static constexpr int  retriesBeforeReset = 6;

    // What the chip still has of the join it was given last. A join given on top of it goes wrong: with an association
    // that stands, the chip aborts the new authentication (Event::auth, status 4); after an attempt that failed, what
    // the chip still says about that one is read as the new one's. So the old one is left first (oldJoinLeft), and the
    // next join waits until the chip has said that it did: Event::disassoc. Without that word, leaveTimeout; it is
    // shorter than retryBackoff, so that it makes no retry later.
    enum class OldJoin : std::uint8_t { none, held, leaving };
    static constexpr auto leaveTimeout = std::chrono::milliseconds{500};
    static_assert(leaveTimeout < retryBackoff);

    OldJoin                    oldJoin_{OldJoin::none};
    typename Clock::time_point leaveBy_{};

    // Tells the chip to leave. The state first: the chip may report the end ahead of its reply. Refused, there was
    // nothing to leave and no report will come; unanswered, the wait for the reply was as long as leaveTimeout.
    void leaveOldJoin() {
        oldJoin_ = OldJoin::leaving;
        leaveBy_ = Clock::now() + leaveTimeout;
        if(!ll.doIoctl(Kvasir::CYW43::IoctlKind::set, Kvasir::CYW43::Wlc::disassoc, 0)) {
            oldJoin_ = OldJoin::none;
        }
    }

    // Asked by every state that prepares a join: whether the chip is rid of the one before.
    [[nodiscard]] bool oldJoinLeft(typename Clock::time_point now) {
        switch(oldJoin_) {
        case OldJoin::none: return true;
        case OldJoin::held: leaveOldJoin(); break;
        case OldJoin::leaving:
            pumpRx(now, false);
            if(oldJoin_ == OldJoin::leaving && now >= leaveBy_) {
                UC_LOG_D("cyw43: the chip did not say that it left - joining all the same");
                oldJoin_ = OldJoin::none;
            }
            break;
        }
        return false;
    }

    std::uint8_t joinFlags{0};
    JoinError    joinError{JoinError::none};
    // `joinError` is consumed and cleared by the retry path, so it cannot be
    // asked "why did this fail?" afterwards. This one survives until the next
    // successful association, or connect().
    JoinError lastJoinError_{JoinError::none};
    bool      linkLost{false};
    bool      pendRejoin{false};

    // The chip roams by itself; this says when the network is to be told (Cyw43Roam.hpp).
    using Roam = Kvasir::CYW43::RoamTracker<Clock>;
    Roam roam_{};

    // Data frames arriving while a blocking ioctl waits for its response. The fault injector is asked here as in
    // the receive loop (pumpRx), in the same place - before the frame is looked at: a frame that escapes an
    // armed `rx_drop` this way ends the stack's silent-link verdict, and every rejoin after a restart is ioctls.
    [[NET_HOT]] void onData(std::uint8_t            itf,
                            std::span<std::uint8_t> frame) {
        if(faults().fire(Kvasir::Net::FaultKind::rxDrop)) {
            ++health_.injectedDrops;
            return;
        }
        if(ready_ && itf == dataItf_) {
            stack.onFrame(std::as_writable_bytes(frame), Clock::now());
        }
    }

    // ----- credentials (runtime only, via connect()/startAp()) --------------
    //
    // One set per role, NOT one shared set. They used to share a buffer, which
    // was fine while a device picked its role once at start-up and fatal the
    // moment it can switch at runtime: calling startAp() overwrote the station
    // SSID, so switching back had nothing to join and the only way home was a
    // reflash.
    using Credentials = Kvasir::CYW43::Credentials;

    // A disabled role's credentials are not merely unused - they are absent.
    // 98 bytes each, and more importantly the code that fills and validates
    // them goes with them.
    [[no_unique_address]] std::conditional_t<stationRole, Credentials, Kvasir::CYW43::AbsentRole>
                                                                                             sta_{};
    [[no_unique_address]] std::conditional_t<apRole, Credentials, Kvasir::CYW43::AbsentRole> ap_{};

    // Which credential set the bring-up state machine is using. With only one
    // role compiled in there is nothing to choose, and the absent member is
    // never named.
    [[nodiscard]] Credentials const& active() const {
        if constexpr(!apRole) {
            return sta_;
        } else if constexpr(!stationRole) {
            return ap_;
        } else {
            return mode_ == Mode::accessPoint ? ap_ : sta_;
        }
    }

    // What the bring-up state machine uses; both follow whichever role is
    // current, so the join/AP states did not have to change at all.
    [[nodiscard]] std::string_view ssid() const { return active().ssidView(); }

    // Deliberately not public: nothing outside the driver has a reason to read
    // the WPA2 key back, and a getter for it is an invitation to log it.
    [[nodiscard]] std::string_view passphrase() const { return active().passView(); }

    [[nodiscard]] static std::optional<ConfigError> checkCredentials(std::string_view newSsid,
                                                                     std::string_view newPassphrase,
                                                                     bool             ap) {
        return Kvasir::CYW43::checkCredentials(newSsid, newPassphrase, ap);
    }

    // Switch roles on a chip that is already running.
    //
    // Deliberately a full restart rather than an in-place reconfiguration. The
    // radio holds a lot of role-specific state - bsscfg tables, the supplicant,
    // the AP's BSS - and unwinding it by hand is a long list of ioctls whose
    // failure mode is a half-configured chip that looks up and is not. The
    // state machine already brings the chip up into whichever role `mode_`
    // names, so a restart reuses the one path that is exercised on every boot.
    // It costs about ten seconds.
    // How long a change asked for waits before the network in use is left: another
    // role, or another network for a station that is on one.
    //
    // Whatever asked for it almost certainly asked over that network, and
    // leaving inside the call destroys the connection before its reply reaches
    // the wire - so the caller sees a timeout instead of an acknowledgement and
    // cannot tell "switching" from "crashed". A few poll intervals of grace is
    // enough for the reply to leave.
    static constexpr auto leaveDelay = std::chrono::milliseconds{300};

    // How long the access point's BSS gets to come up, how soon to look, and
    // how often. See State::apStart - the previous single sample at 100 ms was
    // the whole of the "AP never came up" failure.
    static constexpr auto apUpTimeout      = std::chrono::seconds{3};
    static constexpr auto apUpFirstPoll    = std::chrono::milliseconds{100};
    static constexpr auto apUpPollInterval = std::chrono::milliseconds{50};

    std::optional<Mode>        pendingRole_{};
    typename Clock::time_point roleSwitchAt_{};
    // connect() while on a network: when that one is left (leaveDelay).
    std::optional<typename Clock::time_point> rejoinAt_{};

    // Only meaningful when both roles exist; with one compiled in there is
    // nothing to switch to and the whole teardown path goes away.
    void requestRole(Mode next) {
        if constexpr(stationRole && apRole) {
            pendingRole_  = next;
            roleSwitchAt_ = Clock::now() + leaveDelay;
        } else {
            (void)next;
        }
    }

    // Drop everything that belonged to the network we are leaving.
    //
    // Every address this device holds was issued by, or derived from, ONE
    // network. Carrying any of it onto a different one produces a device that
    // believes it is fully configured and is unreachable: it answers `IPV4 +
    // IPV6`, holds an address from the previous subnet, and nothing on the new
    // link will ever route to it.
    //
    // Clearing the addresses is not enough on its own. The DHCP clients still
    // hold their leases, still believe they are bound, and will not ask again
    // until those leases expire - so the addresses cleared here would simply
    // never come back. That is what `restart()` on each of them is for.
    //
    // This is NetStack::onLinkLost, which also aborts every
    // TCP connection and flushes the neighbour caches - the parts a role
    // switch or a lost association invalidates just as surely as the lease.
    void forgetAddressing() {
        stack.onLinkLost(Clock::now());
        addressed_ = false;
    }

    // What the last association was made with - the settings and the key the chip still has across a lost link - and
    // whether the addresses in use are that network's. Both are asked where the next join is made and where it
    // completes, because that is where another network, or another passphrase for the same one, arrives by whichever
    // way it was given: connect() with its name forgets the addresses at once, but what configureStation() stored
    // while the station was joined is met at a later connect() without a name, or after a lost link.
    [[no_unique_address]] std::conditional_t<stationRole, Credentials, Kvasir::CYW43::AbsentRole>
         joined_{};
    bool addressed_{false};

    void associated() {
        if(addressed_ && joined_.ssidView() != sta_.ssidView()) { forgetAddressing(); }
        joined_    = sta_;
        addressed_ = true;
    }

    void switchRole(Mode next) {
        mode_  = next;
        ready_ = false;

        // Addressing belongs to the old role: an AP's static address must not
        // survive into a station that is about to ask DHCP for one, and the
        // client that was disabled while we served must come back.
        forgetAddressing();
        bool const station = next == Mode::station;
        if constexpr(hasDhcp) { stack.dhcpClient.enabled = station; }
        if constexpr(wantDhcpv6) { stack.dhcpv6.enabled = station; }
        dataItf_ = 0;

        restart();
    }

public:
    // ----- station mode ------------------------------------------------------
    //
    // Credentials are runtime-only, by deliberate policy: they never appear in
    // Config or in build flags.
    struct StationConfig {
        std::string_view ssid{};
        std::string_view passphrase{};   // empty joins an open network
    };

    // Set/replace the network to join. Callable at any time - before the chip
    // is up (the join starts by itself once it is) or while associated: then the
    // network in use is left leaveDelay later, and ready() holds until it is.
    [[nodiscard]] Result connect(StationConfig const& cfg) {
        if constexpr(!stationRole) {
            (void)cfg;
            return std::unexpected{ConfigError::roleDisabled};
        } else {
            if(auto const bad = checkCredentials(cfg.ssid, cfg.passphrase, /*ap=*/false)) {
                return std::unexpected{*bad};
            }
            // A DIFFERENT network, or the same one again? The answer decides
            // whether the current address survives, and it has to be asked
            // before the new credentials overwrite the old.
            //
            // Rejoining the same SSID after a flap should keep the lease -
            // that is the whole point of a lease. Joining a different SSID must
            // not: see forgetAddressing(). Getting this wrong is invisible
            // rather than loud, which is why it stood - the board associated
            // with the new access point, kept the old network's IPv4 lease and
            // the old network's SLAAC prefix, reported `IPV4 + IPV6`, and was
            // reachable from nowhere at all.
            bool const differentNetwork = !sta_.valid || sta_.ssidView() != cfg.ssid;
            sta_.store(cfg.ssid, cfg.passphrase);
            // What the last attempt failed for says nothing about this one.
            lastJoinError_ = JoinError::none;
            if(mode_ == Mode::accessPoint) {
                requestRole(Mode::station);   // tearing down an AP needs a restart
                return {};
            }
            mode_ = Mode::station;
            if(s == State::run) {
                rejoinAt_ = Clock::now() + leaveDelay;
                return {};
            }
            // Restart from joinCfg out of ANY station state, not just the
            // settled ones. A connect() landing mid-join (pmkDelay, joinSsid)
            // used to leave the in-flight attempt running with MIXED material
            // - the old passphrase's PMK already written to the chip, the new
            // SSID picked up by joinSsid - which burns an attempt and, when
            // the mix looks like a wrong passphrase, the 10 s badauth backoff
            // with it.
            if(s == State::idle || isStationState(s)) {
                ready_ = false;
                if(differentNetwork) { forgetAddressing(); }
                to(State::joinCfg);
            }
            return {};
        }
    }

    // Re-join whatever network was last given to connect(), if any. Used by the
    // AP -> station switch when no new credentials come with the request.
    [[nodiscard]] Result connect() {
        if constexpr(!stationRole) {
            return std::unexpected{ConfigError::roleDisabled};
        } else {
            if(!sta_.valid) { return std::unexpected{ConfigError::ssidEmpty}; }
            return connect(StationConfig{.ssid = sta_.ssidView(), .passphrase = sta_.passView()});
        }
    }

    // The terse form, for the common case.
    [[nodiscard]] Result connect(std::string_view newSsid,
                                 std::string_view newPassphrase = {}) {
        return connect(StationConfig{.ssid = newSsid, .passphrase = newPassphrase});
    }

private:
    // ----- access-point mode -------------------------------------------------
    static constexpr std::uint32_t apItf = 1;   // AP traffic runs on bsscfg 1

    Mode                     mode_{stationRole ? Mode::station : Mode::accessPoint};
    Kvasir::Net::Ipv4Address apIp_{};
    Kvasir::Net::SubnetMask  apMask_{};
    Kvasir::Net::Ipv6Address apV6_{};
    std::uint32_t            apChannel_{6};
    std::uint8_t             dataItf_{0};

public:
    // Everything an access point needs. An aggregate rather than six
    // positional parameters, because four of those were addresses and masks:
    // `startAp(ssid, pass, ip, mask, v6, channel)` transposes silently and
    // then fails somewhere in DHCP, while a designated initialiser says which
    // is which at the call site.
    struct AccessPointConfig {
        std::string_view         ssid{};
        std::string_view         passphrase{};   // empty serves an open network
        Kvasir::Net::Ipv4Address ip{};
        Kvasir::Net::SubnetMask  subnet{};
        Kvasir::Net::Ipv6Address v6{};   // optional; also advertised via SLAAC
        std::uint32_t            channel{6};
    };

    // Bring the chip up as a WPA2 access point with a static address
    // configuration. The DHCP *client* machinery is disabled - pair this with
    // Kvasir::Net::DhcpServer / Kvasir::Net::Dhcpv6Server to serve the joining stations.
    [[nodiscard]] Result startAp(AccessPointConfig const& cfg) {
        if constexpr(!apRole) {
            (void)cfg;
            return std::unexpected{ConfigError::roleDisabled};
        } else {
            if(auto const bad = checkCredentials(cfg.ssid, cfg.passphrase, /*ap=*/true)) {
                return std::unexpected{*bad};
            }
            if(cfg.ip == Kvasir::Net::Ipv4Address{}) {
                return std::unexpected{ConfigError::addressUnspecified};
            }
            ap_.store(cfg.ssid, cfg.passphrase);
            apIp_      = cfg.ip;
            apMask_    = cfg.subnet;
            apV6_      = cfg.v6;
            apChannel_ = cfg.channel;
            if(mode_ == Mode::station && s != State::idle && s != State::powerOff) {
                requestRole(Mode::accessPoint);   // leaving a network needs a restart
                return {};
            }
            mode_ = Mode::accessPoint;
            if(s == State::idle) { to(State::apCfg); }
            return {};
        }
    }

    // Record an access-point configuration WITHOUT starting it, so a device
    // that boots as a station still has a complete AP to switch to later.
    // Without this, "both roles are compiled in" is only true of the code -
    // the role you did not start at boot has no settings to start from.
    [[nodiscard]] Result configureAp(AccessPointConfig const& cfg) {
        if constexpr(!apRole) {
            (void)cfg;
            return std::unexpected{ConfigError::roleDisabled};
        } else {
            if(auto const bad = checkCredentials(cfg.ssid, cfg.passphrase, /*ap=*/true)) {
                return std::unexpected{*bad};
            }
            if(cfg.ip == Kvasir::Net::Ipv4Address{}) {
                return std::unexpected{ConfigError::addressUnspecified};
            }
            ap_.store(cfg.ssid, cfg.passphrase);
            apIp_      = cfg.ip;
            apMask_    = cfg.subnet;
            apV6_      = cfg.v6;
            apChannel_ = cfg.channel;
            return {};
        }
    }

    // The station counterpart: remember credentials without joining now.
    [[nodiscard]] Result configureStation(StationConfig const& cfg) {
        if constexpr(!stationRole) {
            (void)cfg;
            return std::unexpected{ConfigError::roleDisabled};
        } else {
            if(auto const bad = checkCredentials(cfg.ssid, cfg.passphrase, /*ap=*/false)) {
                return std::unexpected{*bad};
            }
            sta_.store(cfg.ssid, cfg.passphrase);
            return {};
        }
    }

    // Bring the access point back up on the configuration it was last given.
    [[nodiscard]] Result startAp() {
        if constexpr(!apRole) {
            return std::unexpected{ConfigError::roleDisabled};
        } else {
            if(!ap_.valid) { return std::unexpected{ConfigError::ssidEmpty}; }
            return startAp(AccessPointConfig{.ssid       = ap_.ssidView(),
                                             .passphrase = ap_.passView(),
                                             .ip         = apIp_,
                                             .subnet     = apMask_,
                                             .v6         = apV6_,
                                             .channel    = apChannel_});
        }
    }

    // Which role the driver is in, and whether each has usable settings - so a
    // control endpoint can offer the switch only when it would work.
    [[nodiscard]] Mode mode() const { return mode_; }

    [[nodiscard]] bool hasStationConfig() const {
        if constexpr(stationRole) {
            return sta_.valid;
        } else {
            return false;
        }
    }

    [[nodiscard]] bool hasApConfig() const {
        if constexpr(apRole) {
            return ap_.valid;
        } else {
            return false;
        }
    }

    // Whether the last network joined is the station's as it is given now, by name AND passphrase: a passphrase given
    // since for the same name has shown nothing yet. What a supervisor asks before it waits for a network to return.
    [[nodiscard]] bool joinedAsGiven() const {
        if constexpr(stationRole) {
            return joined_.valid && sta_.valid && joined_.ssidView() == sta_.ssidView()
                && joined_.passView() == sta_.passView();
        } else {
            return false;
        }
    }

    void disconnect() {
        if constexpr(!stationRole) {
            return;
        } else {
            namespace C = Kvasir::CYW43;
            sta_.valid  = false;
            // Every station state stops here, not just joinWait/run: a
            // disconnect() during joinCfg/pmkDelay/joinSsid used to let the
            // in-flight join carry on to `run`, so the device came READY on
            // the very network the application had just left. The disassoc is
            // sent whenever the join trigger may already be out (joinSsid
            // onward) or an earlier one has not been left yet; before that there is nothing on the air to tear down.
            if(isStationState(s)) {
                ready_             = false;
                bool const joining = s == State::joinSsid || s == State::joinWait || s == State::run
                                  || oldJoin_ == OldJoin::held;
                // Before the chip is told: what it reports ahead of its reply is of the network left.
                to(State::idle);
                if(joining) { leaveOldJoin(); }
            }
        }
    }

private:
    // A roam's events (Cyw43Roam.hpp). Only a RUNNING station roams: while it joins, the same numbers are the
    // join's own, and an access point has other ones for the stations that come to it.
    void onRoamEvent(Kvasir::CYW43::EventMsg const& ev) {
        using Step = typename Roam::Step;
        if(s != State::run) {
            UC_LOG_T("cyw43: event {} status {} reason {}",
                     std::to_underlying(ev.type),
                     ev.status,
                     ev.reason);
            return;
        }
        switch(roam_.onEvent(ev, !passphrase().empty())) {
        case Step::began:        UC_LOG_D("cyw43: roam begins"); break;
        case Step::reassociated: UC_LOG_D("cyw43: reassociated with {}", ev.address); break;
        case Step::failed:
            ++health_.roamFailures;
            UC_LOG_W("cyw43: roam failed (event {} status {} reason {})",
                     std::to_underlying(ev.type),
                     ev.status,
                     ev.reason);
            break;
        case Step::nothing: break;
        }
    }

    // What a roam asks of the stack, when it is time (Cyw43Roam.hpp): the station says who it is - or nothing
    // addressed to it arrives until it happens to send a frame - and asks whether its lease still stands.
    void serviceRoam(typename Clock::time_point now) {
        using Due = typename Roam::Due;
        switch(roam_.service(now)) {
        case Due::changed:
            ++health_.roams;
            UC_LOG_D("cyw43: roamed to {} - announcing", roam_.accessPoint());
            stack.attachmentChanged(now);
            break;
        case Due::repeat: stack.announcePresence(now); break;
        case Due::gaveUp:
            ++health_.roamFailures;
            UC_LOG_W("cyw43: a roam attempt reported no result");
            break;
        case Due::nothing: break;
        }
    }

    // Whether an end the chip reports is an error: that of the running link, or of the association a join has already
    // made. Any other one is of a network this station leaves: the chip ends that association when it is told to go,
    // or when it is given the next network, and says so afterwards.
    [[nodiscard]] bool endsOurLink() const {
        return s == State::run || (s == State::joinWait && (joinFlags & joinLink) != 0);
    }

    // The station's association has ended. A loss (`link_losses`) is the end of a link that was up: counted here, once,
    // because `run` may be left another way before it acts on `linkLost` (another network or role that was asked for, a
    // restart). An end met in the pass that completes a join is counted where that join becomes `run`.
    void associationEnded() {
        if(s == State::run && !linkLost) { ++health_.linkLosses; }
        linkLost = true;
    }

    void onEvent(Kvasir::CYW43::EventMsg const& ev) {
        using Event = Kvasir::CYW43::Event;
        switch(ev.type) {
        case Event::setSsid:
            if(ev.status != 0) {
                joinError = (ev.status == 3 && ev.reason == 0) ? JoinError::nonet : JoinError::fail;
                UC_LOG_W("cyw43: set ssid failed status {} reason {}", ev.status, ev.reason);
            }
            break;
        case Event::auth:
            if(ev.status == 0) {
                joinFlags |= joinAuth;
            } else if(ev.status == 2 || ev.status == 5) {
                // TIMEOUT / NO_ACK: the authentication exchange did not
                // complete, which says nothing about our credentials. This
                // used to fall through to badauth and serve the 10 s
                // bad-passphrase backoff - measured at 3 boots
                // in 5, turning a ~5 s join into ~13 s for a condition that
                // clears on the next attempt. Then it rejoined at once - which
                // threw away the chip's own next attempt: the firmware tries
                // again by itself, auth status 0 ~7 ms later and keyed ~60 ms
                // after that (8 boots), while the rejoin cost a
                // 1 s settle and a whole new scan, ~4 s. So: keep waiting;
                // joinWait's deadline still ends an attempt that goes nowhere.
                UC_LOG_W(
                  "cyw43: auth did not complete (status {} reason {}) - the chip tries again",
                  ev.status,
                  ev.reason);
            } else if(ev.status == 4) {
                // ABORT: the chip gave its own exchange up, nobody refused us - it does so when it still had an
                // association as the join came, and then completes by itself about a second later. A new join given
                // meanwhile is aborted in its turn. So this ends the attempt no more than the two above.
                UC_LOG_W("cyw43: auth aborted by the chip (status {} reason {}) - it tries again",
                         ev.status,
                         ev.reason);
            } else if(ev.status != 6) {   // 6: unsolicited, ignore
                // A real refusal. Keep the hard backoff: a wrong passphrase
                // does not get better by being retried quickly.
                UC_LOG_E("cyw43: auth rejected (status {} reason {})", ev.status, ev.reason);
                joinError = JoinError::badauth;
            }
            break;
        case Event::link:
            if(ev.status == 0) {
                if((ev.flags & 1) != 0) {
                    joinFlags |= joinLink;
                    // While a join is being made, a link that comes up is the NEW association's. A loss recorded
                    // before it was the previous one's: the chip ends that association when it is given the network
                    // to join and reports the end after the join has begun. Left standing, that report ended the new
                    // association the moment it was complete - a second join, and one more chance to be refused.
                    if(s == State::joinSsid || s == State::joinWait) { linkLost = false; }
                } else if(isApState(s)) {
                    // The access point's own: a client that leaves is reported as a deauthentication alone.
                    UC_LOG_W("cyw43: the access point's link went down");
                } else {
                    if(endsOurLink()) {
                        UC_LOG_E("cyw43: link down");
                    } else {
                        UC_LOG_D("cyw43: link down on the network left");
                    }
                    joinFlags &= static_cast<std::uint8_t>(~joinLink);
                    associationEnded();
                }
            }
            break;
        case Event::pskSup:
            if(ev.status == 6) {   // WLC_SUP_KEYED
                joinFlags |= joinKeyed;
                roam_.onKeyed();   // also the keys of the access point a roam ended on
            } else if((ev.status == 4 || ev.status == 8 || ev.status == 10) && ev.reason == 15) {
                // Key exchange timed out - retry the join.
                //
                // This is LOGGED because it was invisible and it is the most
                // common join failure seen on hardware: every boot failed its
                // first join here and succeeded on the second,
                // costing ~6 s, and the log said only "join failed (error 0,
                // timeout true)". That message is doubly misleading - the wait
                // had NOT reached JoinTimeout (5.4 s of an 8 s budget), and the
                // "error 0" is just this path deliberately not setting one. An
                // unhandled event at least prints at trace level; a handled one
                // that silently abandons the attempt prints nothing at all.
                ++health_.pskTimeouts;
                // In state 8 the third message is missing: the access point drops our second one when its check fails,
                // and that is all a wrong passphrase looks like from here. A poor link or a busy access point looks the
                // same, so it is said and no more: no JoinError::badauth, which an application may take for final.
                UC_LOG_W(
                  "cyw43: key exchange timed out (status {} reason {}) - rejoining{}",
                  ev.status,
                  ev.reason,
                  std::string_view{ev.status == 8 ? " (a wrong passphrase, or a poor link)" : ""});
                pendRejoin = true;
            } else {
                UC_LOG_E("cyw43: supplicant refused us (status {} reason {})",
                         ev.status,
                         ev.reason);
                joinError = JoinError::badauth;
            }
            break;
        case Event::deauthInd:
        case Event::disassoc:
        case Event::disassocInd:
            if(isApState(s)) {
                UC_LOG_D("cyw43: a client left the access point (type {} status {} reason {})",
                         std::to_underlying(ev.type),
                         ev.status,
                         ev.reason);
                break;
            }
            if(endsOurLink()) {
                UC_LOG_E("cyw43: deauth/disassoc (type {} status {} reason {})",
                         std::to_underlying(ev.type),
                         ev.status,
                         ev.reason);
            } else {
                UC_LOG_D("cyw43: off the network left (type {} status {} reason {})",
                         std::to_underlying(ev.type),
                         ev.status,
                         ev.reason);
            }
            // The chip's own word for having left: whatever it reports from here on is not of the old association.
            if(ev.type == Event::disassoc) { oldJoin_ = OldJoin::none; }
            associationEnded();
            break;
        case Event::escanResult:
            {
                if(!scanning_) { break; }   // a straggler from a finished sweep
                namespace E = Kvasir::CYW43::escan;
                if(ev.status == E::statusPartial) {
                    // Every result heard, before deduplication. Reported
                    // because the deduplicated count on its own is
                    // untrustworthy news: one named network can be six access
                    // points on three channels, and a table with one row in it
                    // looks identical whether the air is quiet or the parser
                    // is broken. See scanHeard() / scanHidden().
                    ++scanHeard_;
                    auto const found = Kvasir::CYW43::parseEscanResult(ev.data);
                    switch(found.status) {
                    case Kvasir::CYW43::ScanParse::ok:     recordScanResult(found.value); break;
                    case Kvasir::CYW43::ScanParse::hidden: ++scanHidden_; break;
                    case Kvasir::CYW43::ScanParse::malformed:
                        // The chip sent something this could not read. Counted
                        // and sized, because the likeliest cause is a result
                        // larger than the buffer it arrived in rather than a
                        // malformed one, and the two need different fixes.
                        ++health_.scanResultsDropped;
                        UC_LOG_D("cyw43: unreadable scan result, {} bytes", ev.data.size());
                        break;
                    }
                    break;
                }
                // Anything that is not a partial result ends the sweep. Success
                // and abort are both ordinary - an abort is what a role switch
                // or a join starting mid-scan produces - so neither is counted
                // as a failure; anything else is.
                if(ev.status != E::statusSuccess && ev.status != E::statusAbort) {
                    ++health_.scanFailures;
                    UC_LOG_W("cyw43: scan ended with status {}", ev.status);
                }
                finishScan(Clock::now());
            }
            break;
        case Event::icvError:
            // A received frame that failed its integrity check. The association stands. The chip reports these
            // around its own move to another access point, and a join started on top of that move is refused while
            // the chip associates by itself: the link then ends for a frame that was merely dropped. The chip
            // maker's host driver takes no action on the event either (Infineon wifi-host-driver, whd_wifi_api.c:
            // the event is among those its join handler passes over). A station whose keys are really gone
            // receives nothing, and the silent-link check in serviceLink() restarts the chip.
            ++health_.integrityErrors;
            UC_LOG_W(
              "cyw43: a frame failed its integrity check (status {} reason {}) - the association "
              "stands",
              ev.status,
              ev.reason);
            break;
        case Event::roamPrep:
        case Event::reassoc:
        case Event::bssid:    onRoamEvent(ev); break;
        default:
            UC_LOG_T("cyw43: event {} status {} reason {}",
                     std::to_underlying(ev.type),
                     ev.status,
                     ev.reason);
            break;
        }
    }

    // ----- declarative chip configuration -----------------------------------
    struct IovarValue {
        std::string_view name;
        std::uint32_t    value;
    };

    // chip-wide tuning applied once after the CLM load
    static constexpr auto busConfig = std::to_array<IovarValue>({
      {     "bus:txglom", 0},
      {          "apsta", 1},
      { "ampdu_ba_wsize", 8},
      {     "ampdu_mpdu", 4},
      {"ampdu_rx_factor", 0},
      // 802.11w management frame protection: CAPABLE, not required. This
      // lives here rather than with the rest of the join configuration
      // because it is one of the down-only iovars - set while the interface
      // is up it returns -5 and does nothing, which is exactly what it did
      // for as long as it sat in pmkDelay. The value is unconditional
      // because MFP only has meaning inside an RSN handshake: on an open
      // network there is no RSN element for it to appear in.
      {            "mfp", 1},
    });

    // applied when the interface comes up (test/playground tuning: allmulti
    // for NDP/app multicast, powersave off for latency)
    static constexpr auto runtimeConfig = std::to_array<IovarValue>({
      {     "allmulti",   1},
      {"pm2_sleep_ret", 200},
      {   "bcn_li_bcn",   1},
      {  "bcn_li_dtim",   1},
      { "assoc_listen",  10},
    });

    // Apply a table of iovars, counting failures and yielding when the
    // poll budget is spent. Returns the number applied so a caller can
    // resume; every result used to be discarded outright.
    std::size_t applyIovars(std::span<IovarValue const> table,
                            std::size_t                 from = 0) {
        std::size_t i = from;
        for(; i < table.size(); ++i) {
            // A refusal is counted where the reply is read (Ll::ioctlFailures_), a lost reply as a timeout.
            if(!ll.iovar(table[i].name, table[i].value)) {
                UC_LOG_W("cyw43: iovar \"{}\" rejected", table[i].name);
            }
            // Yield mid-table rather than blocking the whole system: the
            // caller re-enters with `from = i + 1`.
            if(budgetSpent() && i + 1 < table.size()) { return i + 1; }
        }
        return i;
    }

    // ----- bring-up state machine -------------------------------------------
    enum class State {
        powerOff,
        powerUp,
        testPattern,
        busCfg,
        alpWait,
        coreInit,
        fwDownload,
        nvramDownload,
        armStart,
        htWait,
        prepF2,
        f2Wait,
        ksoInit,
        clmLoad,
        clmCheck,
        macSetup,
        country,
        countryWait,
        wifiCfg,
        startupWait,
        eventMask,
        eventWait,
        up,
        upWait,
        misc,
        idle,
        joinCfg,
        pmkDelay,
        joinSsid,
        joinWait,
        run,
        apCfg,
        apPmk,
        apStart,
        apRun,
        fail
    };

    State                      s{State::powerOff};
    typename Clock::time_point deadline{};
    typename Clock::time_point startupT0{};
    typename Clock::time_point slowServiceAt{};
    typename Clock::time_point apUpAt_{};     // when `bss 1` was sent
    typename Clock::time_point apPollAt_{};   // when to read `bss` back next
    std::size_t                dlOffset{0};
    int                        attempts{0};
    int                        joinRetries{0};

    bool ready_{false};

public:
    // ----- health counters ---------------------------------------------------
    //
    // The wired driver (W5500_raw.hpp) has carried a health block for a long
    // time and it is what turned every "the device just stops" report into a
    // named, counted, recovered event. This driver had NOTHING - every failure
    // path was a log line and nothing else, so the wifi build shipped blind and
    // the application's health reporting was all inside `#ifndef USE_CYW43`.
    //
    // Same split as the wired driver: `healthy()` reports only MALFUNCTION -
    // things that forced a restart or left the chip unusable - while bounded
    // recoveries and ordinary weather (a join that had to be retried, a frame
    // dropped under load) are counted but do not make the device "unhealthy".
    // Counting weather as illness is how a device that recovered perfectly
    // ends up reporting itself broken after every busy minute.
    struct Health {
        std::uint32_t chipRestarts{};
        // Those of them for a chip that said nothing any more (watchChip).
        std::uint32_t silentRestarts{};
        std::uint32_t restartBackoffs{};
        std::uint32_t busFailures{};
        std::uint32_t busTimeouts{};
        std::uint32_t ioctlFailures{};
        std::uint32_t ioctlTimeouts{};
        std::uint32_t ioctlIdStale{};
        // An SDPCM header Ll::parseSdpcm refused (a size past the bytes read, a header length outside the frame):
        // the frame is dropped. Counted there since the start, reported only since it got a row here.
        std::uint32_t sdpcmBadHeaders{};
        // Not one of them: a frame on the event channel without an event, whose credit is taken (Ll::parseSdpcm).
        std::uint32_t eventlessFrames{};
        std::uint32_t txCreditStalls{};
        std::uint32_t txDrops{};
        std::uint32_t rxDrops{};
        std::uint32_t rxAborts{};
        std::uint32_t joinRetryCount{};
        std::uint32_t joinFailures{};
        std::uint32_t pskTimeouts{};
        std::uint32_t integrityErrors{};
        std::uint32_t linkLosses{};
        // Associated, and the DHCP client asked for its window with no reply (NetStack::dhcpSilence): the station
        // joined again. An association can bring a station its own frames and next to no broadcast.
        std::uint32_t dhcpSilenceRejoins{};
        std::uint32_t roams{};
        std::uint32_t roamFailures{};
        std::uint32_t apStartFailures{};
        std::uint32_t ksoFailures{};
        // A firmware or NVRAM block the bus did not take: the chip restarts
        // (chip_restarts counts it too) and the download begins again.
        std::uint32_t fwDownloadRetries{};
        std::uint32_t scanTimeouts{};
        std::uint32_t scanResultsDropped{};
        std::uint32_t scanFailures{};
        // Frames eaten by FaultInjection, NEVER by real weather: tx_drops and
        // rx_drops move on their own under load, and a fault case judged on a
        // counter that moves anyway passes without the fault ever firing.
        std::uint32_t injectedDrops{};
        // Frames the staging ring held at a chip restart: push() had taken each, so the stack counted it sent, and only
        // this says it never reached the air. A lost association keeps them for the rejoin.
        std::uint32_t stageLost{};

        // What each counter means lives in the table below, once, next to the
        // name a report prints - so a reader and a log line cannot disagree.

        static constexpr auto fields() {
            using F = Kvasir::Net::CounterField<Health>;
            return std::array{
              F{"chip_restarts",
                &Health::chipRestarts,
                "full chip restarts (firmware re-download)"},
              F{"chip_silent_restarts",
                &Health::silentRestarts,
                "chip restarts because the chip answered and sent nothing any more"},
              F{"restart_backoffs",
                &Health::restartBackoffs,
                "restarts delayed because they were repeating"},
              F{"bus_failures", &Health::busFailures, "SPI/bus transfers that did not complete"},
              F{"bus_timeouts", &Health::busTimeouts, "bus waits that hit their deadline"},
              F{"ioctl_failures",
                &Health::ioctlFailures,
                "the chip answered an ioctl/iovar with an error"},
              F{"ioctl_timeouts", &Health::ioctlTimeouts, "ioctl round trips that never answered"},
              F{"ioctl_id_stale",
                &Health::ioctlIdStale,
                "a control reply matched no ioctl we had sent"},
              // A measurement: the chip sends them on a healthy link, more the more is transmitted.
              F{"eventless_frames",
                &Health::eventlessFrames,
                "frames on the event channel that carry no event, only TX credit", true},
              F{"sdpcm_bad_headers",
                &Health::sdpcmBadHeaders,
                "an SDPCM header whose length cannot be right; frame dropped"},
              F{"tx_credit_stalls", &Health::txCreditStalls, "firmware stopped granting TX credit"},
              F{"tx_drops", &Health::txDrops, "outbound frame dropped, staging full"},
              F{"rx_drops", &Health::rxDrops, "inbound frames dropped (too large, no pool slot)"},
              F{"rx_aborts", &Health::rxAborts, "RX FIFO aborted to unwedge the bus"},
              F{"join_retries",
                &Health::joinRetryCount,
                "association attempts that had to be repeated"},
              F{"join_failures",
                &Health::joinFailures,
                "association attempts that failed outright"},
              F{"psk_timeouts",
                &Health::pskTimeouts,
                "WPA key exchanges that timed out (rejoined)"},
              F{"integrity_errors",
                &Health::integrityErrors,
                "received frames the chip reported as failing their integrity check (the link "
                "stands)"},
              F{"link_losses", &Health::linkLosses, "established links that dropped"},
              F{"dhcp_silence_rejoins",
                &Health::dhcpSilenceRejoins,
                "associated and no DHCP reply for a window: joined again"},
              // A measurement, not a report: on a network of several access points a station roams as a matter of
              // course.
              F{"roams",
                &Health::roams,
                "moves to another access point of the network (announced again)", true},
              F{"roam_failures",
                &Health::roamFailures,
                "roam attempts that ended on no new access point"},
              F{"ap_start_failures", &Health::apStartFailures, "access point never came up"},
              F{"kso_failures", &Health::ksoFailures, "chip never acknowledged wake (KSO)"},
              F{"fw_download_retries", &Health::fwDownloadRetries, "firmware download restarted"},
              F{"scan_timeouts", &Health::scanTimeouts, "scans whose completion never arrived"},
              F{"scan_results_dropped",
                &Health::scanResultsDropped,
                "scan results the chip sent that could not be read"},
              F{"scan_failures", &Health::scanFailures, "scans the chip refused or ended badly"},
              F{"injected_drops",
                &Health::injectedDrops,
                "frames eaten by fault injection (never real weather)"},
              F{"stage_lost", &Health::stageLost, "staged frames dropped at a chip restart"}
            };
        }
    };

    // Fault injection, same facility as the wired driver (see
    // FaultInjection.hpp). The radio needs it MORE, not less: its recovery
    // paths - restart backoff, TX credit stall, RX FIFO abort, AP bring-up
    // failure - are the ones that have never run on hardware at all.

    [[nodiscard]] Kvasir::Net::FaultInjectorT<Traits::faultInjection>& faults() {
        return Kvasir::Net::FaultInjectorT<Traits::faultInjection>::instance();
    }

    [[nodiscard]] Health health() const {
        // The low-level layer observes bus and ioctl failures directly (the
        // state machine only ever sees a `false`), so its tallies are folded
        // in here rather than duplicated at every call site.
        Health h = health_;
        h.busFailures += ll.busFailures_;
        h.busTimeouts += ll.busTimeouts_;
        h.ioctlFailures += ll.ioctlFailures_;
        h.ioctlTimeouts += ll.ioctlTimeouts_;
        h.ioctlIdStale += ll.ioctlIdStale_;
        h.eventlessFrames += ll.eventlessFrames_;
        h.sdpcmBadHeaders += ll.sdpcmBadHeader_;
        h.rxDrops += ll.rxDrops_;
        h.rxAborts += ll.rxAborts_;
        h.ksoFailures += ll.ksoFailures_;
        return h;
    }

    // Malfunction only - see the note above. A chip that restarted, an AP that
    // never came up, a bus that stopped completing transfers, or a chip that
    // will not wake are faults. Retried joins and dropped frames are not.
    [[nodiscard]] bool healthy() const {
        Health const h = health();
        return h.chipRestarts == 0 && h.apStartFailures == 0 && h.busFailures == 0
            && h.ksoFailures == 0 && h.txCreditStalls == 0;
    }

private:
    Health health_{};

public:
    // ----- observable state --------------------------------------------------
    //
    // `ready()` answers one question - may I open a socket? - and the answer is
    // the same "no" whether the firmware is still downloading, the passphrase
    // is wrong, or the chip never responded. That is fine for gating socket
    // calls and useless for anything a user looks at, so the 35 internal states
    // collapse to the handful an application can act on.
    enum class Status : std::uint8_t {
        off,           // powered down, or waiting out a failure before retrying
        starting,      // power-on, test pattern, bus configuration
        loading,       // firmware, NVRAM and CLM download - the slow part
        configuring,   // WLC configuration, country, event mask
        idle,          // chip is up and waiting for connect() or startAp()
        joining,       // associating with an access point
        connected,     // associated; the stack is running
        serving,       // access point is up; the stack is running
    };

    [[nodiscard]] Status status() const {
        switch(s) {
        case State::powerOff:
        case State::powerUp:
        case State::fail:          return Status::off;
        case State::testPattern:
        case State::busCfg:
        case State::alpWait:
        case State::coreInit:      return Status::starting;
        case State::fwDownload:
        case State::nvramDownload:
        case State::armStart:
        case State::htWait:
        case State::prepF2:
        case State::f2Wait:
        case State::ksoInit:
        case State::clmLoad:
        case State::clmCheck:      return Status::loading;
        case State::macSetup:
        case State::country:
        case State::countryWait:
        case State::wifiCfg:
        case State::startupWait:
        case State::eventMask:
        case State::eventWait:
        case State::up:
        case State::upWait:
        case State::misc:          return Status::configuring;
        case State::idle:          return Status::idle;
        case State::joinCfg:
        case State::pmkDelay:
        case State::joinSsid:
        case State::joinWait:      return Status::joining;
        case State::run:           return Status::connected;
        case State::apCfg:
        case State::apPmk:
        case State::apStart:       return Status::joining;
        case State::apRun:         return Status::serving;
        }
        return Status::off;
    }

    // Why the last join attempt failed, for an application that wants to say
    // so. Cleared when a join succeeds, and by connect(): the next answer is
    // about the network that was given then.
    [[nodiscard]] JoinError lastJoinError() const { return lastJoinError_; }

    // How many consecutive join attempts have failed. Reaching
    // `RetriesBeforeReset` power-cycles the chip.
    [[nodiscard]] int joinRetryCount() const { return joinRetries; }

    // Whether sockets may be opened: the chip is up and has a role.
    [[nodiscard]] bool ready() const { return ready_; }

    // Where the driver is with the chip NOW, as a Kvasir::Link: answering while ready(), starting while it brings the
    // chip up, waits for the link or re-initialises it after a wedge. Never built from the life-long counters
    // healthy() reads (one recovered event would make it false for good): a Health check on it goes back to beating
    // by itself once the driver is ready again. Absent is not reported - the driver keeps resetting and trying; the
    // check's maxInterval is the budget for "not ready for too long".
    [[nodiscard]] Kvasir::Link link() const {
        return ready_ ? Kvasir::Link::answering : Kvasir::Link::starting;
    }

    // How often the chip was restarted because it said nothing any more. What a supervisor that gives a station time
    // to find its network asks: until such a restart nobody was looking for it.
    [[nodiscard]] std::uint32_t silentRestarts() const { return health_.silentRestarts; }

    // The network we are joined to, or serving.
    [[nodiscard]] std::string_view network() const { return ssid(); }

    // The ACCESS POINT's identity, readable whichever role is running.
    //
    // `network()` above answers for the current role, which is the right answer
    // almost everywhere and useless in the one place these are for: a page
    // served over the station link that has to tell a person which SSID to join
    // and which address to browse to once the radio becomes an access point.
    // Naming those from a constant on the far side would let the page and the
    // radio disagree.
    //
    // The SSID only. The passphrase stays private for the reason its own
    // comment gives.
    [[nodiscard]] std::string_view apNetwork() const {
        if constexpr(apRole) {
            return ap_.ssidView();
        } else {
            return {};
        }
    }

    // ...and the STATION's, for the same reason in the other direction. A page
    // served BY the access point has to name the network it would go back to,
    // and `network()` there answers the access point's own name,
    // which is the one answer that is never useful on that button.
    [[nodiscard]] std::string_view staNetwork() const {
        if constexpr(stationRole) {
            return sta_.ssidView();
        } else {
            return {};
        }
    }

    [[nodiscard]] Kvasir::Net::Ipv4Address apAddress() const {
        if constexpr(apRole) {
            return apIp_;
        } else {
            return Kvasir::Net::Ipv4Address{};
        }
    }

    // ----- scanning ----------------------------------------------------------
    //
    // An escan is not a state of this driver. It is a request the firmware
    // answers with a stream of async events and then a completion event, so it
    // rides alongside whatever the radio is already doing rather than
    // interrupting it - which is what lets an access point offer a "rescan"
    // button without dropping the station that pressed it. The chip does go
    // off-channel while it sweeps, so beacons pause; that is a brief gap, not a
    // teardown.
    //
    // NOTE this is the one radio operation whose input is entirely other
    // people's: every byte parsed into the table below arrived in a beacon from
    // a device nobody here controls. The parsing therefore lives in
    // Cyw43Scan.hpp, where a host test can throw malformed frames at it.
    using ScanResult = Kvasir::CYW43::ScanResult;
    using Security   = Kvasir::CYW43::Security;

    // Sixteen is what fits on one page and what a person can choose from. A
    // busy office sees more than this; the weakest is dropped, because a
    // network that scores below sixteen others is not one you were going to
    // pick.
    static constexpr std::size_t maxScanResults = 16;

    // How long the firmware gets to finish. A full 2.4 GHz sweep is around two
    // seconds; eight is generous enough that hitting it means the completion
    // event was lost rather than that the scan was slow.
    static constexpr auto scanTimeout = std::chrono::seconds{8};

    // Ask the firmware to sweep every channel.
    //
    // Refuses rather than queues: a caller that gets `scanInProgress` should
    // show what the last scan found, not stack up requests behind a sweep that
    // is already covering the same air.
    [[nodiscard]] Result startScan() {
        if(!chipUp()) { return std::unexpected{ConfigError::radioNotReady}; }
        if(scanning_) { return std::unexpected{ConfigError::scanInProgress}; }

        std::array<std::byte, Kvasir::CYW43::escan::requestSize> request{};
        Kvasir::CYW43::buildEscanRequest(
          std::span<std::byte, Kvasir::CYW43::escan::requestSize>{request},
          ++scanSyncId_);
        // Interface 0 even in access-point mode: the scan belongs to the
        // radio, not to the BSS being served on bsscfg 1.
        if(!ll.iovar("escan", std::span<std::byte const>{request})) {
            ++health_.scanFailures;
            UC_LOG_W("cyw43: scan request refused by the chip");
            return std::unexpected{ConfigError::radioNotReady};
        }
        // Cleared only once the request is away, so a refused scan leaves the
        // previous results on screen rather than blanking them.
        scanCount_    = 0;
        scanHeard_    = 0;
        scanHidden_   = 0;
        scanning_     = true;
        scanDeadline_ = Clock::now() + scanTimeout;
        UC_LOG_D("cyw43: scanning");
        return {};
    }

    [[nodiscard]] bool scanning() const { return scanning_; }

    // How many access points were heard, before deduplication by name, and how
    // many of those declined to give a name.
    //
    // Both are reported to the user because the bare count misleads: where the
    // only 2.4 GHz network in range is the one already joined, on three
    // channels, next to several access points that suppress their SSID,
    // "1 network" is the correct answer and reads as a failure.
    // "1 network, 21 access points heard, 3 unnamed" is the same
    // answer and reads as the truth.
    [[nodiscard]] std::uint16_t scanHeard() const { return scanHeard_; }

    [[nodiscard]] std::uint16_t scanHidden() const { return scanHidden_; }

    // Bumped every time a sweep finishes. It exists so a client can tell that
    // the table has been REPLACED without having to catch the radio in the act
    // of scanning.
    //
    // The portal's page originally watched `scanning()` for a 1 -> 0 edge and
    // reloaded on it, which is wrong for a reason that only shows up on real
    // air: a sweep here takes about a second and the page polls every 1.5, so
    // the poll frequently never observes `scanning == true` at all. The edge is
    // missed, no reload happens, and the network list stays stale while the
    // counters beside it update - which is exactly as confusing as it sounds.
    // A generation number cannot be missed, however the two clocks line up.
    [[nodiscard]] std::uint16_t scanGeneration() const { return scanGeneration_; }

    // Whether a scan has ever completed this boot - so a caller can start one
    // by itself the first time somebody asks to see the list, rather than
    // showing an empty table and waiting to be told to scan. When the last one
    // ended is set, not the generation being non-zero: that count is 16 bits
    // and back at 0 after 65,536 sweeps, which read as "never scanned".
    [[nodiscard]] bool scannedOnce() const { return scanCompletedAt_.set(); }

    // What the last completed - or still running - scan has found so far.
    // Ordered strongest first, so a page can simply take them in order.
    [[nodiscard]] std::span<ScanResult const> scanResults() const {
        return std::span<ScanResult const>{scanTable_.data(), scanCount_};
    }

    // When the last scan finished; not set while none has.
    [[nodiscard]] Kvasir::Net::Instant<Clock> scanCompletedAt() const { return scanCompletedAt_; }

    // LED (WL_GPIO0 on the wifi chip)
    void led(bool on) { ledWanted = on; }

private:
    // ----- scan bookkeeping --------------------------------------------------
    std::array<ScanResult, maxScanResults> scanTable_{};
    std::size_t                            scanCount_{0};
    std::uint16_t                          scanHeard_{0};
    std::uint16_t                          scanHidden_{0};
    std::uint16_t                          scanGeneration_{0};
    bool                                   scanning_{false};
    typename Clock::time_point             scanDeadline_{};
    Kvasir::Net::Instant<Clock>            scanCompletedAt_{};
    std::uint16_t                          scanSyncId_{0};

    // Whether the chip has finished bring-up. Everything from `idle` onwards
    // qualifies, whichever role is running - the states before it are firmware
    // download and configuration, where an ioctl either fails or, worse,
    // succeeds and disturbs the sequence.
    [[nodiscard]] bool chipUp() const {
        return s == State::idle || isStationState(s) || isApState(s);
    }

    // One result into the table.
    //
    // Deduplicated by NAME, not by BSSID, and that is the point: a network with
    // three access points is one choice to a person and three rows to the
    // radio. The strongest signal wins, so the row also names the AP that would
    // actually be joined.
    void recordScanResult(ScanResult const& found) {
        for(std::size_t i = 0; i < scanCount_; ++i) {
            if(scanTable_[i].name() == found.name()) {
                if(found.rssi > scanTable_[i].rssi) { scanTable_[i] = found; }
                return;
            }
        }
        if(scanCount_ < scanTable_.size()) {
            scanTable_[scanCount_++] = found;
        } else {
            // Full: replace the weakest, but only if this one beats it. A table
            // that simply refused everything after sixteen would be whichever
            // networks answered first rather than the ones worth showing.
            std::size_t weakest = 0;
            for(std::size_t i = 1; i < scanCount_; ++i) {
                if(scanTable_[i].rssi < scanTable_[weakest].rssi) { weakest = i; }
            }
            if(found.rssi > scanTable_[weakest].rssi) { scanTable_[weakest] = found; }
        }
    }

    void finishScan(typename Clock::time_point now) {
        if(!scanning_) { return; }
        scanning_        = false;
        scanCompletedAt_ = now;
        ++scanGeneration_;
        // Strongest first, so every caller does not have to sort it again.
        std::sort(scanTable_.begin(),
                  scanTable_.begin() + static_cast<std::ptrdiff_t>(scanCount_),
                  [](ScanResult const& a, ScanResult const& b) { return a.rssi > b.rssi; });
        UC_LOG_D("cyw43: scan found {} networks ({} heard, {} unnamed)",
                 scanCount_,
                 scanHeard_,
                 scanHidden_);
    }

    bool ledWanted{false};
    bool ledActual{false};

    // Entering a state without a dwell time clears any pending deadline, so a
    // state that waits on `now >= deadline` never inherits a stale one.
    void to(State next) {
        s        = next;
        deadline = Clock::now();
    }

    void to(State                     next,
            std::chrono::milliseconds wait) {
        s        = next;
        deadline = Clock::now() + wait;
    }

    // Restart the chip: power-cycle and re-download the firmware.
    //
    // Now counted and BACKED OFF. This used to drop straight into powerOff,
    // which immediately re-powers - so a chip failing consistently at, say,
    // clmCheck re-downloaded 230 KB of firmware every few seconds for ever,
    // with nothing recording that it was happening. That is precisely the
    // "no loop may re-arm itself without a deadline or an attempt cap"
    // invariant this project states, violated at the top level.
    //
    // The backoff is on CONSECUTIVE restarts: one restart that then reaches
    // `run` costs nothing, while a chip stuck in a loop is retried ever more
    // slowly up to RestartBackoffMax instead of burning the bus flat out.
    //
    // It was once counted but never waited: restart() handed it to powerOff
    // as a deadline, and powerOff replaced that with its own 20 ms at
    // once, so every restart came back after 20 + 250 ms however often it
    // repeated (test_cyw43_restart showed it, on a model of the chip). The wait
    // is now the chip's time off: nothing extra for the first restart, then
    // 200 ms, 400, 800, ... up to the cap for each one that follows before the
    // chip came up again; restart_backoffs counts those.
    static constexpr auto powerOffTime      = std::chrono::milliseconds{20};
    static constexpr auto restartBackoffMin = std::chrono::milliseconds{200};
    static constexpr auto restartBackoffMax = std::chrono::milliseconds{10000};

    void restart() {
        ++health_.chipRestarts;
        ready_      = false;
        joinRetries = 0;   // they are counted towards a restart
        oldJoin_    = OldJoin::none;
        ll.resetState();
        health_.stageLost += static_cast<std::uint32_t>(txStage.clear());
        // A sweep in flight is over: the chip that was going to complete it is
        // about to be power-cycled. Ending it here rather than waiting out
        // ScanTimeout is what stops a role switch - which restarts the chip -
        // from leaving `scanning()` stuck on for eight seconds afterwards. The
        // RESULTS are kept: they were true a moment ago and are still the best
        // thing to show a person while the radio comes back.
        if(scanning_) { finishScan(Clock::now()); }
        // This restart's wait, as powerOff's deadline; the next one waits
        // longer unless the chip comes up in between (noteProgress).
        auto const backoff = restartBackoff_;
        if(backoff > std::chrono::milliseconds{0}) { ++health_.restartBackoffs; }
        UC_LOG_W("cyw43: restart (#{}, retry in {})",
                 health_.chipRestarts,
                 std::max(powerOffTime, backoff));
        to(State::powerOff, backoff);
        restartBackoff_ = backoff == std::chrono::milliseconds{0}
                          ? restartBackoffMin
                          : Kvasir::doubledUpTo(backoff, restartBackoffMax);
    }

    // Called once the chip is genuinely up - a station associated, an access
    // point serving - so an isolated hiccup does not leave the next restart
    // needlessly slow.
    void noteProgress() { restartBackoff_ = std::chrono::milliseconds{0}; }

    // What the next restart() adds to the chip's time off: nothing until a
    // restart follows another without the chip coming up in between.
    std::chrono::milliseconds restartBackoff_{0};

    static constexpr std::size_t dlBlock         = Kvasir::CYW43::backplaneMaxBlock;
    static constexpr std::size_t dlBlocksPerPoll = 32;   // 2 KB per poll()

    // one chunked download step; returns true when the whole span is written
    bool downloadStep(std::uint32_t                 dest,
                      std::span<std::uint8_t const> data,
                      std::size_t                   paddedLen) {
        for(std::size_t block = 0; block < dlBlocksPerPoll && dlOffset < paddedLen; ++block) {
            std::size_t const wanted = std::min(dlBlock, paddedLen - dlOffset);
            // The image is padded up to a block boundary; the pad bytes past
            // data.size() are don't-care, so a short tail is copied into a zero
            // block rather than read past the end of the image.
            std::array<std::uint8_t, dlBlock> padded{};
            std::span<std::uint8_t const>     source;
            if(dlOffset + wanted <= data.size()) {
                source = data.subspan(dlOffset, wanted);
            } else {
                std::size_t const valid = data.size() > dlOffset ? data.size() - dlOffset : 0;
                std::ranges::copy(data.subspan(dlOffset, valid), padded.begin());
                source = std::span<std::uint8_t const>{padded}.first(wanted);
            }
            if(!ll.downloadBlock(static_cast<std::uint32_t>(dest + dlOffset), source)) {
                // Counted, or only chip_restarts would say it happened.
                ++health_.fwDownloadRetries;
                restart();
                return false;
            }
            dlOffset += wanted;
        }
        return dlOffset >= paddedLen;
    }

    // =======================================================================
    // main pump - call this regularly from the application loop
    // =======================================================================
public:
    // =======================================================================
    // The pump. Call this from the application loop as often as possible: it
    // drives bring-up, the join state machine, the receive path and every
    // stack timer.
    // =======================================================================
    // What one poll() may spend before returning to the application.
    //
    // A single bring-up state can issue a table of ioctls, each up to 100 ms
    // to send plus 500 ms to answer - `misc` alone issues eight, i.e. ~4.8 s
    // inside ONE poll() in the worst case. Everything else in the system dies
    // with it: the application's watchdog, every TCP timer, every other
    // peripheral's timeout. States that issue tables now check this and
    // resume on the next tick instead.
    static constexpr auto pollBudget = std::chrono::milliseconds{50};

    [[nodiscard]] bool budgetSpent() const { return Clock::now() >= pollDeadline_; }

    // noinline: the application calls this once a pass from code in flash (net/Hot.hpp)
    [[NET_HOT,
      gnu::noinline]] void
    poll() {
        auto const now = Clock::now();
        pollDeadline_  = now + pollBudget;

        // A sweep whose completion event never arrived. Ending it here rather
        // than leaving `scanning()` stuck on is what keeps a lost event from
        // making the scan button dead for the rest of the boot - and counting
        // it is what keeps that from being invisible when it happens.
        if(scanning_ && now >= scanDeadline_) {
            ++health_.scanTimeouts;
            UC_LOG_W("cyw43: scan timed out with {} networks found", scanCount_);
            finishScan(now);
        }

        // A role change requested from the network waits here, so the reply
        // that announced it has left before the radio goes down under it.
        if constexpr(stationRole && apRole) {
            if(pendingRole_ && now >= roleSwitchAt_) {
                Mode const next = *pendingRole_;
                pendingRole_.reset();
                UC_LOG_D("cyw43: switching to {}",
                         std::string_view{next == Mode::accessPoint ? "access point" : "station"});
                switchRole(next);
                return;
            }
        }
        // As a role change: the reply first. A station that has left the network on its own meanwhile (a lost link, a
        // restart, disconnect()) has nothing to leave any more; its next join takes what connect() was given.
        if constexpr(stationRole) {
            if(s != State::run) {
                rejoinAt_.reset();
            } else if(rejoinAt_ && now >= *rejoinAt_) {
                ready_ = false;
                if(joined_.ssidView() != sta_.ssidView()) { forgetAddressing(); }
                to(State::joinCfg);
            }
        }

        // Dispatch on which phase the state belongs to.
        //
        // One 570-line switch became three functions that each fit on a
        // screen, and the role guards moved here from nine separate `if
        // constexpr` blocks inside the cases - so a compiled-out role now
        // costs one guard instead of nine, and the states themselves read
        // without them.
        if(isStationState(s)) {
            if constexpr(stationRole) { pollStation(now); }
        } else if(isApState(s)) {
            if constexpr(apRole) { pollAp(now); }
        } else {
            pollBringup(now);
        }
        if(!ready_) { watchChip(now); }   // a link that is up: serviceLink, every few milliseconds
    }

    static constexpr bool isStationState(State st) {
        return st == State::joinCfg || st == State::pmkDelay || st == State::joinSsid
            || st == State::joinWait || st == State::run;
    }

    static constexpr bool isApState(State st) {
        return st == State::apCfg || st == State::apPmk || st == State::apStart
            || st == State::apRun;
    }

    // ---- a chip that says nothing any more --------------------------------
    //
    // A join given to such a chip looks like a join to a network that is not there: no event, 8 s, the next attempt.
    // What tells the two apart is a question. A chip that is up and has sent nothing for askAfter is asked one: its
    // address, a reading that sets nothing. Ll counts what stays unanswered, this question and every ioctl of a
    // preparation, and says when the chip is silent (Ll::silent): two in a row, a second of the caller's time in all.
    //
    // Without credit it cannot be asked. Then the bound is transmit's: a chip that grants none for txStallTimeout
    // more, and says nothing meanwhile, is as silent.
    //
    // restart() has the rest: the first at once, each one that follows before the chip came up later than the one
    // before, up to restartBackoffMax, for as long as it takes.
    static constexpr auto askAfter = std::chrono::milliseconds{2000};

    typename Clock::time_point quietSince_{};

    void watchChip(typename Clock::time_point now) {
        bool silent = false;
        if(ll.heard_ || !chipUp()) {
            ll.heard_   = false;
            quietSince_ = now;
        } else if(now - quietSince_ >= askAfter) {
            if(ll.haveTxCredit()) {
                std::array<std::uint8_t, 6> address{};
                (void)ll.getIovar("cur_etheraddr", address);
            } else {
                silent = now - quietSince_ >= askAfter + txStallTimeout;
            }
        }
        if(!silent && !ll.silent()) { return; }
        ++health_.silentRestarts;
        UC_LOG_W("cyw43: the chip answers nothing and sends nothing - restarting it");
        restart();
    }

    // ---- patterns the bring-up sequence repeats ---------------------------

    // "Wait for a bit in a chip register, or give up and start over."
    //
    // Three states did this with the same six lines and only the register, the
    // mask and the message differing, which made the differences hard to see
    // and the sameness easy to break.
    void awaitReady(bool  ready,
                    State next,
                    // Only read by the log macro, which compiles away in a
                    // build without logging.
                    [[maybe_unused]] std::string_view what) {
        if(ready) {
            to(next);
        } else if(Clock::now() >= deadline) {
            UC_LOG_W("cyw43: {} timeout", what);
            restart();
        }
    }

    // "Sit here until the deadline, then move on." The chip needs settling
    // time after several of the configuration steps; the wait is the point.
    void settleUntil(typename Clock::time_point when,
                     State                      next) {
        if(Clock::now() >= when) { to(next); }
    }

    // Write the WPA2 pre-shared key for one interface. Station and access
    // point set the same 68-byte structure on different bsscfg indices.
    void writePmk(std::uint32_t itf) {
        namespace C        = Kvasir::CYW43;
        auto const key     = passphrase();
        auto const request = ll.ioctlBytes(68);
        std::ranges::fill(request, std::uint8_t{0});
        C::storeLe(request.data(), static_cast<std::uint16_t>(key.size()));
        C::storeLe(request.data() + 2, std::uint16_t{1});
        std::ranges::transform(key, request.begin() + 4, [](char character) {
            return static_cast<std::uint8_t>(character);
        });
        ll.doIoctl(C::IoctlKind::set, C::Wlc::setWsecPmk, 68, itf);
    }

    // Everything a link does once it is up, whichever role it is. `run` and
    // `apRun` had this body twice; only the station's rejoin check differs,
    // and that stays in `run` where it belongs.
    [[NET_HOT]] void serviceLink(typename Clock::time_point now) {
        pumpRx(now, true);
        drainTx();
        syncLed();
        stack.serviceFast(now);
        if(now >= slowServiceAt) {
            slowServiceAt = now + std::chrono::milliseconds{4};
            stack.serviceSlow(now);
            // A station whose frames go out and nothing comes in, its access point's network asked and silent
            // (Net/LinkSilence.hpp; counted by the stack): an association the access point dropped without a word.
            // The chip restarts and rejoins.
            if(stack.silentLinkRestart()) {
                UC_LOG_W("cyw43: nothing received - restarting the chip");
                restart();
            }
            // A station whose requests for an address nobody answers (NetStack::dhcpSilence). It is associated and
            // its own frames arrive, or the silent-link check above had spoken - what may not be arriving is
            // broadcast, which is how the replies come. The association is made anew, and the stack told when it
            // stands (attachedAgain); on a network without a server that is one join per window, the window
            // grown to 8 x.
            if(s == State::run && stack.dhcpSilence(now)) {
                ++health_.dhcpSilenceRejoins;
                UC_LOG_W("cyw43: associated and no DHCP reply - joining again");
                pendRejoin = true;
            }
            watchChip(now);
        }
    }

    // Power-on to a configured, idle chip: strap, bus, firmware, CLM, MAC,
    // country, event mask. Ends in `idle`, where the role is chosen.
    void pollBringup(typename Clock::time_point now) {
        namespace C = Kvasir::CYW43;
        using Core  = typename Ll::Core;
        switch(s) {
        case State::powerOff:
            apply(clear(Pwr{}));   // WL_REG_ON low - chip powered down
            // DATA is the gSPI/SDIO mode strap: it must be LOW on the
            // WL_REG_ON rising edge (the chip pulls it up internally, so the
            // pad pull-down does not win)
            if constexpr(requires { Spi::holdDataLow(); }) { Spi::holdDataLow(); }
            // Off for the 20 ms the chip needs, or longer: a repeated restart
            // entered this state with its backoff as the deadline.
            to(
              State::powerUp,
              std::max(powerOffTime, std::chrono::ceil<std::chrono::milliseconds>(deadline - now)));
            break;

        case State::powerUp:
            if(now >= deadline) {
                apply(set(Pwr{}));
                startupT0 = now;
                attempts  = 0;
                to(State::testPattern, std::chrono::milliseconds{250});
            }
            break;

        case State::testPattern:
            if(now >= deadline) {
                auto const v = ll.readTestRegSwap();
                if(v == C::testPattern) {
                    UC_LOG_D("cyw43: chip is up (test pattern ok)");
                    // strap done - the line becomes the host-wake IRQ input
                    if constexpr(requires { Spi::releaseData(); }) { Spi::releaseData(); }
                    to(State::busCfg);
                } else if(++attempts > 50) {
                    UC_LOG_E("cyw43: no response from chip ({:#x})", v);
                    to(State::fail, std::chrono::milliseconds{1000});
                } else {
                    deadline = now + std::chrono::milliseconds{1};
                }
            }
            break;

        case State::busCfg:
            {
                // switch to 32-bit little-endian mode, high speed, IRQ on DATA
                std::uint32_t const cfg = C::busWordLength32 | C::busEndianBig | C::busHighSpeed
                                        | C::busIntPolHigh | C::busWakeUp | (0x4U << 8)
                                        | (0x2U << 16);
                ll.writeRegSwap(C::GspiReg::busControl, cfg);
                ll.template writeReg<std::uint8_t>(C::Func::bus,
                                                   C::GspiReg::respDelayF1,
                                                   C::backplaneReadPad);
                ll.template writeReg<std::uint8_t>(C::Func::bus,
                                                   C::GspiReg::interrupt,
                                                   C::intDataUnavailable | C::intCommandError
                                                     | C::intDataError | C::intF1Overflow);
                ll.template writeReg<std::uint16_t>(C::Func::bus,
                                                    C::GspiReg::interruptEnable,
                                                    C::intF2F3FifoRdUnder | C::intF2F3FifoWrOver
                                                      | C::intCommandError | C::intDataError
                                                      | C::intF2PacketAvail | C::intF1Overflow);
                ll.template writeReg<std::uint8_t>(C::Func::backplane,
                                                   C::F1Reg::chipClockCsr,
                                                   C::alpAvailReq);
                to(State::alpWait, std::chrono::milliseconds{100});
            }
            break;

        case State::alpWait:
            {
                // ALP is the chip's low-power clock; nothing on the backplane
                // answers until it is running.
                bool const ready
                  = (ll.template readReg<std::uint8_t>(C::Func::backplane, C::F1Reg::chipClockCsr)
                     & C::alpAvail)
                 != 0;
                if(ready) {
                    ll.template writeReg<std::uint8_t>(C::Func::backplane,
                                                       C::F1Reg::chipClockCsr,
                                                       0);
                }
                awaitReady(ready, State::coreInit, "ALP");
            }
            break;

        case State::coreInit:
            if(!ll.disableCore(Core::arm) || !ll.disableCore(Core::socsram)) {
                restart();
                break;
            }
            ll.resetCore(Core::socsram);
            // 4343x: disable remap for SRAM_3
            ll.template writeBackplane<std::uint32_t>(C::socsramBankxIdx, 0x3);
            ll.template writeBackplane<std::uint32_t>(C::socsramBankxPda, 0);
            dlOffset = 0;
            UC_LOG_D("cyw43: downloading firmware ({} bytes)", C::wifiFirmwareBytes);
            to(State::fwDownload);
            break;

        case State::fwDownload:
            if(downloadStep(0x00000000, C::wifiFirmware(), C::alignUp(C::wifiFirmwareBytes, 4))) {
                dlOffset = 0;
                to(State::nvramDownload);
            }
            break;

        case State::nvramDownload:
            {
                std::size_t const padded = C::alignUp(C::wifiNvramBytes, 4);
                if(downloadStep(C::ramSize - 4 - padded, C::wifiNvram(), padded)) {
                    std::uint32_t const words = padded / 4;
                    std::uint32_t const token = ((~words & 0xffffU) << 16) | words;
                    ll.template writeBackplane<std::uint32_t>(C::ramSize - 4, token);
                    to(State::armStart);
                }
            }
            break;

        case State::armStart:
            ll.resetCore(Core::arm);   // start the WLAN ARM core
            if(!ll.coreIsUp(Core::arm)) {
                UC_LOG_W("cyw43: ARM core not up");
                restart();
                break;
            }
            UC_LOG_D("cyw43: firmware started");
            to(State::htWait, std::chrono::milliseconds{1000});
            break;

        case State::htWait:
            // The high-throughput clock, needed before the firmware can talk.
            awaitReady(
              (ll.template readReg<std::uint8_t>(C::Func::backplane, C::F1Reg::chipClockCsr)
               & C::htAvail)
                != 0,
              State::prepF2,
              "HT clock");
            break;

        case State::prepF2:
            ll.template writeBackplane<std::uint32_t>(C::sdioIntHostMask, C::iHmbSwMask);
            ll.template writeReg<std::uint8_t>(C::Func::backplane,
                                               C::F1Reg::f2Watermark,
                                               C::spiF2Watermark);
            to(State::f2Wait, std::chrono::milliseconds{1000});
            break;

        case State::f2Wait:
            // F2 is the data function; the firmware raises this when it is
            // ready to accept frames.
            awaitReady((ll.template readReg<std::uint32_t>(C::Func::bus, C::GspiReg::status)
                        & C::statusF2RxReady)
                         != 0,
                       State::ksoInit,
                       "F2");
            break;

        case State::ksoInit:
            {
                auto const wk
                  = ll.template readReg<std::uint8_t>(C::Func::backplane, C::F1Reg::wakeupCtrl);
                ll.template writeReg<std::uint8_t>(C::Func::backplane,
                                                   C::F1Reg::wakeupCtrl,
                                                   wk | C::wakeTillHtAvail);
                ll.template writeReg<std::uint8_t>(C::Func::bus,
                                                   C::GspiReg::brcmCardCap,
                                                   0x08 /*cmd nodec*/);
                ll.template writeReg<std::uint8_t>(C::Func::backplane,
                                                   C::F1Reg::chipClockCsr,
                                                   C::forceHt);
                auto const sl
                  = ll.template readReg<std::uint8_t>(C::Func::backplane, C::F1Reg::sleepCsr);
                if((sl & C::keepSdioOn) == 0) {
                    ll.template writeReg<std::uint8_t>(C::Func::backplane,
                                                       C::F1Reg::sleepCsr,
                                                       sl | C::keepSdioOn);
                }
                ll.busUp = true;
                // clear pad pulls
                ll.template writeReg<std::uint8_t>(C::Func::backplane, C::F1Reg::pullUp, 0);
                ll.template readReg<std::uint8_t>(C::Func::backplane, C::F1Reg::pullUp);
                // the boot leaves a spurious "data unavailable" interrupt
                auto const irq
                  = ll.template readReg<std::uint16_t>(C::Func::bus, C::GspiReg::interrupt);
                if(irq != 0) {
                    ll.template writeReg<std::uint16_t>(C::Func::bus, C::GspiReg::interrupt, irq);
                }
                dlOffset = 0;
                to(State::clmLoad);
            }
            break;

        case State::clmLoad:
            {
                // one chunk per poll, via the "clmload" iovar
                constexpr std::size_t chunk = 1024;
                std::size_t const     len   = std::min(chunk, C::wifiClmBytes - dlOffset);
                std::uint16_t         flag  = 1 << 12;                 // DLOAD_HANDLER_VER
                if(dlOffset == 0) { flag |= 2; }                       // DL_BEGIN
                if(dlOffset + len >= C::wifiClmBytes) { flag |= 4; }   // DL_END

                auto* b = ll.ioctlBuffer();
                // The command name, including its terminator.
                static constexpr std::string_view clmLoad{"clmload"};
                std::ranges::transform(clmLoad, ll.ioctlBytes(8).begin(), [](char character) {
                    return static_cast<std::uint8_t>(character);
                });
                ll.ioctlBytes(8).back() = 0;
                C::storeLe(b + 8, flag);
                C::storeLe(b + 10, std::uint16_t{2});   // dload type: CLM
                C::storeLe(b + 12, static_cast<std::uint32_t>(len));
                C::storeLe(b + 16, std::uint32_t{0});   // crc
                std::ranges::copy(C::wifiClm().subspan(dlOffset, len),
                                  ll.ioctlBytes(20 + len).begin() + 20);
                if(!ll.doIoctl(C::IoctlKind::set, C::Wlc::setVar, C::alignUp(20 + len, 8))) {
                    restart();
                    break;
                }
                dlOffset += len;
                if(dlOffset >= C::wifiClmBytes) { to(State::clmCheck); }
            }
            break;

        case State::clmCheck:
            {
                std::array<std::uint8_t, 4> status{};
                if(!ll.getIovar("clmload_status", status)) {
                    restart();
                    break;
                }
                if(C::loadLe<std::uint32_t>(status.data()) != 0) {
                    UC_LOG_W("cyw43: CLM load failed");
                    restart();
                    break;
                }
                UC_LOG_D("cyw43: CLM loaded");
                to(State::macSetup);
            }
            break;

        case State::macSetup:
            {
                std::array<std::uint8_t, 6> mac{};
                // the OTP-provisioned address; the NVRAM fallback is the
                // Broadcom default and means "no MAC set"
                static constexpr std::array<std::uint8_t, 6> nvramDefault{0x00,
                                                                          0xA0,
                                                                          0x50,
                                                                          0xb5,
                                                                          0x59,
                                                                          0x5e};
                bool const haveOtp = ll.getIovar("cur_etheraddr", mac) && mac != nvramDefault;
                if(!haveOtp) {
                    auto const cfg = Config::mac;
                    std::ranges::transform(cfg.octets, mac.begin(), [](std::byte octet) {
                        return std::to_integer<std::uint8_t>(octet);
                    });
                    ll.iovar("cur_etheraddr", std::as_bytes(std::span{mac}));
                }
                std::ranges::transform(mac, host.mac.octets.begin(), [](std::uint8_t octet) {
                    return static_cast<std::byte>(octet);
                });
                UC_LOG_D("cyw43: MAC {} (from otp: {})", host.mac.octets, haveOtp);
                to(State::country);
            }
            break;

        case State::country:
            {
                // worldwide, rev -1
                std::array<std::uint8_t, 12> cc{};
                cc[0] = 'X';
                cc[1] = 'X';
                C::storeLe(cc.data() + 4, static_cast<std::uint32_t>(-1));
                cc[8] = 'X';
                cc[9] = 'X';
                ll.iovar("country", std::as_bytes(std::span{cc}));
                to(State::countryWait, std::chrono::milliseconds{50});
            }
            break;

        case State::countryWait: settleUntil(deadline, State::wifiCfg); break;

        case State::wifiCfg:
            ll.setIoctl(C::Wlc::setAntdiv, 0);
            // The chip comes out of firmware start ALREADY UP, and several of
            // the iovars below are only settable while the interface is down -
            // the firmware answers -5 (BCME_NOTDOWN) otherwise. That is the
            // whole reason `apsta` and `ampdu_rx_factor` were rejected on
            // every boot: not unsupported, just asked at the wrong moment.
            // WLC_UP follows a few states later, so down->configure->up is the
            // ordinary sequence; a WLC_DOWN on an already-down interface is
            // harmless.
            ll.doIoctl(C::IoctlKind::set, C::Wlc::down, 0);
            applyIovars(busConfig);
            // the chip needs ~150 ms after power-up before events behave
            to(State::startupWait);
            break;

        case State::startupWait:
            // Measured from power-up, not from entering this state: the chip
            // needs ~150 ms after power before its events behave.
            settleUntil(startupT0 + std::chrono::milliseconds{150}, State::eventMask);
            break;

        case State::eventMask:
            {
                // "bsscfg:event_msgs" <le32 bsscfg idx> <19-byte event bitmap>
                std::array<std::uint8_t, 4 + 19> ev{};
                for(std::size_t i = 4; i < ev.size(); ++i) { ev[i] = 0xff; }
                auto const clr = [&](unsigned bit) {
                    ev[4 + bit / 8] &= static_cast<std::uint8_t>(~(1U << (bit % 8)));
                };
                clr(19);   // roam attempt
                clr(20);   // tx fail
                clr(40);   // radio
                clr(44);   // probe request
                clr(54);   // interface change
                clr(71);   // probe response
                ll.iovar("bsscfg:event_msgs", std::as_bytes(std::span{ev}));
                to(State::eventWait, std::chrono::milliseconds{50});
            }
            break;

        case State::eventWait: settleUntil(deadline, State::up); break;

        case State::up:
            ll.doIoctl(C::IoctlKind::set, C::Wlc::up, 0);
            to(State::upWait, std::chrono::milliseconds{50});
            break;

        case State::upWait: settleUntil(deadline, State::misc); break;

        case State::misc:
            applyIovars(runtimeConfig);
            ll.setIoctl(C::Wlc::setPm, 0);      // powersave off: best latency
            ll.setIoctl(C::Wlc::setGmode, 1);   // auto
            ll.setIoctl(C::Wlc::setBand, 0);    // any
            UC_LOG_D("cyw43: chip ready, waiting for connect()");
            to(State::idle);
            break;

        case State::idle:
            // chip is up; a role begins once the application chose one
            pumpRx(now, false);
            if constexpr(stationRole && apRole) {
                if(mode_ == Mode::accessPoint) {
                    to(State::apCfg);
                } else if(sta_.valid) {
                    to(State::joinCfg);
                }
            } else if constexpr(stationRole) {
                if(sta_.valid) { to(State::joinCfg); }
            } else {
                to(State::apCfg);   // the only role compiled in
            }
            break;

        case State::fail:
            if(now >= deadline) { restart(); }
            break;
        default: break;
        }
    }

    // Station role: key material, association, and the running link.
    void pollStation(typename Clock::time_point now) {
        namespace C = Kvasir::CYW43;
        switch(s) {
        case State::joinCfg:
            {
                // The old association first; then let a teardown settle.
                if(!oldJoinLeft(now) || now < deadline) { break; }
                bool const open = passphrase().empty();
                ll.iovar("ampdu_ba_wsize", 8);
                // wsec: AES for WPA2, 0 for open
                ll.setIoctl(C::Wlc::setWsec, open ? 0 : 4);
                ll.iovar("bsscfg:sup_wpa", 0, open ? 0 : 1);
                ll.iovar("bsscfg:sup_wpa2_eapver", 0, static_cast<std::uint32_t>(-1));
                ll.iovar("bsscfg:sup_wpa_tmo", 0, 2500);
                to(State::pmkDelay, std::chrono::milliseconds{2});
            }
            break;

        case State::pmkDelay:
            // A failed attempt is left at once, not when the next one is due: what the chip still says about it is
            // read before that one begins.
            if(oldJoinLeft(now) && now >= deadline) {
                bool const open = passphrase().empty();
                if(!open) { writePmk(0); }
                ll.setIoctl(C::Wlc::setInfra, 1);
                ll.setIoctl(C::Wlc::setAuth, 0);
                // "mfp" is NOT set here - it is down-only, see BusConfig.
                ll.setIoctl(C::Wlc::setWpaAuth, open ? 0 : C::wpaAuthPskWpa2);
                to(State::joinSsid);
            }
            break;

        case State::joinSsid:
            {
                // As in joinCfg.
                if(!oldJoinLeft(now) || now < deadline) { break; }
                auto const name = ssid();
                UC_LOG_D("cyw43: joining \"{}\"", name);
                joinFlags = passphrase().empty() ? joinKeyed : 0;
                joinError = JoinError::none;
                linkLost  = false;
                // Also clear pendRejoin. It is set by the pskSup timeout, which
                // can fire between attempts (or in apRun, where nothing
                // consumes it) - and a stale one made joinWait fail instantly
                // on entry, burning a retry and a backoff. Six of those force
                // a needless chip restart.
                pendRejoin = false;
                // [le32 length][32 bytes of SSID], zero padded.
                auto const request = ll.ioctlBytes(36);
                std::ranges::fill(request, std::uint8_t{0});
                C::storeLe(request.data(), static_cast<std::uint32_t>(name.size()));
                std::ranges::transform(name.substr(0, 32), request.begin() + 4, [](char character) {
                    return static_cast<std::uint8_t>(character);
                });
                // setSsid IS the join trigger. Refused, no join was started and none will report: the attempt has
                // failed now, not after joinWait's 8 s. Unanswered, the chip may have started one - its events
                // still end the wait. Either is counted by Ll (ioctl_failures, ioctl_timeouts).
                oldJoin_ = OldJoin::held;   // for the join after this one
                if(!ll.doIoctl(C::IoctlKind::set, C::Wlc::setSsid, 36)) {
                    UC_LOG_W("cyw43: join trigger (setSsid) failed");
                    if(ll.lastIoctlStatus_ != 0) { joinError = JoinError::fail; }
                }
                to(State::joinWait, joinTimeout);
            }
            break;

        case State::joinWait:
            pumpRx(now, false);
            if(joinFlags == joinAll) {
                UC_LOG_D("cyw43: associated");
                noteProgress();   // a working link resets the restart backoff
                joinRetries    = 0;
                lastJoinError_ = JoinError::none;
                associated();
                applyIpConfig();
                ready_ = true;
                // The transmit bound is this association's (see txProgressAt_).
                txProgressAt_.clear();
                // A station hears its access point's network: the silent-link watch is on (Net/LinkSilence.hpp).
                stack.watchSilence(true);
                // A (re)association is a NEW station to the access point: its
                // snooping state from before is gone, and the groups whose
                // services hold their sockets across link loss (PTP, the
                // metrics group) are re-joined by nobody. Say them all again.
                // On the first join the list is empty and this is a no-op.
                // An address held already, configured or kept over the
                // loss, is announced with them.
                stack.onLinkUp(now);
                // And a DHCP client on its way to a lease asks now: the wait it is in was the old association's.
                stack.attachedAgain(now);
                roam_.reset();
                // Every event of this pass has been read: the link may have ended again behind the keys.
                if(linkLost) { ++health_.linkLosses; }
                to(State::run);
            } else if(joinError != JoinError::none || pendRejoin || now >= deadline) {
                pendRejoin      = false;
                bool const mute = joinError == JoinError::none;   // deadline, no event at all
                lastJoinError_  = mute ? JoinError::fail : joinError;
                ++joinRetries;
                ++health_.joinRetryCount;
                UC_LOG_W("cyw43: join failed (error {}, timeout {}), retry {}",
                         static_cast<int>(joinError),
                         mute,
                         joinRetries);
                // Repeated failures mean the radio is not going to recover on
                // its own; a full power-cycle re-downloads the firmware and
                // reliably clears a wedged join state machine.
                if(joinRetries >= retriesBeforeReset) {
                    ++health_.joinFailures;
                    UC_LOG_W("cyw43: {} failed joins - restarting chip", joinRetries);
                    joinError = JoinError::none;
                    restart();
                    break;
                }
                // badauth with a wrong passphrase never recovers - back off hard
                auto const wait = joinError == JoinError::badauth ? badAuthBackoff : retryBackoff;
                joinError       = JoinError::none;
                to(State::pmkDelay, wait);   // redo key material + ssid
            }
            break;

        case State::run:
            {
                if(linkLost || pendRejoin) {
                    UC_LOG_E("cyw43: connection lost - rejoining");
                    pendRejoin = false;
                    ready_     = false;
                    roam_.reset();
                    // One that has ended by itself needs no leaving.
                    if(linkLost) { oldJoin_ = OldJoin::none; }
                    // A rejoin issued in the same breath as the deauth races
                    // the chip's own teardown; a short settle avoids it.
                    // The chip keeps its security settings and the key across the loss; for another network, or
                    // another passphrase (configureStation() since the join), they are set anew first.
                    to(joinedAsGiven() ? State::joinSsid : State::joinCfg, linkLossSettle);
                    break;
                }
                serviceLink(now);
                // serviceLink may have restarted the chip (the silent link): then there is no station to speak for.
                if(s == State::run) { serviceRoam(now); }
            }
            break;

        default: break;
        }
    }

    // Access-point role: bsscfg setup, PMK, BSS up, and the running link.
    void pollAp(typename Clock::time_point now) {
        namespace C = Kvasir::CYW43;
        switch(s) {
        case State::apCfg:
            {
                bool const open = passphrase().empty();
                ll.iovar("ampdu_ba_wsize", 2);
                // bsscfg:ssid carries [le32 bsscfg-index][le32 len][32B ssid]
                std::array<std::uint8_t, 40> cfgSsid{};
                C::storeLe(cfgSsid.data(), apItf);
                C::storeLe(cfgSsid.data() + 4, static_cast<std::uint32_t>(ssid().size()));
                std::ranges::transform(ssid(), cfgSsid.begin() + 8, [](char character) {
                    return static_cast<std::uint8_t>(character);
                });
                ll.iovar("bsscfg:ssid", std::as_bytes(std::span{cfgSsid}));
                ll.setIoctl(C::Wlc::setChannel, apChannel_);
                ll.iovar("bsscfg:wsec", apItf, open ? 0 : 4);   // AES for WPA2
                ll.iovarOn(apItf, "mfp", 0);
                ll.iovar("bsscfg:wpa_auth", apItf, open ? 0 : 0x84);   // WPA|WPA2 PSK
                // the radio needs a moment before it accepts the PMK
                to(State::apPmk, std::chrono::milliseconds{3});
            }
            break;

        case State::apPmk:
            if(now >= deadline) {
                if(!passphrase().empty()) { writePmk(apItf); }
                ll.setIoctlOn(apItf, C::Wlc::setGmode, 1);
                ll.iovarOn(apItf, "2g_mrate", 22);   // multicast tx rate 11 Mbit
                ll.setIoctlOn(apItf, C::Wlc::setDtim, 1);
                // The BSS-up result is the ONE answer that says whether the
                // access point exists. It used to be discarded, and apStart
                // then declared success after a fixed 100 ms wait no matter
                // what - so a BSS that failed to come up was indistinguishable
                // from one that did, and the device reported `serving` while
                // serving nothing, permanently.
                if(!ll.iovar("bss", apItf, 1)) {
                    ++health_.apStartFailures;
                    UC_LOG_W("cyw43: AP bss-up rejected - restarting");
                    restart();
                    break;
                }
                apUpAt_   = now;
                apPollAt_ = now + apUpFirstPoll;
                to(State::apStart, apUpTimeout);
            }
            break;

        case State::apStart:
            pumpRx(now, false);
            {
                // Confirm the BSS is actually up before announcing it - and
                // WAIT for it rather than sampling once.
                //
                // Both halves matter. A transport failure or a value of 0 is
                // the "serving nothing, permanently" outcome apPmk's comment
                // describes, so neither may be waited out for ever. But the
                // BSS does not come up instantly either, and checking once at
                // a fixed 100 ms turns "not up YET" into "will never be up":
                // that single-sample version restarted the chip about every
                // 1.8 seconds, for ever, and the access point never had a
                // chance to appear. Measured on hardware, the BSS reads up
                // around 350 ms after `bss 1`, which is why 100 ms found it
                // down every time and why the budget below is seconds rather
                // than milliseconds.
                //
                // Polled on an interval, not every pass: each readback is a
                // blocking ioctl over the bus.
                bool up = false;
                if(now >= apPollAt_) {
                    apPollAt_ = now + apUpPollInterval;
                    std::array<std::uint8_t, 4> bssState{};
                    if(!ll.getIovarFor("bss", apItf, bssState)) {
                        ++health_.apStartFailures;
                        UC_LOG_W("cyw43: AP never came up (bss readback failed) - restarting");
                        restart();
                        break;
                    }
                    up = C::loadLe<std::uint32_t>(bssState.data()) != 0;
                }
                if(!up) {
                    if(now >= deadline) {
                        ++health_.apStartFailures;
                        UC_LOG_W("cyw43: AP never came up (bss still down after {}) - restarting",
                                 apUpTimeout);
                        restart();
                    }
                    break;
                }
                UC_LOG_D("cyw43: AP bss up after {}",
                         std::chrono::duration_cast<std::chrono::milliseconds>(now - apUpAt_));
                host.ip          = apIp_;
                host.subnet      = apMask_;
                host.gateway     = Kvasir::Net::Gateway{apIp_};
                host.v6LinkLocal = Kvasir::Net::linkLocalFromMac(host.mac);
                if(!apV6_.isUnspecified()) {
                    // our own address out of the prefix we hand to stations;
                    // its solicited-node group is the address's
                    // (Ipv6Layer::isForUs, forEachV6ListenedGroup), reported
                    // below with the others
                    // Statically configured, so it never expires and never
                    // undergoes DAD: this is the AP's own address, not one
                    // autoconfigured from somebody else's advertisement.
                    (void)host.setStaticV6Address(apV6_);

                    // And the on-link prefix for that address.
                    //
                    // `v6Prefix` is otherwise written in exactly one place -
                    // SLAAC, from a RECEIVED Router Advertisement - and an
                    // access point sends them instead of receiving them, so it
                    // stayed zero. The effect was invisible until a station
                    // used a global source address: the request was accepted,
                    // the reply was built, and then `onLink()` compared the
                    // station's /64 against a zero prefix, decided it was off
                    // link, and looked for a router that does not exist. Every
                    // reply to a global address was dropped on the way out
                    // while link-local, NDP, RA and DHCPv6 all worked, because
                    // those short-circuit `onLink()`.
                    //
                    // We are the router for this prefix, so `v6Router` stays
                    // unspecified: everything we serve is directly on link.
                    host.v6Prefix = apV6_;
                    for(std::size_t i = 8; i < host.v6Prefix.bytes.size(); ++i) {
                        host.v6Prefix.bytes[i] = std::byte{0};
                    }
                }
                stack.dhcpClient.enabled = false;   // we ARE the server here
                stack.dhcpv6.enabled     = false;
                dataItf_                 = apItf;
                ready_                   = true;
                // The transmit bound is this access point's (see txProgressAt_).
                txProgressAt_.clear();
                // An access point no station talks to is silent by nature: no silent-link watch (Net/LinkSilence.hpp).
                stack.watchSilence(false);
                // Same as the station's rejoin: a BSS that went down and came
                // back serves clients whose memberships it no longer knows,
                // and the address is announced to them.
                stack.onLinkUp(now);
                UC_LOG_D("cyw43: AP \"{}\" up on channel {} ({})", ssid(), apChannel_, host.ip);
                noteProgress();   // a serving access point is a chip that came up
                to(State::apRun);
            }
            break;

        case State::apRun:
            // like run, minus the station rejoin logic: deauth events here
            // just mean a client left (onEvent)
            serviceLink(now);
            break;

        default: break;
        }
    }

private:
    void applyIpConfig() {
        if constexpr(!hasDhcp) {
            host.ip      = Config::ipConfig.ownIp;
            host.gateway = Config::ipConfig.gateway;
            host.subnet  = Config::ipConfig.subnetMask;
        }
    }

    // Bus data lands at this offset inside a pool slot, leaving the SDPCM/BDC
    // headers in front of the Ethernet frame and enough headroom to echo a
    // received datagram straight back out.
    static constexpr std::size_t rxBusOffset = 32;

    // drain every pending chip packet (bounded), dispatching data frames into
    // the protocol stack
    [[NET_HOT]] void pumpRx(typename Clock::time_point now,
                            bool                       dispatchData) {
        // No rx_stall fault point here, and that is a MEASURED decision, not
        // an omission: skipping this pump does not stall receive on this
        // chip, because the low-level layer dispatches data frames through
        // on_data() whenever anything else touches the bus - an ioctl wait,
        // the TX path. On hardware the skip fired 20318 times while
        // frames_received climbed and an echo completed mid-"stall". The
        // fault that genuinely starves this driver is the credit one in
        // drainTx.
        auto const budget = now + std::chrono::milliseconds{2};
        while(Clock::now() < budget) {
            // read the bus frame straight into a pool packet so a UDP payload
            // reaches the application without ever being copied
            Kvasir::Net::Packet<Traits> pkt
              = host.pool != nullptr
                ? host.pool->allocate(Kvasir::Net::PacketPool<Traits>::slotSize - rxBusOffset,
                                      rxBusOffset)
                : Kvasir::Net::Packet<Traits>{};
            std::span<std::uint8_t> ext{};
            if(pkt) {
                auto const st = pkt.data();
                ext           = {reinterpret_cast<std::uint8_t*>(st.data()), st.size()};
            }
            auto const rx = ll.pollPacket(ext);
            using Kind    = Kvasir::CYW43::RxPacket::Kind;
            if(rx.kind == Kind::none) { break; }
            if(rx.kind == Kind::event) {
                onEvent(rx.event);
            } else if(rx.kind == Kind::data && faults().fire(Kvasir::Net::FaultKind::rxDrop)) {
                // Fault injection: the frame was read off the bus and then
                // lost, as if the air had eaten the other direction - the
                // peer's retransmission is what recovers it.
                ++health_.injectedDrops;
            } else if(rx.kind == Kind::data && dispatchData && rx.itf == dataItf_) {
                if(pkt) {
                    auto const off = static_cast<std::size_t>(
                      rx.payload.data() - reinterpret_cast<std::uint8_t*>(pkt.data().data()));
                    pkt.remove_prefix(off);
                    pkt.shrink(rx.payload.size());
                    stack.onFrame(std::move(pkt), Clock::now());
                } else {
                    stack.onFrame(std::as_writable_bytes(rx.payload), Clock::now());
                }
            }
        }
    }

    // Bound on how long transmit may make no progress at all.
    //
    // `sendEthernet` returning false is ordinary backpressure - the firmware
    // has not granted bus credit yet - and the old code simply retried it
    // "next poll", for ever. But credit is reopened by an INBOUND SDPCM frame,
    // so if the firmware asserts flow control and then goes quiet (a deauth
    // storm, a lost RX, a wedged firmware), that condition never clears:
    // transmit dies silently, the staging ring fills, and every layer above
    // sees a link that is up and passes nothing. No deadline, no counter, no
    // recovery - the same shape as the W5500's unbounded SEND_OK wait, which
    // is the bug that started this project's whole bulletproofing effort.
    //
    // Two seconds is far longer than any legitimate credit pause (the firmware
    // grants credit per frame, in milliseconds) and short enough that a wedged
    // radio comes back on its own.
    static constexpr auto txStallTimeout = std::chrono::milliseconds{2000};

    // Fault injection (send_ok_lost): drainStaged withholds the credit - the
    // radio's lost completion - until the bound answers, and that proves the
    // restart-and-rejoin recovery, which had never once run on hardware. (An
    // rx_stall in pumpRx cannot do this: on_data() keeps receive alive through
    // every other bus access - measured, see pumpRx.)
    [[NET_HOT]] void drainTx() {
        auto const drained = Kvasir::CYW43::drainStaged(
          txStage,
          // zero-copy: the bus headers land in the packet's headroom
          [&](Kvasir::Net::Packet<Traits>& frame) { return ll.sendEthernet(dataItf_, frame); },
          faults(),
          txProgressAt_,
          Clock::now(),
          txStallTimeout);
        if(drained == Kvasir::CYW43::TxDrain::stalled) {
            ++health_.txCreditStalls;
            UC_LOG_W("cyw43: TX made no progress for over {} - restarting the chip",
                     txStallTimeout);
            restart();
        }
    }

    // When transmit last made progress (drainStaged); not set until frames first waited. It belongs to one link:
    // cleared where a link comes up - a station associated, an access point serving - so the bound counts only time
    // the chip withheld credit from a link that was up. Kept from the link before, it counted the outage between
    // (a rejoin, a restart, a role switch): a station back after 3 s without its access point, whose first pass
    // found frames waiting and no credit yet, had the chip restarted at once.
    Kvasir::Net::Instant<Clock> txProgressAt_{};
    typename Clock::time_point  pollDeadline_{};

    void syncLed() {
        if(ledWanted != ledActual) {
            // Posted, not waited for: an ioctl's round trip under traffic - 100 ms while the chip grants no credit -
            // held the whole loop up for a lamp. Not taken now: the next pass tries again.
            if(ll.postIovar("gpioout", 1U << 0, ledWanted ? 1U << 0 : 0U)) {
                ledActual = ledWanted;
            }
        }
    }

public:
    // The host tests' way to the event handler and the state of a join (test/net/test_cyw43_events.cpp): one event
    // at a time, in a state the test chooses. Nothing here uses it.
    friend struct Cyw43RawTestAccess;
};

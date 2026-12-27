#pragma once

/// The state machine `Device<>` runs, in one place that knows nothing about the chip.
///
/// `Device<Transport, Clock, Chip, Config, Reset, Gate>` is instantiated once per device, so every
/// line of the engine used to be printed into the image that often: in an image with dozens of
/// devices, about a third of the flash was `Device<>` members and `Bus::turn()` with each
/// device's `turn()` inlined. `--icf=all` is already in the SDK's link flags
/// and folds none of it -- the copies differ by constants and types -- so the only way down is
/// to share by design.
///
/// The state is what makes that possible: of `Device`'s members, the ones below know nothing
/// about the chip. Where the run is (`phase_`, `running_`, `group_`, `step_`, `item_`), what it
/// waits for (`waiting_`, `waitUntil_`, `holdUntil_`), what the bus owes it (`inFlight_`,
/// `submittedAt_`), and what has happened to it so far (`errors_`, `bringUps_`,
/// `consecutiveFailures_`) are the same fields for a thermometer and a display. Only the
/// buffers, the decoded samples and the chip's own functions differ, and those stay in
/// `Device`.
///
/// This is the second stage of sharing the engine; the next one moves the per-chip hooks into one
/// list. Its template parameters are the port and the clock, so a firmware has one of these per
/// bus port however many devices it has.
#include "../Duration.hpp"
#include "EngineFeatures.hpp"
#include "EngineLog.hpp"
#include "Hooks.hpp"
#include "Pending.hpp"
#include "Presence.hpp"
#include "Step.hpp"
#include "kvasir/Util/Backoff.hpp"

#include <atomic>
#include <bit>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <string_view>

namespace Kvasir::Engine::Detail {

/// What became of an on-demand read (`Device::request<G>()` and `answer<G>()`): what a run of
/// the group did for the requests it took on.
enum class Answer : std::uint8_t {
    pending,     ///< no run has ended since the request: not started yet, or on the wire
    ok,          ///< a run after the request delivered a sample
    unchanged,   ///< it ran, and the part had nothing new to say (Outcome::unchanged)
    rejected,    ///< it ran, and decode rejected what came back or its retries ran out
    failed,      ///< the part or the bus failed the run: a NAK, a bus fault, the in-flight net
};

/// Where a device is with its part, from power-on to running.
enum class Phase : std::uint8_t { reset, resetHeld, settle, run };

/// Which kind of script is on the wire, if any.
enum class Running : std::uint8_t { none, init, read, write, verify };

template<typename Port, typename Clock>
struct DeviceOps;

/// A bus as the engine sees it: buses with the same Request, Result and engine features (an
/// RP2350's I2C0 and I2C1) are one port and share the engine and each chip's code.
template<typename Req, typename Res, EngineFeatures F = EngineFeatures{}>
struct BusPort {
    using Request                            = Req;
    using Result                             = Res;
    static constexpr EngineFeatures features = F;
};

template<typename Bus>
using PortOf = BusPort<typename Bus::Request, typename Bus::Result, featuresOf<Bus>()>;

/// Stand-ins for the state of a feature the port leaves out (EngineFeatures): no bytes.
struct NoOfflineReasons {
    [[nodiscard]] static constexpr bool offline() { return false; }
};

/// Why a switchable part is offline: its bridge is not active (Bridge.hpp) or its
/// Config::enabled() said no. The reasons come and go independently.
struct OfflineReasons {
    // The words first: 12 bytes, not 16.
    std::uint32_t generation{};
    /// `*DeviceOps::enabledGeneration` when `disabled` was last taken from Config::enabled();
    /// `enabledKnown` is false until it has been once.
    std::uint32_t enabledSeen{};
    bool          gateOff{};     ///< offline because the bridge is not active
    bool          disabled{};    ///< offline because Config::enabled() is false
    bool          lostPower{};   ///< reset() done since the part went offline
    bool          enabledKnown{};

    [[nodiscard]] bool offline() const { return gateOff || disabled; }
};

/// The engine's own state: every member of `Device` that does not depend on the chip. `Port`
/// and `Clock` are one type each per firmware, so this exists once however many devices there
/// are.
template<typename Port, typename Clock>
struct EngineState {
    using TimePoint = typename Clock::time_point;
    using PendingT  = Pending<Port, Clock>;

    Phase   phase_{Phase::reset};
    Running running_{Running::none};

    bool up_{false};
    bool acked_{false};   ///< the part acknowledged a transaction since the last start
    bool identified_{false};
    bool waiting_{false};
    bool afterDelay_{false};
    bool inFlight_{false};
    /// The last bring-up failed: back off before the next (EngineFeatures::faultBackoff).
    [[no_unique_address]] IfFeature<Port::features.faultBackoff, bool, 20> initFailed_{};
    /// Back-offs since the last script that completed (or the last ACK, BackoffReset::anyAck): each pause twice
    /// the last (faultBackoff, doubling up to faultBackoffLongest), saturating.
    [[no_unique_address]] IfFeature<Port::features.faultBackoff, std::uint8_t, 24> faultStreak_{};
    bool unidentifiedLogged_{false};
    bool oracleFailed_{false};   ///< this bring-up: an `identity` register did not match

    std::uint8_t group_{};
    std::uint8_t step_{};
    std::uint8_t item_{};
    std::uint8_t consecutiveFailures_{};
    /// Which of its device set's chips this device is (SetOps::indexOf, set by the Bus); 0,
    /// and unused, for a device the table drives.
    std::uint8_t setIndex_{};

    /// The transaction on the wire, or the one about to go.
    Step current_{};

    TimePoint waitUntil_{};
    /// Nothing but the running script until then, after a fault (EngineFeatures::faultBackoff).
    [[no_unique_address]] std::conditional_t<Port::features.faultBackoff, TimePoint, NoStamp>
      holdUntil_{};
    /// When the request on the wire was submitted: the in-flight net measures from it
    /// (EngineFeatures::inFlightNet; nothing without it).
    [[no_unique_address]] std::conditional_t<Port::features.inFlightNet, TimePoint, NoStamp>
      submittedAt_{};

    /// Statistics (EngineFeatures::stats), with turns_: nothing without them.
    [[no_unique_address]] StatCount<Port::features.stats> errors_{};
    std::uint16_t                                         bringUps_{};
    /// Bring-ups setup() turned down.
    [[no_unique_address]] StatCount<Port::features.stats, std::uint16_t> unidentified_{};

    /// The handshake with the bus: the callback handed to it, and what came back.
    PendingT pending_{};

    /// This device's own table (DeviceOps), set by its constructor.
    DeviceOps<Port, Clock> const* dev_{};
    /// Full turns run: what the device costs the loop.
    [[no_unique_address]] StatCount<Port::features.stats> turns_{};

    /// Whether the part is there (Presence.hpp), and why it is offline, if it is.
    /// Nothing for a feature the port leaves out (EngineFeatures): NoPresence answers
    /// "present", NoOfflineReasons "online".
    [[no_unique_address]] std::
      conditional_t<Port::features.presence, Presence<Clock>, NoPresence<Clock>> presence_{};
    [[no_unique_address]] std::
      conditional_t<Port::features.switchable, OfflineReasons, NoOfflineReasons> offline_{};

    /// Resting (Engine::turn): turns before `quietUntil_` are skipped unless `doorbell_`
    /// rang (request, set, period, restart) or the bridge or Config::enabled() changed. The two
    /// flags sit in front of the time point, in the tail of `offline_`'s word: 144 bytes, not 152.
    /// Nothing of the three without resting turns (EngineFeatures::rest).
    [[no_unique_address]] IfFeature<Port::features.rest, bool, 21>              resting_{};
    [[no_unique_address]] IfFeature<Port::features.rest, std::atomic<bool>, 22> doorbell_{};
    [[no_unique_address]] IfFeature<Port::features.rest, TimePoint, 23>         quietUntil_{};

    /// The request on the wire has been out no longer than the device's in-flight timeout:
    /// always, without the in-flight net (whose timeout is then not in the table either).
    template<typename Ops>
    [[nodiscard]] bool withinInFlightNet(TimePoint  now,
                                         Ops const& d) const {
        if constexpr(Port::features.inFlightNet) {
            return now - submittedAt_ <= std::chrono::milliseconds{d.knobs.inFlightTimeoutMs};
        } else {
            return true;
        }
    }

    /// Stamps a submit for the in-flight net; nothing without it (no clock read either).
    void stampSubmit() {
        if constexpr(Port::features.inFlightNet) { submittedAt_ = Clock::now(); }
    }

    /// `*DeviceOps::enabledGeneration` now, 0 without one. Read fresh every time (the
    /// application may step it from an interrupt) and before Config::enabled() is asked.
    [[nodiscard]] std::uint32_t enabledGenerationNow() const {
        auto const generation = dev_->enabledGeneration;
        if(generation == nullptr) { return 0; }
        // acquire: the change the step announces is seen after it
        return generation->load(std::memory_order_acquire);
    }

    /// Config::enabled() is false - asked only when its generation moved since `offline_.disabled`
    /// was taken. @p generation is the one read BEFORE asking: a step that comes while the
    /// function runs then makes the next turn ask again, instead of being taken for this answer.
    [[nodiscard]] bool disabledNow(std::uint32_t generation) const {
        if(dev_->enabled == nullptr) { return false; }
        if(dev_->enabledGeneration != nullptr && offline_.enabledKnown
           && generation == offline_.enabledSeen)
        {
            return offline_.disabled;
        }
        return !dev_->enabled(dev_->enabledArg);
    }

    [[nodiscard]] bool disabledNow() const { return disabledNow(enabledGenerationNow()); }

    /// Records that `offline_.disabled` is Config::enabled()'s answer as of @p generation (read
    /// before it was asked, disabledNow()).
    void noteEnabledSeen(std::uint32_t generation) {
        if(dev_->enabledGeneration != nullptr) {
            offline_.enabledSeen  = generation;
            offline_.enabledKnown = true;
        }
    }
};

/// The half of a read group's slot that does not depend on the chip: where the group is in
/// its cycle, what its last run did, and who is waiting for one. `ReadSlot<G>` adds the
/// buffer, the decoded Sample and the group's Request; the engine only ever needs these, so a
/// group can be walked without knowing its type.
template<typename Clock, EngineFeatures F = EngineFeatures{}>
struct ReadSlotBase {
    using TimePoint = typename Clock::time_point;

    // In order of alignment, the one-byte fields last: 48 bytes (was 64 with the fields in
    // topic order and the period as std::chrono::milliseconds).

    TimePoint due{};

    std::uint32_t seq{};
    std::uint32_t seen{};
    /// Statistics (EngineFeatures::stats): nothing without them.
    [[no_unique_address]] StatCount<F.stats> samples{};
    [[no_unique_address]] StatCount<F.stats> rejected{};

    /// The period the group runs at, from period<G>(ms); the description's `period` until the
    /// application sets one (periodSet). 0 parks the group until request<G>() asks.
    [[no_unique_address]] IfFeature<F.runtimePeriod, Millis32, 10> period{};

    /// Requests made, from any context; the runs take them in order. A run is owed while
    /// `asked` is ahead of `started`, and the requests a run took on are answered with its
    /// outcome when it ends. The rest is the loop's.
    std::atomic<std::uint32_t> asked{0};
    std::uint32_t              started{};
    std::uint32_t              served{};

    /// Bytes the read step transfers, and how much of the buffer decode then sees (the read
    /// lands at an offset). Both are the whole buffer unless prepare() sized the run; the
    /// derived slot sets them, since only it knows how big its buffer is.
    std::uint8_t len{};
    std::uint8_t validBytes{};

    bool current{};   ///< a sample since the last bring-up (valid())
    /// `period` holds what period<G>(ms) set (EngineFeatures::runtimePeriod; nothing without).
    [[no_unique_address]] IfFeature<F.runtimePeriod, bool, 11> periodSet{};
    Answer                                                     last{Answer::pending};
    bool         serving{};   ///< the run on the wire took requests on
    std::uint8_t retries{};
};

/// The half of a write group's slot that does not depend on the chip: which items the chip
/// still owes, which it has been told, and when the group is next written as a whole.
/// `WriteSlot<G>` adds the values, the buffer and the read-back state.
template<typename Clock>
struct WriteSlotBase {
    using TimePoint = typename Clock::time_point;

    /// Every item's dirty bit, set from any context.
    std::atomic<std::uint32_t> dirty{0};
    /// The application has set this group's value, so `initial` is no longer what the group
    /// holds -- even if nothing has reached the chip yet.
    bool owned{};
    /// Items whose value is what the chip holds or is owed, so that set() with that value
    /// again has nothing to send.
    std::uint32_t known{};
    /// Not a statistic only: a verify that has not been written yet waits (Engine::startVerifyGroup).
    std::uint32_t writes{};
    TimePoint     due{};
};

/// Per write group, only when it verifies: what is owed a read-back and when.
template<bool Enable, typename TP>
struct VerifySlot {};

template<typename TP>
struct VerifySlot<true, TP> {
    std::atomic<std::uint32_t> unverified{0};   ///< items written and not yet read back
    TP                         due{};
    std::uint32_t              mismatches{};
    std::uint8_t               tries{};   ///< consecutive rewrites of the same item
    /// "Lost its registers" and "will not hold its value" were logged and no read-back has
    /// matched since: a register that never holds its value says each once, not at every
    /// interval.
    bool lostLogged{};
    bool stuckLogged{};
};

/// A write group's slot when it reads back: the engine's read-back flow works on this,
/// whichever chip and group it is.
template<typename Clock>
struct VerifiedWriteSlotBase : WriteSlotBase<Clock> {
    VerifySlot<true, typename Clock::time_point> verify{};
};

/// What the engine needs of one write group, beside its slot.
struct WriteGroupInfo {
    /// Every item's bit set: what a periodic write re-dirties.
    std::uint32_t allItems{};
    /// The description's `period` in milliseconds; 0 when the group is not written cyclically.
    std::uint32_t periodMs{};
    /// The read-back: how long after a write to look (verifyDelay), how often to look again
    /// (verifyInterval); 0 for none.
    std::uint32_t verifyDelayMs{};
    std::uint32_t verifyIntervalMs{};
    /// The group asks for its registers to be read back after they are written.
    bool verifies{};
    /// It has an `initial`: set at every bring-up unless the application set it.
    bool initial{};
    /// It is a one-shot command (`transient`): never replayed after a bring-up.
    bool transient{};
};

/// What a read-back reads: the register the item was written to and how many bytes.
struct VerifyRead {
    std::uint16_t reg{};
    std::uint8_t  count{};   ///< 0: nothing to read back (a bare pointer set)
    bool          hasRegister{};
};

/// What a read group's decode() made of the bytes, as the engine needs it (DecodeKind, Description.hpp; a retry
/// runs the sequence again after `retryMs`): the sample itself is the chip's business and the trampoline has already
/// stored it.
struct DecodeResult {
    DecodeKind    kind{};
    std::uint32_t retryMs{};
};

/// What the engine needs of one read group of the chip, beside its slot: everything it would
/// otherwise have had to ask the group's type for.
struct ReadGroupInfo {
    /// The description's `period` in milliseconds; 0 when the group is not cyclic.
    std::uint32_t periodMs{};
    /// The group's period depends on its last sample (`periodNow(Sample const&)`), so the next
    /// deadline is measured from the answer rather than advanced on a grid.
    bool dynamicPeriod{};
};

/// What the engine needs of the chip, as constants and function pointers: one `static
/// constexpr` table per `Device` instantiation, in flash, shared by every object of that type.
/// Each pointer's target is a static function of `DeviceCore::ChipHooks` that casts the state back
/// to the device -- so the switch over the chip's groups is written once per chip instead of once
/// per call site per group. The fields come from the one hook list (Hooks.hpp).
template<typename Port, typename Clock>
struct Ops {
    using ReadSlotBaseT = ReadSlotBase<Clock, Port::features>;

    using State     = EngineState<Port, Clock>;
    using TimePoint = typename Clock::time_point;

    // The fields, generated from the one list (Hooks.hpp, which says what each is), in its order: a hook is
    // `Result (*name)(State&, args...)`, a constant `Type name`. The small fields come last, together: between the
    // pointers each would cost three bytes of padding, and 8-byte durations aligned the whole table to 8.
#define KVASIR_ENGINE_OPS_FIELD_HOOK(name, Result, Params, ...) \
    Result (*name)(KVASIR_ENGINE_HOOK_PARAMS Params){};
#define KVASIR_ENGINE_OPS_FIELD_CONST(name, Type) Type name{};
    KVASIR_ENGINE_HOOKS(KVASIR_ENGINE_OPS_FIELD_HOOK,
                        KVASIR_ENGINE_OPS_FIELD_HOOK,
                        KVASIR_ENGINE_OPS_FIELD_HOOK,
                        // one `{}` for all: scalars need it
                        KVASIR_ENGINE_OPS_FIELD_CONST)
#undef KVASIR_ENGINE_OPS_FIELD_HOOK
#undef KVASIR_ENGINE_OPS_FIELD_CONST
};

/// What the engine needs of one device beside its chip and its bus, so that Ops and the chip's
/// code are shared by every device of that chip. A null hook is "none". Many devices have the
/// same values -- the same Config defaults, no gate, no reset line, the application's one shared
/// enable -- so a device refers to its knobs (DeviceOps::knobs) rather than holding a copy, and
/// equal knobs are one object (deviceKnobs): a firmware keeps one per distinct set, not one per
/// device.
template<typename Port, typename Clock>
struct DeviceKnobs {
    using State = EngineState<Port, Clock>;

    /// The gate in front of the part (a switch channel): false means "not yet, try next turn".
    bool (*claimGate)(State&){};
    void (*releaseGate)(State&){};
    // A field of a feature the port leaves out (EngineFeatures) is Absent: no bytes.
    static constexpr bool switchable = Port::features.switchable;

    /// Behind a bridge (Bridge.hpp): its generation (steps on every activation); whether it is
    /// off now is DeviceOps::gateOffline, read every turn.
    [[no_unique_address]] IfFeature<switchable, std::uint32_t (*)(State const&), 5>
      gateGeneration{};
    /// A chip with a reset line of its own.
    void (*resetHold)(){};
    void (*resetRelease)(){};

    [[no_unique_address]] IfFeature<Port::features.presence, PresenceKnobs, 6> presence{};
    /// How long a failed write, read-back or bring-up waits before it is tried again.
    [[no_unique_address]] IfFeature<Port::features.faultBackoff, std::uint32_t, 12>
      faultBackoffMs{};
    /// The ceiling the pause doubles up to while the faults go on.
    [[no_unique_address]] IfFeature<Port::features.faultBackoff, std::uint32_t, 13>
      faultBackoffLongestMs{};
    /// A request the bus never answered: the net under its "exactly one callback".
    [[no_unique_address]] IfFeature<Port::features.inFlightNet, std::uint32_t, 7>
                  inFlightTimeoutMs{};
    std::uint32_t unidentifiedRetryMs{};
    /// Failures in a row past the bring-up that configure the chip again from the start.
    std::uint8_t faultsBeforeReinit{};
    /// How often a decode or a check step may ask for a retry before the sample is rejected,
    /// and how often a read-back mismatch rewrites a register.
    std::uint8_t maxRetries{};
    /// WhileOff::unpowered: brought up from the start after an offline spell.
    [[no_unique_address]] IfFeature<switchable, bool, 8> bridgeUnpowered{};
    [[no_unique_address]] IfFeature<switchable, bool, 9> disabledUnpowered{};
    /// BackoffReset::anyAck: every ACK starts the fault pause over, not only a completed script.
    [[no_unique_address]] IfFeature<Port::features.faultBackoff, bool, 14> faultBackoffOnAck{};
};

/// The one object for knobs @p K: devices with equal knobs refer to the same one.
template<typename Port, typename Clock, DeviceKnobs<Port, Clock> K>
inline constexpr DeviceKnobs<Port, Clock> deviceKnobs = K;

/// What only this device has -- its bus, its address, its enable's argument -- and what every
/// turn reads (the enable and the bridge), kept here rather than one load further in its knobs:
/// in the knobs they cost ~3 % of a 48-device loop (every turn).
template<typename Port, typename Clock>
struct DeviceOps {
    using State                      = EngineState<Port, Clock>;
    static constexpr bool switchable = Port::features.switchable;

    /// The bus the part is on.
    bool (*submit)(typename Port::Request const&){};
    DeviceKnobs<Port, Clock> const& knobs;
    /// Config::enabled(), called with `enabledArg` (one function can serve many devices): a value
    /// the application gives its function to tell the devices apart -- an index, a key packed
    /// into a word. A value, never a pointer.
    [[no_unique_address]] IfFeature<switchable, bool (*)(std::uint32_t), 1> enabled{};
    [[no_unique_address]] IfFeature<switchable, std::uint32_t, 2>           enabledArg{};
    /// Optional: a counter the application steps whenever what `enabled` answers may have
    /// changed - AFTER the change, from an interrupt on this core too. While it has not moved,
    /// the engine takes the last answer (`offline_.disabled`) instead of calling `enabled` -
    /// which it otherwise does every loop turn, resting or not.
    [[no_unique_address]] IfFeature<switchable, std::atomic<std::uint32_t> const*, 3>
      enabledGeneration{};
    /// Behind a bridge (Bridge.hpp): off now.
    [[no_unique_address]] IfFeature<switchable, bool (*)(State const&), 4> gateOffline{};
    std::uint8_t                                                           address{};

    [[nodiscard]] constexpr bool isSwitchable() const {
        if constexpr(switchable) {
            return enabled != nullptr || gateOffline != nullptr;
        } else {
            return false;
        }
    }
};

/// The state machine. Every function here is one copy in the image for the whole firmware:
/// what it needs of the chip comes from `Ops`, what it needs of the run from `EngineState`.
template<typename Port, typename Clock>
struct Engine {
    using State     = EngineState<Port, Clock>;
    using OpsT      = Ops<Port, Clock>;
    using TimePoint = typename Clock::time_point;
    using PendingT  = Pending<Port, Clock>;

    static constexpr EngineFeatures features = Port::features;

    /// The bus bounds a request end to end (queueFeatures.deadlines: a `deadline` on the engine's clock): the engine's
    /// in-flight net is replaced by it outright. The engine stamps the deadline from the
    /// device's in-flight timeout, and the bus guarantees the callback by then - queued: timedOut without going
    /// out; on the wire: stopped - so the request is never forgotten while the bus still holds its buffer.
    static constexpr bool busDeadline = [] {
        if constexpr(features.inFlightNet && requires(typename Port::Request& r) { r.deadline; }) {
            return std::is_same_v<
              std::remove_cvref_t<decltype(std::declval<typename Port::Request&>().deadline)>,
              TimePoint>;
        } else {
            return false;
        }
    }();

    // The register goes out as the request's prefix and the payload straight from where it
    // lives (the group buffer, the running step): nothing is copied to put the two together.
    static_assert(
      requires(typename Port::Request r) {
          r.prefixBytes;
          r.prefix[1];
      } && Port::Request::maxPrefix >= 2,
      "the port's Request needs prefix / prefixBytes with maxPrefix >= 2 (the queued I2C "
      "drivers' I2CRequest, SPI's TransportRequest, FakeBusRequest): the engine sends the "
      "register as the prefix instead of copying it in front of the payload");

    /// `ops` is a device set's compile-time dispatch (SetOps) rather than a chip's table (Ops).
    template<typename O>
    static constexpr bool isSetOps = requires { O::isSetOps; };

    // The chip's constants, from either kind of `ops`: the run-time table (Ops, one per chip,
    // read through a pointer), or a device set's compile-time dispatch (SetOps, a static
    // function per constant that switches on the device's place in the set).
#define KVASIR_ENGINE_CONSTANT(name, Type)                            \
    template<typename O>                                              \
    [[nodiscard]] static Type name##_(O const& ops, State const& e) { \
        if constexpr(isSetOps<O>) {                                   \
            return O::name(e);                                        \
        } else {                                                      \
            static_cast<void>(e);                                     \
            return ops.name;                                          \
        }                                                             \
    }
    KVASIR_ENGINE_HOOKS(KVASIR_ENGINE_HOOK_SKIP,
                        KVASIR_ENGINE_HOOK_SKIP,
                        KVASIR_ENGINE_HOOK_SKIP,
                        KVASIR_ENGINE_CONSTANT)
#undef KVASIR_ENGINE_CONSTANT

    /// A device set none of whose chips reads back (SetOps::verifyNeeded) or has an `initial`
    /// (initialNeeded): those paths fold away, hooks and all, as they did when each chip had
    /// them itself. The table and SelfOps say nothing and keep the run-time check.
    template<typename O>
    static constexpr bool noVerify = [] {
        if constexpr(requires { O::verifyNeeded; }) {
            return !O::verifyNeeded;
        } else {
            return false;
        }
    }();

    template<typename O>
    static constexpr bool noInitial = [] {
        if constexpr(requires { O::initialNeeded; }) {
            return !O::initialNeeded;
        } else {
            return false;
        }
    }();

    /// When the chip's next read-back is due, from its WriteGroupInfo; never for a chip without
    /// one (a set without one folds it to a constant: SetOps::verifyNeeded).
    template<typename O>
    [[nodiscard]] static TimePoint verifyDue_(O const& ops,
                                              State&   e) {
        if constexpr(noVerify<O>) {
            static_cast<void>(ops);
            static_cast<void>(e);
            return TimePoint::max();
        } else {
            TimePoint due = TimePoint::max();
            for(std::uint8_t w = 0; w < static_cast<std::uint8_t>(writes_(ops, e).size()); ++w) {
                auto const& gi = writes_(ops, e)[w];
                if(!gi.verifies) { continue; }
                auto const& s    = ops.verifySlot(e, w);
                bool const  owed = s.verify.unverified.load(std::memory_order_acquire) != 0
                                || gi.verifyIntervalMs != 0;
                if(owed && s.verify.due < due) { due = s.verify.due; }
            }
            return due;
        }
    }

    using ReadSlotBaseT = ReadSlotBase<Clock, Port::features>;

    /// A duration from one of the table's millisecond counts.
    [[nodiscard]] static constexpr std::chrono::milliseconds ms(std::uint32_t count) {
        return std::chrono::milliseconds{count};
    }

    /// A device set with no gated device, or none with a reset line (SetOps::flags): the
    /// engine's path for it is left out, not only skipped.
    template<typename O>
    static consteval bool anyGate_() {
        if constexpr(requires { O::flags; }) {
            return O::flags.anyGate;
        } else {
            return true;   // the table: the gate is looked at at run time
        }
    }

    template<typename O>
    static consteval bool anyReset_() {
        if constexpr(requires { O::flags; }) {
            return O::flags.anyReset;
        } else {
            return true;
        }
    }

    template<typename O>
    static constexpr bool anyGate = anyGate_<O>();
    template<typename O>
    static constexpr bool anyReset = anyReset_<O>();

    template<typename O>
    [[nodiscard]] static bool claimGate(State& e,
                                        O const&) {
        if constexpr(anyGate<O>) {
            return claimGate(e);
        } else {
            return true;
        }
    }

    template<typename O>
    static void releaseGate(State& e,
                            O const&) {
        if constexpr(anyGate<O>) { releaseGate(e); }
    }

    /// A run is over -- finished, failed, rejected, or abandoned by a reset. Every exit from
    /// a script goes through here, so a gate is never held a turn past the end of a run; a set
    /// without a gated device (anyGate) loads no gate knob for it.
    template<typename O>
    static void endRun(State&   e,
                       O const& ops) {
        releaseGate(e, ops);
        e.running_ = Running::none;
    }

    /// The run is about to wait, so the gate is let go for it and claimed again before the
    /// next transaction: a part behind a switch does not hold its channel while it waits.
    template<typename O>
    static void wait(State&                    e,
                     O const&                  ops,
                     TimePoint                 now,
                     std::chrono::milliseconds delay,
                     bool                      thenNextStep) {
        e.waiting_    = true;
        e.afterDelay_ = thenNextStep;
        e.waitUntil_  = atLeast(now, delay);
        releaseGate(e, ops);
    }

    /// The gate in front of the part, if any.
    [[nodiscard]] static bool claimGate(State& e) {
        auto const claim = e.dev_->knobs.claimGate;
        return claim == nullptr || claim(e);
    }

    static void releaseGate(State& e) {
        if(auto const release = e.dev_->knobs.releaseGate) { release(e); }
    }

    /// When a wait of `delay` from `now` is over. `now` was read at some point inside a tick of
    /// the clock, so one tick more makes the wait at least `delay` long however late in its
    /// tick that was: on a millisecond clock a 1 ms delay would otherwise end on the very next
    /// tick, which can be microseconds away. A zero delay stays zero.
    [[nodiscard]] static TimePoint atLeast(TimePoint                 now,
                                           std::chrono::milliseconds delay) {
        if(delay == std::chrono::milliseconds::zero()) { return now; }
        return now + delay + typename Clock::duration{1};
    }

    /// Start over from the reset: parked, probed, or the in-flight net. Whatever was on the
    /// wire is abandoned -- but not what it was for: a write in flight is owed again (its
    /// dirty bit went at startWrite_), or a `transient` one -- an EEPROM page, a clock set --
    /// would be lost, since the bring-up does not replay it. And the gate is let go.
    template<typename O>
    static void reset(State&   e,
                      O const& ops) {
        abandonRun_(e, ops);
        e.phase_ = Phase::reset;
        e.up_    = false;
        e.acked_ = false;
        if constexpr(features.faultBackoff) { e.initFailed_ = false; }
        ops.forgetSamples(e);
    }

    /// The bridge went, and the parts behind it keep their registers (WhileOff::disconnected):
    /// the run on the wire is abandoned as in reset() -- a write owed again, a read's requests
    /// still pending -- but the bring-up stands. The samples do not: valid() waits for one
    /// taken after the return.
    template<typename O>
    static void pause(State&   e,
                      O const& ops) {
        abandonRun_(e, ops);
        ops.forgetSamples(e);
    }

    /// The bring-up from its first step, or straight to its end where the chip sends nothing.
    template<typename O>
    static void beginInit(State&    e,
                          O const&  ops,
                          TimePoint now) {
        e.running_ = Running::init;
        e.step_    = 0;
        ops.clearInit(e);
        e.oracleFailed_ = false;
        if(initEmpty_(ops, e)) {
            // Nothing to send, so nothing has answered: link() stays `starting` until the
            // chip's first transaction -- a cyclic read, or whatever the application asks --
            // is acknowledged (progress_). Declared up at once, a missing chip without `init`
            // would come "up" at every probe while its first read NAKs.
            ops.finishInit(e, now);
        } else {
            startStep(e, ops, now);
        }
    }

    /// The run of a read group is over: the requests it took on have their answer.
    static void answered(ReadSlotBaseT& s,
                         Answer         how) {
        if(!s.serving) { return; }
        s.serving = false;
        s.served  = s.started;
        s.last    = how;
    }

    /// The next deadline one period on, or one period from now when the last one is already
    /// past: a group that fell behind resumes at its period rather than bursting to catch up.
    static void advanceDue(TimePoint&                due,
                           TimePoint                 now,
                           std::chrono::milliseconds period) {
        if(now < due) { return; }
        due += period;
        if(due < now) { due = now + period; }
    }

    /// The next deadline of a periodic group, when this run was the periodic one; a run that
    /// was only requested leaves the period alone.
    ///
    /// A group with a periodNow(sample) is measured from this completion instead, because what
    /// it is asking for is "so long after the last answer", and the period it asks for
    /// depends on that answer. A period of 0 parks the group until request<G>() asks for it.
    template<typename O>
    static void reschedule(State&       e,
                           O const&     ops,
                           std::uint8_t g,
                           TimePoint    now) {
        auto&       s  = ops.readSlot(e, g);
        auto const& gi = reads_(ops, e)[g];
        if(gi.dynamicPeriod) {
            std::chrono::milliseconds p{};
            bool                      set = false;
            if constexpr(features.runtimePeriod) {
                if(s.periodSet) {
                    p   = s.period;
                    set = true;
                }
            }
            if(!set) { p = ops.dynamicPeriod(e, g); }
            s.due = p > std::chrono::milliseconds::zero() ? now + p : TimePoint::max();
        } else if(gi.periodMs != 0) {
            auto const p = ops.periodNow(e, g);
            if(p > std::chrono::milliseconds::zero()) {
                advanceDue(s.due, now, p);
            } else {
                s.due = TimePoint::max();   // parked by period<G>(0)
            }
        }
    }

    /// The part is configured again from its reset although it is there: what it does now is
    /// not what its bring-up asked for.
    template<typename O>
    static void bringUpAgain(State&   e,
                             O const& ops) {
        e.consecutiveFailures_ = 0;
        e.waiting_             = false;
        e.up_                  = false;
        e.acked_               = false;
        e.phase_               = Phase::reset;
        ops.forgetSamples(e);
    }

    /// A run of the current read group is over and brought no new sample: the group waits for
    /// its next deadline, and where that has gone on for the group's staleAfter the part is
    /// brought up again. A part that acknowledges and never delivers looks like a good one to
    /// everything else: no NAK to park it, no faults in a row.
    template<typename O>
    static void endEmptyRun(State&    e,
                            O const&  ops,
                            TimePoint now) {
        reschedule(e, ops, e.group_, now);
        endRun(e, ops);
        if(ops.overdue(e, e.group_, now)) { bringUpAgain(e, ops); }
    }

    /// Run the read group again from its first step after `retryAfter`, or give up on this
    /// run once the retry limit is reached: the sample is rejected.
    template<typename O>
    static void again(State&                    e,
                      O const&                  ops,
                      TimePoint                 now,
                      std::chrono::milliseconds retryAfter) {
        auto& s = ops.readSlot(e, e.group_);
        if(s.retries < e.dev_->knobs.maxRetries) {
            ++s.retries;
            e.step_ = 0;
            wait(e, ops, now, retryAfter, false);
        } else {
            ++s.rejected;
            s.retries = 0;
            answered(s, Answer::rejected);
            endEmptyRun(e, ops, now);
        }
    }

    /// The due read group with the earliest deadline, a requested one first.
    template<typename O>
    static void startRead(State&    e,
                          O const&  ops,
                          TimePoint now) {
        bool         found = false;
        std::uint8_t pick  = 0;
        TimePoint    best{};
        for(std::uint8_t g = 0; g < static_cast<std::uint8_t>(reads_(ops, e).size()); ++g) {
            auto const& s         = ops.readSlot(e, g);
            bool const  requested = s.asked.load(std::memory_order_acquire) != s.started;
            bool const  due       = requested || (reads_(ops, e)[g].periodMs != 0 && now >= s.due);
            if(!due) { continue; }
            TimePoint const when = requested ? TimePoint{} : s.due;
            if(!found || when < best) {
                found = true;
                best  = when;
                pick  = g;
            }
        }
        if(!found) { return; }
        ops.prepareRead(e, pick);
        auto& s   = ops.readSlot(e, pick);
        s.retries = 0;
        // Taken at the start: a request() made while this run is on the wire is answered by
        // another run.
        auto const asked = s.asked.load(std::memory_order_acquire);
        s.serving        = asked != s.started;
        s.started        = asked;
        e.running_       = Running::read;
        e.group_         = pick;
        e.step_          = 0;
        startStep(e, ops, now);
    }

    /// The end of a script: what it was for decides what happens now.
    template<typename O>
    static void finish(State&    e,
                       O const&  ops,
                       TimePoint now) {
        // a script that went through: the fault pause starts over
        if constexpr(features.faultBackoff) { e.faultStreak_ = 0; }
        switch(e.running_) {
        case Running::init:   finishInit(e, ops, now); break;
        case Running::read:   finishRead(e, ops, now); break;
        case Running::write:  finishWrite(e, ops, now); break;
        case Running::verify: finishVerify(e, ops, now); break;
        case Running::none:   break;
        }
    }

    /// A cyclic read is over: what its decode made of the bytes, then the group's next deadline.
    template<typename O>
    static void finishRead(State&    e,
                           O const&  ops,
                           TimePoint now) {
        auto const r = ops.decode(e, e.group_);
        if(r.kind == DecodeKind::retry) {
            // the whole sequence again, or rejected
            again(e, ops, now, ms(r.retryMs));
            return;
        }
        auto& s = ops.readSlot(e, e.group_);
        switch(r.kind) {
        case DecodeKind::ok:
            ++s.seq;
            ++s.samples;
            s.current = true;
            answered(s, Answer::ok);
            break;
        case DecodeKind::unchanged: answered(s, Answer::unchanged); break;
        case DecodeKind::reject:
            ++s.rejected;
            answered(s, Answer::rejected);
            break;
        case DecodeKind::retry: break;   // handled above
        }
        s.retries = 0;
        if(r.kind != DecodeKind::ok) {
            endEmptyRun(e, ops, now);
            return;
        }
        reschedule(e, ops, e.group_, now);
        endRun(e, ops);
    }

    /// A write is on the chip: the description hears about it, and the read-back is owed.
    template<typename O>
    static void finishWrite(State&    e,
                            O const&  ops,
                            TimePoint now) {
        ++ops.writeSlot(e, e.group_).writes;
        ops.afterWrite(e, e.group_, e.item_, now);
        if constexpr(noVerify<O>) {
            endRun(e, ops);
        } else {
            if(auto const& gi = writes_(ops, e)[e.group_]; gi.verifies) {
                // owed a read-back; the delay is the chip's settling time
                auto& s = ops.verifySlot(e, e.group_);
                s.verify.unverified.fetch_or(1U << e.item_, std::memory_order_relaxed);
                s.verify.due
                  = now + ms(gi.verifyDelayMs != 0 ? gi.verifyDelayMs : gi.verifyIntervalMs);
            }
            endRun(e, ops);
        }
    }

    /// Every write group's first deadline after a bring-up, and what the chip is owed again.
    template<typename O>
    static void scheduleWrites(State&    e,
                               O const&  ops,
                               TimePoint now) {
        for(std::uint8_t w = 0; w < static_cast<std::uint8_t>(writes_(ops, e).size()); ++w) {
            auto&       s  = ops.writeSlot(e, w);
            auto const& gi = writes_(ops, e)[w];
            s.due          = now;
            if(!noInitial<O> && gi.initial) {
                // A value the chip must hold from the start (and again after every reset)
                // unless the application has set one already -- set, not written: the
                // application's value stands even when the bring-up it was made before is
                // the one finishing here.
                ops.applyInitial(e, w, s.known);
                s.known = gi.allItems;
                s.dirty.store(gi.allItems, std::memory_order_release);
            } else if(!gi.transient) {
                // The chip is back at its defaults, so whatever the application has set
                // since is owed again -- without this the value is lost silently while
                // value<W>() still reports it. Only the items it did set (`known`): an item
                // it never touched holds a default-constructed Value the chip was never
                // told, and must not be told now. A `transient` group is a one-shot command
                // and not a state: replaying it would burn an EEPROM write cycle or
                // re-apply a stale wall-clock time.
                if(s.owned) { s.dirty.store(s.known, std::memory_order_release); }
            }
        }
    }

    /// A state register did not read back what it was told: the part lost its registers (reset
    /// without dropping off the bus, or a supply dip it rode through) and is configured again
    /// -- everything it was told, not just the register that showed it, and bringUps() counts
    /// it, since whatever the application set up beyond the write groups is lost too. A chip
    /// whose `init` writes registers (a power mode, a config load) is brought up again: that is
    /// state no write group restores. Any other chip keeps its bring-up and has its write groups
    /// written again as a bring-up would (scheduleWrites): in the order of Writes, so an
    /// expander's output latch is back before its directions drive the pins; a `transient` group
    /// is a command, not a state, and is not. Either way no sample taken from the reset part
    /// stands: valid() waits for one read after it.
    template<typename O>
    static void configureAgain(State&   e,
                               O const& ops) {
        ops.forgetSamples(e);
        if(initWrites_(ops, e)) {
            // the next turn begins the `init` (step: Phase::run, not up); its end counts the
            // bring-up and owes every write group again
            e.up_ = false;
            return;
        }
        ++e.bringUps_;
        for(std::uint8_t w = 0; w < static_cast<std::uint8_t>(writes_(ops, e).size()); ++w) {
            if(writes_(ops, e)[w].transient) { continue; }
            auto& s = ops.writeSlot(e, w);
            // `known`: what the chip holds or is owed. An item never set and without an `initial`
            // was never told anything, and must not be told a default-constructed Value now.
            if(s.known != 0) { s.dirty.fetch_or(s.known, std::memory_order_relaxed); }
        }
    }

    /// What the read-back on the wire returned, its first four bytes big-endian: for the log.
    template<typename O>
    [[nodiscard]] static std::uint32_t readBackWord(State&   e,
                                                    O const& ops) {
        auto const  got = ops.buffer(e);
        std::size_t n   = got.size() < 4U ? got.size() : 4U;
        if(e.current_.count < n) { n = e.current_.count; }
        std::uint32_t v = 0;
        for(std::size_t i = 0; i < n; ++i) { v = (v << 8U) | static_cast<std::uint8_t>(got[i]); }
        return v;
    }

    /// The read-back came in: compare it against what was written. A mismatch of a state has
    /// the part configured again (configureAgain); one of a `transient` command (a calibration
    /// that has not finished) sends that item again. Either is bounded by maxRetries, so a bit
    /// that cannot hold its value is not rewritten for ever.
    template<typename O>
    static void finishVerify(State&    e,
                             O const&  ops,
                             TimePoint now) {
        if constexpr(noVerify<O>) {
            // never started (startVerify): a set without a read-back has no verify run
            static_cast<void>(now);
            endRun(e, ops);
        } else {
            auto const  w  = e.group_;
            auto const& gi = writes_(ops, e)[w];
            if(gi.verifies) {
                auto& s = ops.verifySlot(e, w);
                if(ops.verifyMatches(e, w)) {
                    s.verify.unverified.fetch_and(~(1U << e.item_), std::memory_order_relaxed);
                    s.verify.tries       = 0;
                    s.verify.lostLogged  = false;
                    s.verify.stuckLogged = false;
                } else {
                    ++s.verify.mismatches;
                    auto const got = readBackWord(e, ops);
                    if(s.verify.tries < e.dev_->knobs.maxRetries) {
                        if(gi.transient) {
                            s.dirty.fetch_or(1U << e.item_, std::memory_order_relaxed);
                        } else {
                            if(!s.verify.lostLogged) {
                                s.verify.lostLogged = true;
                                logRegistersLost(name_(ops, e),
                                                 e.dev_->address,
                                                 e.current_.reg,
                                                 got);
                            }
                            configureAgain(e, ops);
                        }
                        ++s.verify.tries;
                    } else {
                        if(!s.verify.stuckLogged) {
                            s.verify.stuckLogged = true;
                            logVerifyStuck(name_(ops, e),
                                           e.dev_->address,
                                           e.current_.reg,
                                           got,
                                           static_cast<std::uint32_t>(s.verify.mismatches));
                        }
                        s.verify.unverified.fetch_and(~(1U << e.item_), std::memory_order_relaxed);
                        s.verify.tries = 0;
                    }
                }
                s.verify.due
                  = now + ms(gi.verifyIntervalMs != 0 ? gi.verifyIntervalMs : gi.verifyDelayMs);
            }
            endRun(e, ops);
        }
    }

    /// Group w's read-back, if one is due: true when it went on the wire.
    template<typename O>
    static bool startVerifyGroup(State&       e,
                                 O const&     ops,
                                 std::uint8_t w,
                                 TimePoint    now) {
        auto&       s  = ops.verifySlot(e, w);
        auto const& gi = writes_(ops, e)[w];
        if(now < s.verify.due) { return false; }
        auto u = s.verify.unverified.load(std::memory_order_acquire);
        if(u == 0) {
            if(gi.verifyIntervalMs == 0) {
                return false;   // checked once after each write, and it matched
            }
            // The periodic look, at the items the chip was told: one never set holds a Value
            // it was never sent and would read as a mismatch.
            u = s.known;
            if(s.writes == 0 || u == 0) {
                s.verify.due = now + ms(gi.verifyIntervalMs);   // nothing written to check yet
                return false;
            }
            s.verify.unverified.store(u, std::memory_order_release);
        }
        auto const item = static_cast<std::uint32_t>(std::countr_zero(u));
        // Re-encode to recover the register and the bytes that were sent.
        auto const r = ops.encodeForVerify(e, w, item);
        if(r.count == 0) {
            // Nothing to read back (a bare pointer set, a command): not owed. Once no item is left the periodic look
            // waits for its interval again, or it would start over at every turn and the device never rest.
            auto const left
              = s.verify.unverified.fetch_and(~(1U << item), std::memory_order_relaxed)
              & ~(1U << item);
            if(left == 0 && gi.verifyIntervalMs != 0) {
                s.verify.due = now + ms(gi.verifyIntervalMs);
            }
            return false;
        }
        e.running_ = Running::verify;
        e.group_   = w;
        e.item_    = static_cast<std::uint8_t>(item);
        e.step_    = 0;
        // Behind a register when the write went to one; a bare read of the same count on a
        // chip without registers (an I2C switch returns its control byte, 7.5.4 of the TCA9548A).
        e.current_  = r.hasRegister ? Step::read({.reg = r.reg, .count = r.count, .offset = 0})
                                    : Step::receive({.count = r.count, .offset = 0});
        e.inFlight_ = submit(e, ops, ops.buffer(e));
        return true;
    }

    /// The first dirty item of the first dirty write group, encoded and on the wire.
    template<typename O>
    static bool startWrite(State&    e,
                           O const&  ops,
                           TimePoint now) {
        for(std::uint8_t w = 0; w < static_cast<std::uint8_t>(writes_(ops, e).size()); ++w) {
            auto&       s  = ops.writeSlot(e, w);
            auto const& gi = writes_(ops, e)[w];
            if(gi.periodMs != 0 && now >= s.due) {
                // Only `known` items: one never set keeps the chip's power-on value (an
                // MCP4725's EEPROM level).
                advanceDue(s.due, now, ms(gi.periodMs));
                if(auto const told = gi.allItems & s.known; told != 0) {
                    s.dirty.fetch_or(told, std::memory_order_relaxed);
                }
            }
            auto const d = s.dirty.load(std::memory_order_acquire);
            if(d == 0) { continue; }
            auto const item = static_cast<std::uint8_t>(std::countr_zero(d));
            // set() during the write re-dirties
            s.dirty.fetch_and(~(1U << item), std::memory_order_relaxed);
            ops.encodeWrite(e, w, item);
            e.running_ = Running::write;
            e.group_   = w;
            e.item_    = item;
            e.step_    = 0;
            // Through startStep like the read and init paths, so a script of more than one
            // transaction is walked by the same code.
            startStep(e, ops, now);
            return true;
        }
        return false;
    }

    /// Read one written register back, where a group asks for it and one is due.
    template<typename O>
    static bool startVerify(State&    e,
                            O const&  ops,
                            TimePoint now) {
        if constexpr(noVerify<O>) {
            static_cast<void>(e);
            static_cast<void>(ops);
            static_cast<void>(now);
            return false;
        } else {
            for(std::uint8_t w = 0; w < static_cast<std::uint8_t>(writes_(ops, e).size()); ++w) {
                if(!writes_(ops, e)[w].verifies) { continue; }
                if(startVerifyGroup(e, ops, w, now)) { return true; }
            }
            return false;
        }
    }

    /// False while the engine has to keep still: the part is behind a bridge that is not
    /// active, or its Config disabled it. A transaction on the wire when the part goes offline
    /// is waited for (the held gate keeps a switched bridge from cutting it) and its result
    /// dropped. Any power loss in an offline spell, a bounce seen only by the bridge's
    /// generation included, brings the part up from the start once.
    template<typename O>
    static bool offlineTurn(State&    e,
                            O const&  ops,
                            TimePoint now) {
        auto const& d        = *e.dev_;
        bool const  bridged  = d.gateOffline != nullptr;
        bool const  gateOff  = bridged && d.gateOffline(e);
        auto const  seen     = e.enabledGenerationNow();
        bool const  disabled = e.disabledNow(seen);
        bool const  bounced  = bridged && e.offline_.generation != d.knobs.gateGeneration(e);
        if((gateOff || disabled) && e.inFlight_) {
            if(e.pending_.take() == PendingT::Outcome::running && e.withinInFlightNet(now, d)) {
                return false;   // not a word to the part until it is answered
            }
            e.inFlight_ = false;
            e.pending_.clear();
        }

        bool const wasOffline = e.offline_.offline();
        bool       powerCut   = false;
        if(bridged) {
            if(gateOff != e.offline_.gateOff) {
                e.offline_.gateOff = gateOff;
                logBridge(name_(ops, e), d.address, !gateOff);
            } else if(bounced && !gateOff) {   // off and on again, both unseen
                logBridge(name_(ops, e), d.address, false);
                logBridge(name_(ops, e), d.address, true);
            }
            powerCut              = (gateOff || bounced) && d.knobs.bridgeUnpowered;
            e.offline_.generation = d.knobs.gateGeneration(e);
        }
        if(disabled != e.offline_.disabled) {
            e.offline_.disabled = disabled;
            logEnabled(name_(ops, e), d.address, !disabled);
            powerCut = powerCut || (disabled && d.knobs.disabledUnpowered);
        }
        e.noteEnabledSeen(seen);   // only here: the early return above leaves offline_ as it was

        bool const offline = gateOff || disabled;
        if(!wasOffline && !offline && !bounced) { return true; }   // the common case

        if(powerCut && !e.offline_.lostPower) {
            reset(e, ops);
            e.offline_.lostPower = true;
        } else if(!wasOffline) {
            pause(e, ops);   // the registers stay; a reset later in this spell still comes
        }
        if(offline) { return false; }
        e.offline_.lostPower = false;
        e.presence_.restart();
        return true;
    }

    /// Once per loop turn: a full turn, or nothing while the device rests (EngineState).
    template<typename O>
    static void turn(State&    e,
                     O const&  ops,
                     TimePoint now) {
        if constexpr(features.rest) {
            if(e.resting_ && now < e.quietUntil_ && !e.doorbell_.load(std::memory_order_acquire)
               && settled(e))
            {
                return;
            }
            // Cleared before the turn: a request made during it rings again.
            e.doorbell_.exchange(false, std::memory_order_acq_rel);
        }
        ++e.turns_;
        turnOnce(e, ops, now);
        if constexpr(features.rest) { rest(e, ops); }
    }

    /// switchSettled() where the port has switchable devices; nothing to settle elsewhere.
    [[nodiscard]] static bool settled(State& e) {
        if constexpr(features.switchable) {
            return switchSettled(e);
        } else {
            return true;
        }
    }

    /// The bridge and Config::enabled() still say what the last full turn saw (`offline_`).
    /// An answer that moved generation but not value is noted, so the next turn does not ask.
    [[nodiscard]] static bool switchSettled(State& e) {
        auto const& d = *e.dev_;
        if(!d.isSwitchable()) { return true; }
        auto const seen     = e.enabledGenerationNow();
        bool const disabled = e.disabledNow(seen);
        if(disabled != e.offline_.disabled) { return false; }
        e.noteEnabledSeen(seen);
        if(d.gateOffline != nullptr) {
            return d.gateOffline(e) == e.offline_.gateOff
                && d.knobs.gateGeneration(e) == e.offline_.generation;
        }
        return true;
    }

    /// After a full turn: rest until the time point the device waits for, if it waits for one.
    /// Mirrors step()/schedule(); anything else runs the next turn.
    template<typename O>
    static void rest(State&   e,
                     O const& ops) {
        e.resting_ = false;
        if(e.inFlight_) { return; }
        auto const quiet = [&](TimePoint until) {
            e.quietUntil_ = until;
            e.resting_    = true;
        };
        if constexpr(features.switchable) {
            if(e.dev_->isSwitchable() && e.offline_.offline()) {
                quiet(TimePoint::max());   // until switchSettled() says otherwise
                return;
            }
        }
        TimePoint probe{};
        switch(e.presence_.rest(e.dev_->knobs.presence, probe)) {
        case Presence<Clock>::Rest::busy:   return;
        case Presence<Clock>::Rest::parked: quiet(probe); return;
        case Presence<Clock>::Rest::talk:   break;
        }
        switch(e.phase_) {
        case Phase::reset:     return;
        case Phase::resetHeld:
        case Phase::settle:
            // step() moves on once now > waitUntil_: one tick after it
            quiet(e.waitUntil_ + typename Clock::duration{1});
            return;
        case Phase::run: break;
        }
        if(e.running_ != Running::none) {
            if(e.waiting_) { quiet(e.waitUntil_); }
            return;   // not waiting and not in flight: a submit to try again
        }
        if(!e.up_) { return; }   // the bring-up begins next turn

        // Up and idle: until the earliest group is due, and not before the hold after a fault.
        TimePoint due = TimePoint::max();
        for(std::uint8_t g = 0; g < static_cast<std::uint8_t>(reads_(ops, e).size()); ++g) {
            auto const& s = ops.readSlot(e, g);
            if(s.asked.load(std::memory_order_acquire) != s.started) {
                due = TimePoint::min();
            } else if(reads_(ops, e)[g].periodMs != 0 && s.due < due) {
                due = s.due;
            }
        }
        for(std::uint8_t w = 0; w < static_cast<std::uint8_t>(writes_(ops, e).size()); ++w) {
            auto const& s = ops.writeSlot(e, w);
            if(s.dirty.load(std::memory_order_acquire) != 0) {
                due = TimePoint::min();
            } else if(writes_(ops, e)[w].periodMs != 0 && s.due < due) {
                due = s.due;
            }
        }
        if(auto const v = verifyDue_(ops, e); v < due) { due = v; }
        if constexpr(features.faultBackoff) {
            if(due < e.holdUntil_) { due = e.holdUntil_; }
        }
        quiet(due);
    }

    /// A full turn.
    template<typename O>
    static void turnOnce(State&    e,
                         O const&  ops,
                         TimePoint now) {
        if constexpr(features.switchable) {
            if(e.dev_->isSwitchable() && !offlineTurn(e, ops, now)) { return; }
        }
        switch(e.presence_.step(now, e.dev_->address, e.dev_->knobs.presence)) {
        case PresenceTurn::wait:   return;   // parked, no probe due: nothing runs
        case PresenceTurn::park:             // just parked: start over, then wait
            reset(e, ops);
            return;
        case PresenceTurn::probe:   // the bring-up is the probe
            reset(e, ops);
            break;
        case PresenceTurn::talk: break;
        }
        if constexpr(features.inFlightNet && !busDeadline) {
            if(e.inFlight_ && !e.withinInFlightNet(now, *e.dev_)) {
                logNoBusAnswer(name_(ops, e), e.dev_->address, ms(e.dev_->knobs.inFlightTimeoutMs));
                e.inFlight_ = false;
                e.pending_.clear();
                ++e.errors_;
                e.presence_.fault();
                fail(e, ops, now);
            }
        }
        step(e, ops, now);
    }

    /// Where the device is with its part decides what the turn does.
    template<typename O>
    static void step(State&    e,
                     O const&  ops,
                     TimePoint now) {
        switch(e.phase_) {
        case Phase::reset:
            {
                // A bring-up that failed is not tried again on the very next turn: a chip
                // with no startupDelay on a faulting bus would otherwise be asked every turn.
                auto backoff = std::chrono::milliseconds{0};
                if constexpr(features.faultBackoff) {
                    if(e.initFailed_) { backoff = faultPause(e); }
                    e.initFailed_ = false;
                }
                if(auto const hold = anyReset<O> ? e.dev_->knobs.resetHold : nullptr) {
                    hold();
                    e.waitUntil_ = now + ms(resetLowMs_(ops, e)) + backoff;
                    e.phase_     = Phase::resetHeld;
                } else {
                    e.waitUntil_ = now + ms(startupDelayMs_(ops, e)) + backoff;
                    e.phase_     = Phase::settle;
                }
            }
            break;
        case Phase::resetHeld:
            if(now > e.waitUntil_) {
                if constexpr(anyReset<O>) { e.dev_->knobs.resetRelease(); }
                e.waitUntil_ = now + ms(resetSettleMs_(ops, e)) + ms(startupDelayMs_(ops, e));
                e.phase_     = Phase::settle;
            }
            break;
        case Phase::settle:
            if(now > e.waitUntil_) {
                e.phase_ = Phase::run;
                beginInit(e, ops, now);
            }
            break;
        case Phase::run:
            if(e.running_ != Running::none) {
                progress(e, ops, now);
            } else if(e.up_) {
                schedule(e, ops, now);
            } else {
                beginInit(e, ops, now);
            }
            break;
        }
    }

    /// Nothing is running: what starts next. A verify goes between the writes and the reads --
    /// it only runs when nothing is dirty, so it cannot delay a write, and at a bounded
    /// interval it does not meaningfully slow the reads.
    template<typename O>
    static void schedule(State&    e,
                         O const&  ops,
                         TimePoint now) {
        if constexpr(features.faultBackoff) {
            if(now < e.holdUntil_) { return; }
        }
        if(startWrite(e, ops, now)) { return; }
        if(startVerify(e, ops, now)) { return; }
        startRead(e, ops, now);
    }

    /// A run is under way: the wait it is in, the transaction it owes, or what the bus said.
    template<typename O>
    static void progress(State&    e,
                         O const&  ops,
                         TimePoint now) {
        if(e.waiting_) {
            if(now < e.waitUntil_) { return; }
            e.waiting_ = false;
            if(e.afterDelay_) {
                e.afterDelay_ = false;
                nextStep(e, ops, now);   // the step's delay is over
            } else {
                startStep(e, ops, now);   // a retry: step_ was put back to the start
            }
            return;
        }
        if(!e.inFlight_) {
            e.inFlight_ = submit(e, ops, ops.buffer(e));   // refused last turn
            return;
        }
        switch(e.pending_.take()) {
        case PendingT::Outcome::running: return;
        case PendingT::Outcome::ok:
            e.inFlight_            = false;
            e.consecutiveFailures_ = 0;
            ops.wakeReset(e);
            e.presence_.ack(now, e.dev_->address);
            if constexpr(features.faultBackoff) {
                if(e.dev_->knobs.faultBackoffOnAck) { e.faultStreak_ = 0; }
            }
            if(!e.acked_) {
                e.acked_ = true;
                // no `init`: the first ACK is the chip coming up
                if(e.up_) { logUp(name_(ops, e), e.dev_->address, e.identified_); }
            }
            afterTransaction(e, ops, now);
            return;
        case PendingT::Outcome::nack:
            // The device did not answer: what parks it, in the end -- unless the step is a
            // write the part is known not to acknowledge (Step mayNak), or it is a part that
            // NAKs while it wakes and has retries left for this transaction.
            e.inFlight_ = false;
            if(e.current_.mayNak) {
                afterTransaction(e, ops, now);
                return;
            }
            if(ops.wakeRetry(e, now)) { return; }
            ++e.errors_;
            e.presence_.nak();
            fail(e, ops, now);
            return;
        case PendingT::Outcome::failed:
            // A bus fault: says nothing about the device. After a write the part is known not
            // to acknowledge it is no news either: a part that resets in the middle of the
            // byte lets go of the bus wherever it happens to be, and the controller sees that
            // as often as a lost arbitration as a NAK (LTR390 software reset:
            // thirty of thirty). The script goes on as after
            // the NAK; a bus that is really at fault fails the step after it.
            e.inFlight_ = false;
            if(e.current_.mayNak) {
                afterTransaction(e, ops, now);
                return;
            }
            ++e.errors_;
            e.presence_.fault();
            fail(e, ops, now);
            return;
        }
    }

    /// The bring-up is over: what the chip said about itself decides whether it is the chip
    /// the description is for, and then every group starts from now.
    template<typename O>
    static void finishInit(State&    e,
                           O const&  ops,
                           TimePoint now) {
        endRun(e, ops);
        e.identified_ = ops.setupFinal(e);
        // The data sheet's identity has the last word: a part that failed it is not the chip,
        // whatever setup() makes of a buffer the script never got to fill.
        if(e.oracleFailed_) { e.identified_ = false; }
        if(!e.identified_
           && ms(e.dev_->knobs.unidentifiedRetryMs) > std::chrono::milliseconds::zero())
        {
            // Not the chip this description is for: nothing else goes to it. The bring-up
            // runs again after unidentifiedRetry -- a part that was still booting, or that
            // gets its id right after a reset, comes through then. link() stays `starting`.
            if(!e.unidentifiedLogged_) {
                e.unidentifiedLogged_ = true;
                logUnidentified(name_(ops, e),
                                e.dev_->address,
                                ms(e.dev_->knobs.unidentifiedRetryMs));
            }
            ++e.unidentified_;
            e.waiting_   = false;
            e.waitUntil_ = now + ms(e.dev_->knobs.unidentifiedRetryMs);
            e.phase_     = Phase::settle;
            return;
        }
        e.up_ = true;
        ++e.bringUps_;
        if(e.acked_) { logUp(name_(ops, e), e.dev_->address, e.identified_); }
        ops.startupSchedule(e, now);
        scheduleWrites(e, ops, now);
    }

    /// The pause after a fault: faultBackoff the first time, twice the last one for every further fault before a
    /// script (a bring-up, a write, a read-back, a read) goes through, never past faultBackoffLongest. The first
    /// script that completes starts it over, and with BackoffReset::anyAck every ACK.
    static std::chrono::milliseconds faultPause(State& e)
        requires(features.faultBackoff)
    {
        auto const longest = ms(e.dev_->knobs.faultBackoffLongestMs);
        auto       pause   = ms(e.dev_->knobs.faultBackoffMs);
        for(std::uint8_t i = 0; i < e.faultStreak_ && pause < longest; ++i) {
            pause = Kvasir::doubledUpTo(pause, longest);
        }
        if(e.faultStreak_ != std::numeric_limits<std::uint8_t>::max()) { ++e.faultStreak_; }
        return pause;
    }

    /// Nothing but the running script for the fault pause (EngineFeatures::faultBackoff).
    static void backOff(State&    e,
                        TimePoint now) {
        if constexpr(features.faultBackoff) { e.holdUntil_ = now + faultPause(e); }
    }

    /// A transaction failed: what that means for the run it was part of, and for the device.
    template<typename O>
    static void fail(State&    e,
                     O const&  ops,
                     TimePoint now) {
        ops.wakeReset(e);   // the next transaction starts with every wake retry
        if(e.consecutiveFailures_ != std::numeric_limits<std::uint8_t>::max()) {
            ++e.consecutiveFailures_;
        }
        bool stale = false;
        switch(e.running_) {
        case Running::init:
            // Start over from the reset, after faultBackoff; Presence parks the device after
            // enough NAKs and the first `init` step becomes its probe.
            e.phase_ = Phase::reset;
            if constexpr(features.faultBackoff) { e.initFailed_ = true; }
            break;
        case Running::read:
            {
                // The run is over and says nothing about the part: its requests are answered
                // and the group waits for its next period.
                auto& s   = ops.readSlot(e, e.group_);
                s.retries = 0;
                answered(s, Answer::failed);
                reschedule(e, ops, e.group_, now);
                // a part that acknowledges the command in front of every read it fails never
                // comes to faultsBeforeReinit: each ACK starts that count over
                stale = ops.overdue(e, e.group_, now);
            }
            break;
        case Running::write:
            ops.redirtyItem(e);
            backOff(e, now);
            break;
        case Running::verify:
            // a bus fault says nothing about the register: still owed, looked at again
            // shortly. Only a mismatch counts against the rewrite budget.
            backOff(e, now);
            break;
        case Running::none: break;
        }
        endRun(e, ops);
        if(stale) { bringUpAgain(e, ops); }
        // Past the bring-up and still failing: the chip is configured again from the
        // start. After the per-phase handling above, so a write is owed before the
        // bring-up that would otherwise not replay a `transient` one.
        if(e.phase_ == Phase::run && e.consecutiveFailures_ >= e.dev_->knobs.faultsBeforeReinit) {
            bringUpAgain(e, ops);
        }
    }

    /// Puts the running step (`e.current_`) on the bus. False when it could not go (the gate
    /// said not yet, the device is parked with no probe due, the bus queue is full): the step
    /// is tried again next turn. The register goes in the request's prefix; the payload is a
    /// view of the group buffer or of `e.current_.bytes`, neither of which changes while the
    /// step is in flight.
    template<typename O>
    static bool submit(State&               e,
                       O const&             ops,
                       std::span<std::byte> buf) {
        Step const& s = e.current_;
        // Parked: nothing goes out but the one probe per interval, and that one before the
        // gate is asked, so a parked device never holds a switch.
        if(!e.presence_.mayTalk()) { return false; }
        // The gate is asked every turn until it says yes, and held from here until the run
        // waits or ends. What a switch must not do is move in the middle of a transaction --
        // a register read is a write and a read with a repeated start between them -- and that
        // is one request on the queue: a switch write another channel asks for once this
        // device lets go is queued behind it, so it cannot land inside it. "Not yet" leaves
        // the request unsubmitted and the engine retries next turn, which is the path a full
        // bus queue already takes.
        if(!claimGate(e, ops)) { return false; }
        e.pending_.clear();
        typename Port::Request req{};
        req.address  = e.dev_->address;
        req.callback = e.pending_.callback();
        if(s.hasRegister) {
            // big-endian from the step, or as the buffer holds it (readIndirect); SPI's
            // Transport turns the register byte into the chip's command
            auto const rb = registerBytes_(ops, e);
            for(std::size_t i = 0; i < rb; ++i) {
                req.prefix[i] = s.regFromBuffer
                                ? buf[s.reg + i]
                                : static_cast<std::byte>(s.reg >> (8U * (rb - 1U - i)));
            }
            req.prefixBytes = static_cast<std::uint8_t>(rb);
        }
        if(s.kind == Step::Kind::write) {
            if(s.fromBuffer) {
                req.sendData = std::span<std::byte const>{buf}.subspan(s.offset, s.count);
            } else {
                req.sendData = std::as_bytes(std::span{s.bytes}).first(s.count);
            }
        } else {
            req.receiveData = buf.subspan(s.offset, s.count);
        }
        // Stamped before the submit: a one-byte write can complete in the interrupt before
        // submit() returns, and the net must not measure from after that.
        e.stampSubmit();
        if constexpr(busDeadline) {
            req.deadline
              = Clock::now() + std::chrono::milliseconds{e.dev_->knobs.inFlightTimeoutMs};
        }
        return e.dev_->submit(req);
    }

    /// The step `step_` of the running script: a wait, a question the buffer answers, or a
    /// transaction on the wire. A step that needs no transaction (a count of 0, an oracle, an
    /// identify or a check that passed) goes on to the next one here, in the loop: one frame for
    /// the whole script rather than one per step (cmake/tools/stack_bound.py would count the
    /// recursion once per step the longest script has, and could not know how long that is).
    template<typename O>
    static void startStep(State&    e,
                          O const&  ops,
                          TimePoint now) {
        for(;;) {
            auto const steps = ops.script(e);
            e.current_       = steps[e.step_];
            if(e.running_ == Running::read && e.current_.kind == Step::Kind::read) {
                ops.sizeRead(e);
            }
            if(e.current_.kind == Step::Kind::read && e.current_.counted) {
                // The count an earlier step of this run read; 0 is nothing to read, so no
                // transaction and on to the next step.
                auto const n = e.current_.countIn(ops.buffer(e));
                if(e.running_ == Running::read) { ops.countRead(e, n); }
                if(n == 0) {
                    if(advance_(e, ops, now)) { continue; }
                    return;
                }
                e.current_.count = n;
            }
            switch(e.current_.kind) {
            case Step::Kind::wait: wait(e, ops, now, e.current_.delay, true); return;
            case Step::Kind::oracle:
                if(!ops.oracle(e)) {
                    finish(e, ops, now);
                    return;
                }
                if(advance_(e, ops, now)) { continue; }
                return;
            case Step::Kind::identify:
                // The same setup() the end of the bring-up runs, on a State of its own: false
                // ends the script, and finishInit_ reaches the same verdict.
                if(!ops.identify(e)) {
                    finish(e, ops, now);
                    return;
                }
                if(advance_(e, ops, now)) { continue; }
                return;
            case Step::Kind::stopUnless:
                if(!ops.ready(e)) {
                    finish(e, ops, now);
                    return;
                }
                if(advance_(e, ops, now)) { continue; }
                return;
            case Step::Kind::check:
                if(!ops.ready(e)) {
                    again(e, ops, now, e.current_.delay);
                    return;
                }
                if(advance_(e, ops, now)) { continue; }
                return;
            default: break;
            }
            e.inFlight_ = submit(e, ops, ops.buffer(e));
            return;
        }
    }

    /// The step's delay, then the next step.
    template<typename O>
    static void afterTransaction(State&    e,
                                 O const&  ops,
                                 TimePoint now) {
        if(e.current_.delay != std::chrono::milliseconds::zero()) {
            wait(e, ops, now, e.current_.delay, true);
        } else {
            nextStep(e, ops, now);
        }
    }

private:
    /// What reset() and pause() have in common: the run on the wire is let go of, and what it
    /// was for is owed again.
    template<typename O>
    static void abandonRun_(State&   e,
                            O const& ops) {
        if(e.running_ == Running::write) { ops.redirtyItem(e); }
        if(e.running_ == Running::read) { ops.unserve(e); }
        endRun(e, ops);
        e.waiting_             = false;
        e.inFlight_            = false;
        e.consecutiveFailures_ = 0;
        ops.wakeReset(e);
        e.pending_.clear();
    }

public:
    template<typename O>
    static void nextStep(State&    e,
                         O const&  ops,
                         TimePoint now) {
        if(advance_(e, ops, now)) { startStep(e, ops, now); }
    }

private:
    /// On to the next step: true when there is one, else the script is finished (and false).
    template<typename O>
    static bool advance_(State&    e,
                         O const&  ops,
                         TimePoint now) {
        ++e.step_;
        if(e.step_ < ops.script(e).size()) { return true; }
        finish(e, ops, now);
        return false;
    }
};

}   // namespace Kvasir::Engine::Detail

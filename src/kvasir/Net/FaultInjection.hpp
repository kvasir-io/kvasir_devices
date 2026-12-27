#pragma once
// Deliberate fault injection, for testing the recovery paths that real
// hardware almost never exercises.
//
// This device is full of recovery code - a 5 ms SPI soft recovery, a
// command-queue watchdog, a send timeout, an RX batch stall detector, DHCP
// lease expiry, pool and staging-ring exhaustion. Every one of them exists
// because a real failure was seen once, and almost none of them runs during a
// normal test pass. That is the worst possible state for recovery code: it is
// the code most likely to be wrong, and the least likely to be executed before
// it matters.
//
// So the faults are injected on purpose, from the admin port, and each one
// asserts two things: the device RECOVERED, and the specific recovery path
// actually RAN (its counter moved). A recovery that silently did not happen -
// because the fault never reached the code, or because some other bound caught
// it first - is a test failure, not a pass.
//
// Compiled out entirely unless `Traits::faultInjection` is true, so a release
// image cannot be told to break itself: every `armed()` call folds to `false`
// and the whole facility costs nothing. It is a DEBUG tool - the admin port is
// guarded by an address check and an optional clear-text token at most, and a
// device that can be asked to drop frames on request has no business doing so
// in the field.

#include "kvasir/Net/Hot.hpp"

#include <array>
#include <cstdint>
#include <string_view>

namespace Kvasir::Net {

// What can be broken. Each maps to exactly one recovery path.
enum class FaultKind : std::uint8_t {
    none,
    spiWedge,        // abandon an SPI transfer -> 5 ms soft recovery
    cmdQStall,       // stop retiring commands  -> 250 ms watchdog + chip reset
    sendOkLost,      // swallow the frame's end -> TX send-timeout path
    rxStall,         // stop the RX batch       -> RX batch watchdog
    rxCorruptLen,    // corrupt a frame length  -> bad-length flush + resync
    poolExhaust,     // hold every pool packet  -> allocation-failure paths
    tableFull,       // refuse a table's slot   -> the table's full path
    stageOverflow,   // refuse to drain TX      -> staging-ring backpressure
    dhcpExpire,      // expire the lease now    -> DHCP re-acquisition
    txDrop,          // silently drop TX frames -> peer-driven retransmission
    rxDrop,          // silently drop RX frames -> our retransmission logic
    count,           // sentinel: not a fault, never in the name table
};

// Kind and name, once. Both directions read this table, so the admin port
// cannot accept a name the log then prints differently - which is what two
// hand-written lists eventually do.
struct FaultName {
    FaultKind        kind;
    std::string_view name;
};

[[nodiscard]] consteval auto faultNames() {
    return std::array{
      FaultName{         FaultKind::none,           "none"},
      FaultName{     FaultKind::spiWedge,      "spi_wedge"},
      FaultName{    FaultKind::cmdQStall,    "cmd_q_stall"},
      FaultName{   FaultKind::sendOkLost,   "send_ok_lost"},
      FaultName{      FaultKind::rxStall,       "rx_stall"},
      FaultName{ FaultKind::rxCorruptLen, "rx_corrupt_len"},
      FaultName{  FaultKind::poolExhaust,   "pool_exhaust"},
      FaultName{    FaultKind::tableFull,     "table_full"},
      FaultName{FaultKind::stageOverflow, "stage_overflow"},
      FaultName{   FaultKind::dhcpExpire,    "dhcp_expire"},
      FaultName{       FaultKind::txDrop,        "tx_drop"},
      FaultName{       FaultKind::rxDrop,        "rx_drop"}
    };
}

// Row i names FaultKind(i), checked here so faultName below may simply index.
// The `count` sentinel doubles as the row count: a kind added without a name -
// or a row out of order - fails the build instead of printing its neighbour.
static_assert(
  [] {
      auto const names = faultNames();
      if(names.size() != static_cast<std::size_t>(FaultKind::count)) { return false; }
      for(std::size_t i = 0; i < names.size(); ++i) {
          if(names[i].kind != static_cast<FaultKind>(i)) { return false; }
      }
      return true;
  }(),
  "fault_names() must have one row per FaultKind, in enumerator order");

[[nodiscard]] constexpr std::string_view faultName(FaultKind kind) {
    auto const index = static_cast<std::size_t>(kind);
    if(index >= faultNames().size()) { return "?"; }
    return faultNames()[index].name;
}

[[nodiscard]] constexpr FaultKind faultFromName(std::string_view name) {
    for(auto const& entry : faultNames()) {
        if(entry.name == name) { return entry.kind; }
    }
    return FaultKind::none;
}

// The live state. One instance, reached through a static accessor so the
// driver, the stack and the application all see the same armed fault without
// threading a reference through every layer.
//
// `remaining` is a COUNT, not a flag: some faults are only interesting when
// repeated (drop 50 frames in a row and watch the peer's congestion control
// react), and a one-shot is just count == 1. It decrements on each firing, so
// a fault always disarms itself - a test that crashes mid-run cannot leave the
// device permanently broken.
//
// `after` lets that many consultations of the armed kind pass before the first
// firing, and `consulted` counts every consultation of it, fired or not. A test
// that wants every refusal branch of a scenario taken runs it once armed with
// a count of 0 - nothing fires, `consulted` says how many places C there were -
// and then once per k < C armed with `after = k`: the k-th allocation fails and
// only that one.
template<bool Enabled>
struct FaultInjectorT {
    FaultKind     kind{FaultKind::none};
    std::uint32_t remaining{0};
    std::uint32_t fired{0};       // how many times it actually took effect
    std::uint32_t after{0};       // consultations still let pass before the first firing
    std::uint32_t consulted{0};   // fire() calls for the armed kind since arm()

    constexpr void arm(FaultKind     wanted,
                       std::uint32_t count,
                       std::uint32_t skip = 0) {
        kind      = wanted;
        remaining = count;
        fired     = 0;
        after     = skip;
        consulted = 0;
    }

    constexpr void disarm() {
        kind      = FaultKind::none;
        remaining = 0;
        after     = 0;
    }

    // Is THIS fault armed right now? Does not consume it. A fault still
    // letting consultations pass (`after`) is not armed yet: the drivers' waits
    // that ask this hold their deadlines only for one that fires next.
    //
    // Inlined, like fire(): the drivers ask once per bus command, and at -Oz
    // the out-of-line call was ~1 % of every loaded profile of a W5500 link
    // with nothing armed (PC samples).
    [[nodiscard]] [[gnu::always_inline]] constexpr bool armed(FaultKind wanted) const {
        return Enabled && kind == wanted && remaining > 0 && after == 0;
    }

    // Armed AND consume one shot. The call site reads as
    // `if(faults().fire(FaultKind::sendOkLost)) { ...pretend it was lost... }`
    [[nodiscard]] [[gnu::always_inline]] constexpr bool fire(FaultKind wanted) {
        if(!Enabled || kind != wanted) { return false; }
        return consult();
    }

    // The armed kind asked: counted, and a shot taken unless `after` still lets it pass. Out of line, so that the
    // inlined test above is all a NET_HOT caller carries (an allocation asks once per packet).
    [[NET_COLD]] constexpr bool consult() {
        ++consulted;
        if(remaining == 0) { return false; }
        if(after != 0) {
            --after;
            return false;
        }
        --remaining;
        ++fired;
        return true;
    }

    // THE one instance, which is what the note above always claimed and what
    // the code did not do.
    //
    // Each driver owned a `faults_` member instead, so the injector was
    // reachable from the driver and from nowhere else. Everything the enum
    // describes that lives in the STACK rather than in a driver - the packet
    // pool, the transmit staging ring, the DHCP client - therefore had no way
    // to consult it, and `pool_exhaust`, `stage_overflow` and `dhcp_expire`
    // were declared, named, accepted by the admin port, reported as "armed"
    // with a remaining count, and consumed by nothing at all. `fault
    // dhcp_expire 1` answered "fault armed" and then sat at `fired 0` for ever.
    //
    // A function-local static rather than a member: -fno-threadsafe-statics is
    // on (see Kvasir_SDK/cmake/compiler_common.cmake), so this is a plain
    // address with no guard variable, and the disabled specialisation below
    // makes every call site fold away entirely.
    static FaultInjectorT& instance() {
        static FaultInjectorT it{};
        return it;
    }
};

// The disabled specialisation: every member is still nameable so call sites do
// not need #ifdefs, but `armed`/`fire` are constant false and the compiler
// deletes the branch entirely.
template<>
struct FaultInjectorT<false> {
    static constexpr FaultKind     kind{FaultKind::none};
    static constexpr std::uint32_t remaining{0};
    static constexpr std::uint32_t fired{0};
    static constexpr std::uint32_t after{0};
    static constexpr std::uint32_t consulted{0};

    static void arm(FaultKind,
                    std::uint32_t,
                    std::uint32_t = 0) {}

    static void disarm() {}

    [[nodiscard]] static constexpr bool armed(FaultKind) { return false; }

    [[nodiscard]] static constexpr bool fire(FaultKind) { return false; }

    // Same shape as the enabled one, so a call site needs no #ifdef. Nothing is
    // stored: every member above is static constexpr, so this returns a
    // reference to an empty object and the compiler deletes the branch.
    static FaultInjectorT& instance() {
        static FaultInjectorT it{};
        return it;
    }
};

}   // namespace Kvasir::Net

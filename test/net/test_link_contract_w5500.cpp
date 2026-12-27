// The link driver contract (LinkContract.hpp) on W5500Raw, against the register-level model of the chip
// (W5500Harness.hpp) behind the fake queued SPI master, as test_w5500_raw.cpp drives it. The medium is the model's
// PHYCFGR.LNK; a held transmit is a SEND whose frame never gets out; a chip that stops working is the command queue
// that stops retiring (FaultKind::cmdQStall), which the driver's watchdog answers with a reset of the chip.
// A receive ring past full: the model keeps what fits and drops the rest unsaid, as the chip; the driver counts the
// ring it found without room for a full-size frame.
#include "LinkContract.hpp"
#include "W5500Harness.hpp"
#include "kvasir/Net/drivers/W5500_raw.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <vector>

namespace {

using LinkContract::Bytes;
using W5500Test::Chip;
using W5500Test::Spi;

struct SpiConfig : LinkContract::Config {
    static constexpr auto spiCeiling
      = Kvasir::Units::hertz(41'670'000);   // the fake master takes any clock
};

struct W5500Rig {
    using Clock  = W5500Test::Clock;
    using Driver = W5500Raw<Clock, Spi, W5500Test::ChipSelect, W5500Test::Reset, SpiConfig>;

    static constexpr std::string_view name             = "W5500Raw";
    static constexpr bool             readyFollowsLink = true;
    static constexpr bool             restarts         = true;
    static constexpr bool             countsInjectedTx = true;
    static constexpr bool             toldOfLoss       = true;
    // A lost link resets the chip (checkLinkDone), and the reset drops what is staged.
    static constexpr bool dropsStagedAtLoss = true;
    static constexpr bool reportsRxOverflow = false;
    // What the driver sees instead: a ring without room for one more full-size frame (ring_full_seen).
    static constexpr bool             infersRxOverflow = true;
    static constexpr std::string_view noRxOverflowReport{
      "the W5500 has no receive-overflow flag (DS 4.2 Sn_IR: SEND_OK, TIMEOUT, RECV, DISCON, CON; "
      "Sn_RX_RSR "
      "stops at the buffer size)"};
    // The warning lines of its cases (LinkContract.hpp).
    static constexpr std::array<std::string_view, 1> saysOfLoss{"w5500 raw: no link after"};
    static constexpr std::array<std::string_view, 1> saysOfBrokenChip{
      "w5500 raw: SPI command queue stalled"};
    static constexpr std::array<std::string_view, 1> saysOfHeldTransmit{"w5500 raw: send timeout"};
    static constexpr std::array<std::string_view, 1> saysOfRxOverflow{
      "w5500 raw: RX ring near full"};

    std::unique_ptr<Driver> eth;
    std::size_t             taken{0};   // entries of Chip::sent handed out already

    W5500Rig() {
        Clock::reset();
        Chip::clear();
        Spi::clear();
        Kvasir::Net::FaultInjectorT<true>::instance().disarm();
        eth = std::make_unique<Driver>(NetFuzz::testKey());
    }

    Driver& driver() { return *eth; }

    void pass() {
        eth->poll();
        Spi::turn();
        Clock::advance(std::chrono::microseconds{200});
    }

    void start() {}

    void inject(Bytes const& frame) const { (void)Chip::receive(frame); }

    std::vector<Bytes> sent() {
        std::vector<Bytes> frames(Chip::sent.begin() + static_cast<std::ptrdiff_t>(taken),
                                  Chip::sent.end());
        taken = Chip::sent.size();
        return frames;
    }

    void loseLink() { Chip::linkUp = false; }

    void restoreLink() { Chip::linkUp = true; }

    // No frame gets out, and no room for the next one: a frame lost to the send deadline is not the staging ring's.
    void holdTransmit(bool hold) {
        Chip::outAfterLooks = hold ? std::numeric_limits<int>::max() : 0;
        Chip::txBufferFull  = hold;
    }

    // While its SEND waits for the end, or for room, the driver reads nothing.
    static constexpr bool readsWhileHeld = false;

    // The one being written into the chip.
    static constexpr std::size_t leavesAfterItsAddress = 1;

    // The end of a transfer is found by the next look at the bus only, a pass later: the frame at the front of the
    // staging ring stays under way while the stack goes on.
    static bool transfersTakeTime(bool on) {
        Spi::foundByLook = on;
        return true;
    }

    void breakChip() {
        Kvasir::Net::FaultInjectorT<true>::instance().arm(Kvasir::Net::FaultKind::cmdQStall, 1);
    }

    [[nodiscard]] std::uint32_t restartCount() const { return eth->health().cmdQStalls; }

    static int chipResets() { return Chip::hardResets + Chip::softResets; }

    [[nodiscard]] std::uint32_t stageDrops() const { return eth->health().stageDrops; }

    [[nodiscard]] std::uint32_t injectedTxDrops() const { return eth->health().injectedDrops; }

    [[nodiscard]] std::uint32_t stageLost() const { return eth->health().stageLost; }

    // The model keeps what fits its ring and drops the rest, as the chip does.
    static std::size_t overflowReceive(std::vector<Bytes> const& frames) {
        return static_cast<std::size_t>(
          std::ranges::count_if(frames, [](Bytes const& frame) { return Chip::receive(frame); }));
    }

    [[nodiscard]] std::uint32_t rxOverflows() const { return eth->health().ringFullSeen; }

    // The ring's frames, and the one written into the chip behind a SEND not yet confirmed: out of the ring, its SEND
    // not issued (W5500Raw::stagedLen_) - a reset drops it unsent with them.
    [[nodiscard]] std::size_t staged() const {
        return eth->txStage.size() + (eth->stagedLen_ != 0 ? 1U : 0U);
    }
};

}   // namespace

int main() { return LinkContract::run<W5500Rig>(); }

// The link driver contract (LinkContract.hpp) on Ch390Raw, against the register-level model of the CH390
// (Ch390Harness.hpp) behind the fake queued SPI master, as test_ch390_raw.cpp drives it. The medium is the model's
// NSR.LINKST; a held transmit is a TXREQ that does not clear; a chip that stops working is the command queue that
// stops retiring (FaultKind::cmdQStall), which the driver's watchdog answers with a re-initialisation.
#include "Ch390Harness.hpp"
#include "LinkContract.hpp"
#include "kvasir/Net/drivers/Ch390/Ch390Raw.hpp"

#include <array>
#include <memory>

namespace {

using Ch390Test::Chip;
using Ch390Test::Spi;
using LinkContract::Bytes;

struct SpiConfig : LinkContract::Config {
    static constexpr auto spiCeiling
      = Kvasir::Units::hertz(12'500'000);   // the fake master takes any clock
};

struct Ch390Rig {
    using Clock  = Ch390Test::Clock;
    using Driver = Kvasir::Ch390::Ch390Raw<Clock, Spi, Ch390Test::ChipSelect, SpiConfig>;

    static constexpr std::string_view name             = "Ch390Raw";
    static constexpr bool             readyFollowsLink = true;
    static constexpr bool             restarts         = true;
    static constexpr bool             countsInjectedTx = true;
    static constexpr bool             toldOfLoss       = true;
    // A lost link restarts the chip (rxHaveStatus), and the restart drops what is staged.
    static constexpr bool dropsStagedAtLoss = true;
    // NSR.RXOV (DS 5.2), what the driver reads; the model's receive() refuses a frame past its ring.
    static constexpr bool reportsRxOverflow = true;
    static constexpr bool infersRxOverflow  = false;
    // The warning lines of its cases (LinkContract.hpp).
    static constexpr std::array<std::string_view, 1> saysOfLoss{"ch390: no link after"};
    static constexpr std::array<std::string_view, 1> saysOfBrokenChip{
      "ch390: SPI command queue stalled"};
    static constexpr std::array<std::string_view, 1> saysOfHeldTransmit{
      "ch390: transmit request pending"};
    static constexpr std::array<std::string_view, 0> saysOfRxOverflow{};

    std::unique_ptr<Driver> eth;
    std::size_t             taken{0};   // entries of Chip::sent handed out already

    Ch390Rig() {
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

    void holdTransmit(bool hold) { Chip::holdTransmit = hold; }

    // One chain at a time: the driver reads no frame while a transmit request is pending.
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

    static int chipResets() { return Chip::softResets; }

    [[nodiscard]] std::uint32_t stageDrops() const { return eth->health().stageDrops; }

    [[nodiscard]] std::uint32_t injectedTxDrops() const { return eth->health().injectedDrops; }

    [[nodiscard]] std::uint32_t stageLost() const { return eth->health().stageLost; }

    [[nodiscard]] std::size_t staged() const { return eth->txStage.size(); }

    // Into the model's ring one after the other, the driver not polled: the first ones fit, the rest it refuses.
    static std::size_t overflowReceive(std::vector<Bytes> const& frames) {
        return static_cast<std::size_t>(
          std::ranges::count_if(frames, [](Bytes const& frame) { return Chip::receive(frame); }));
    }

    [[nodiscard]] std::uint32_t rxOverflows() const { return eth->health().rxOverflows; }
};

}   // namespace

int main() { return LinkContract::run<Ch390Rig>(); }

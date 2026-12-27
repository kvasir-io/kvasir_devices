// The link driver contract (LinkContract.hpp) on Cyw43Raw, against the model of the CYW43439 and its firmware's end
// of F2 (Cyw43Harness.hpp), as test_cyw43_association.cpp drives it: power-on, firmware download, a join the
// firmware answers with the events of a good one. The medium is the association: lost with the firmware's link-down
// event, the joins after it unanswered until it is back. A held transmit is the firmware granting no bus credit; a
// chip that stops working is credit withheld for good (FaultKind::sendOkLost) - the driver's 2 s transmit bound
// answers it with a restart of the chip.
#include "Cyw43Harness.hpp"
#include "LinkContract.hpp"
#include "kvasir/Net/drivers/Cyw43/Cyw43Raw.hpp"

#include <array>
#include <memory>

// The driver's friend: what its staging ring holds.
struct Cyw43RawTestAccess {
    template<typename D>
    static std::size_t staged(D const& driver) {
        return driver.txStage.size();
    }
};

namespace {

using Cyw43Test::Chip;
using Cyw43Test::Firmware;
using LinkContract::Bytes;

// What the chip reports, by the firmware's numbers (test_cyw43_association.cpp).
Firmware::Event const authenticated{.type = 3};
Firmware::Event const linkUp{.type = 16, .flags = 1};
Firmware::Event const linkDown{.type = 16};
Firmware::Event const keyed{.type = 46, .status = 6};
Firmware::Event const ssidSet{.type = 0};

std::vector<Firmware::Event> const goodJoin{authenticated, linkUp, keyed, ssidSet};

struct Cyw43Rig {
    using Clock  = Cyw43Test::Clock;
    using Driver = Cyw43Raw<Clock,
                            Cyw43Test::Spi,
                            Cyw43Test::ChipSelect,
                            Cyw43Test::Power,
                            Cyw43Test::HostWake,
                            LinkContract::Config>;

    static constexpr std::string_view name             = "Cyw43Raw";
    static constexpr bool             readyFollowsLink = true;
    static constexpr bool             restarts         = true;
    static constexpr bool             countsInjectedTx = true;
    // A lost association rejoined on the same network keeps addresses and connections (Cyw43Raw::connect,
    // forgetAddressing): the stack is told only of another network.
    static constexpr bool toldOfLoss = false;
    // A lost association keeps what is staged for the rejoin.
    static constexpr bool             dropsStagedAtLoss = false;
    static constexpr bool             reportsRxOverflow = false;
    static constexpr bool             infersRxOverflow  = false;
    static constexpr std::string_view noRxOverflowReport{
      "the CYW43439 reports no frames its firmware dropped (DS: its interrupt register's overflow "
      "bits are the "
      "host's own F1-F3 writes)"};
    // The warning lines of its cases (LinkContract.hpp).
    static constexpr std::array<std::string_view, 3> saysOfLoss{"cyw43: link down",
                                                                "cyw43: connection lost",
                                                                "cyw43: join failed"};
    static constexpr std::array<std::string_view, 2> saysOfBrokenChip{"cyw43: TX made no progress",
                                                                      "cyw43: restart ("};
    // Credit withheld holds the control channel too: a rejoin's ioctl waits, and the join with it.
    static constexpr std::array<std::string_view, 2> saysOfHeldTransmit{
      "cyw43: ioctl send stalled",
      "cyw43: join trigger (setSsid) failed"};

    std::unique_ptr<Driver> eth;
    std::size_t             taken{0};   // entries of Firmware::sent handed out already
    Kvasir::Net::UdpSocket<typename Driver::Stack> nudge{};

    Cyw43Rig() {
        Clock::reset();
        Chip::clear();
        Cyw43Test::Spi::clear();
        Kvasir::Net::FaultInjectorT<true>::instance().disarm();
        Firmware::running = true;
        Firmware::joins   = {goodJoin};
        eth               = std::make_unique<Driver>(NetFuzz::testKey());
    }

    Driver& driver() { return *eth; }

    void pass() {
        eth->poll();
        Clock::advance(std::chrono::microseconds{200});
    }

    void start() { (void)eth->connect("home", "a passphrase"); }

    void inject(Bytes const& frame) const { Firmware::receive(frame); }

    std::vector<Bytes> sent() {
        std::vector<Bytes> frames;
        for(; taken < Firmware::sent.size(); ++taken) {
            Bytes frame;
            for(auto const octet : Firmware::sent[taken].ethernet) {
                frame.push_back(std::byte{octet});
            }
            frames.push_back(std::move(frame));
        }
        return frames;
    }

    // The association goes, and every join after it is met with silence until it is back.
    void loseLink() const {
        Firmware::joins.assign(Firmware::joinsSeen + 1, goodJoin);
        Firmware::joins.back().clear();
        Firmware::report(linkDown);
    }

    void restoreLink() const { Firmware::joins.assign(Firmware::joinsSeen + 1, goodJoin); }

    // Credit back: the chip's next frame carries it, and with nothing else to send that is a frame that is its header
    // (the model's own convention after a data frame) - without it a host left at no credit has nothing to send on.
    static void holdTransmit(bool hold) {
        Firmware::grantsCredit = !hold;
        if(!hold) { Firmware::queue(2, {}); }
    }

    static constexpr bool readsWhileHeld = true;

    // A frame goes to the bus whole, within a call.
    static constexpr std::size_t leavesAfterItsAddress = 0;

    // sendEthernet returns when the frame is over on the bus.
    static bool transfersTakeTime(bool /*on*/) { return false; }

    // Credit withheld for good from the next frame on, and a frame to stage: a datagram to the peer.
    void breakChip() {
        Kvasir::Net::FaultInjectorT<true>::instance().arm(Kvasir::Net::FaultKind::sendOkLost, 1);
        nudge = eth->openUdp(LinkContract::ourUdpPort + 7);
        (void)nudge.sendTo(
          Kvasir::Net::UdpEndpoint{LinkContract::peerAddress(), LinkContract::peerUdpPort},
          std::span<std::byte const>{LinkContract::payloadOf(9, 20)});
    }

    [[nodiscard]] std::uint32_t restartCount() const { return eth->health().chipRestarts; }

    static int chipResets() { return Chip::powerUps; }

    [[nodiscard]] std::uint32_t stageDrops() const { return eth->health().txDrops; }

    [[nodiscard]] std::uint32_t injectedTxDrops() const { return eth->health().injectedDrops; }

    [[nodiscard]] std::uint32_t stageLost() const { return eth->health().stageLost; }

    [[nodiscard]] std::size_t staged() const { return Cyw43RawTestAccess::staged(*eth); }
};

}   // namespace

int main() { return LinkContract::run<Cyw43Rig>(); }

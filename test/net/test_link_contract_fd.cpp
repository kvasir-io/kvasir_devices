// The link driver contract (LinkContract.hpp) on FdLink (drivers/Linux/FdLink.hpp): the wire is a socket pair that
// keeps message boundaries, as in test_fd_link.cpp; the test holds the other end. A lost link is that end closing
// (the driver reads its end of file), and the link back is a new pair attached. There is no chip to restart.
#include "LinkContract.hpp"
#include "kvasir/Net/drivers/Linux/FdLink.hpp"

#include <array>
#include <memory>
#include <sys/socket.h>
#include <unistd.h>

namespace {

using LinkContract::Bytes;

struct Wire {
    int ours{-1};
    int peer{-1};

    Wire() {
        std::array<int, 2> ends{};
        if(::socketpair(AF_UNIX, SOCK_SEQPACKET | SOCK_NONBLOCK | SOCK_CLOEXEC, 0, ends.data())
           == 0)
        {
            ours = ends[0];
            peer = ends[1];
        }
    }

    Wire(Wire const&)            = delete;
    Wire& operator=(Wire const&) = delete;

    ~Wire() {
        if(ours >= 0) { ::close(ours); }
        if(peer >= 0) { ::close(peer); }
    }
};

struct FdRig {
    using Clock  = NetFuzz::FuzzClock;
    using Driver = Kvasir::Linux::FdLink<Clock, LinkContract::Config>;

    static constexpr std::string_view name             = "FdLink";
    static constexpr bool             readyFollowsLink = true;
    static constexpr bool             restarts         = false;
    static constexpr bool             countsInjectedTx = true;
    static constexpr bool             toldOfLoss       = true;
    // A failed descriptor drops what is staged (descriptorFailed).
    static constexpr bool             dropsStagedAtLoss = true;
    static constexpr bool             reportsRxOverflow = false;
    static constexpr bool             infersRxOverflow  = false;
    static constexpr std::string_view noRxOverflowReport{
      "a descriptor has no receive ring of the driver's: what the kernel's queue drops it counts "
      "itself"};
    // The warning lines of its cases (LinkContract.hpp).
    static constexpr std::array<std::string_view, 1> saysOfLoss{"fdlink: the descriptor failed"};
    static constexpr std::array<std::string_view, 0> saysOfHeldTransmit{};

    std::unique_ptr<Wire>   wire = std::make_unique<Wire>();
    std::unique_ptr<Driver> link;
    bool                    holding{false};

    FdRig() {
        Clock::reset();
        Kvasir::Net::FaultInjectorT<true>::instance().disarm();
        link = std::make_unique<Driver>(NetFuzz::testKey());
    }

    Driver& driver() { return *link; }

    void pass() {
        link->poll();
        Clock::advance(std::chrono::milliseconds{1});
    }

    void start() { link->attach(wire->ours); }

    void inject(Bytes const& frame) const { (void)::write(wire->peer, frame.data(), frame.size()); }

    std::vector<Bytes> sent() {
        std::vector<Bytes> frames;
        if(holding || wire->peer < 0) { return frames; }
        for(;;) {
            Bytes      frame(2048);
            auto const count = ::read(wire->peer, frame.data(), frame.size());
            if(count <= 0) { break; }
            frame.resize(static_cast<std::size_t>(count));
            frames.push_back(std::move(frame));
        }
        return frames;
    }

    // The test's end goes away: the driver reads its end of file and takes the link down.
    void loseLink() {
        ::close(wire->peer);
        wire->peer = -1;
    }

    // The application's part: the descriptor it got back from the driver is closed, a new one attached.
    void restoreLink() {
        (void)link->detach();
        wire = std::make_unique<Wire>();
        link->attach(wire->ours);
    }

    // The kernel's queue fills when nobody reads the other end, and the driver's end then says "try again": reading
    // stops, and the queue is made as small as the kernel allows (about two frames, test_fd_link.cpp).
    void holdTransmit(bool hold) {
        holding = hold;
        if(hold) {
            int const smallest = 1;
            (void)::setsockopt(wire->ours, SOL_SOCKET, SO_SNDBUF, &smallest, sizeof(smallest));
        }
    }

    static constexpr bool readsWhileHeld = true;

    // A frame is written whole, within a call.
    static constexpr std::size_t leavesAfterItsAddress = 0;

    // write() returns when the kernel has the frame.
    static bool transfersTakeTime(bool /*on*/) { return false; }

    [[nodiscard]] std::uint32_t stageDrops() const { return link->health().stageDrops; }

    [[nodiscard]] std::uint32_t injectedTxDrops() const { return link->health().injectedDrops; }

    [[nodiscard]] std::uint32_t stageLost() const { return link->health().stageLost; }

    [[nodiscard]] std::size_t staged() const { return link->txStage.size(); }
};

}   // namespace

int main() { return LinkContract::run<FdRig>(); }

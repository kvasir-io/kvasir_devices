#pragma once
// A link driver over one file descriptor that carries whole Ethernet frames: one frame per read, one per write, no
// frame check sequence. A TAP device, a packet socket and a datagram socket pair all behave like that
// (drivers/Linux/Open.hpp opens the first two), so the stack runs as an ordinary process with the kernel - or a
// test - as its wire. Same place in the tree as W5500Raw, Tc6Raw, Ch390Raw and Cyw43Raw, and the same application
// API: application code chooses a driver by the header it includes.
//
// The descriptor is the caller's: attach() takes it (non-blocking, open), detach() gives it back. The driver never
// opens, configures or closes one, so the process that runs the stack needs no privilege of its own - whoever
// created the device hands the descriptor over.
//
// poll() never blocks. The application's loop waits between passes with wait(), which sleeps until a frame can be
// read, a staged one can be written, or the timeout runs out - a host loop must not spin.
//
// THE INVARIANT, as in the other drivers: every wait is bounded and every bound that fires is counted in Health.
// A read or write the descriptor refuses for good (anything but "try again") takes the link down, counted; the
// application attaches a descriptor again when it has one.

#include "kvasir/Net/CounterFields.hpp"
#include "kvasir/Net/FaultInjection.hpp"
#include "kvasir/Net/FunctionRef.hpp"
#include "kvasir/Net/LinkDriver.hpp"
#include "kvasir/Net/NetStack.hpp"
#include "kvasir/Net/TxStagingRing.hpp"

#include <array>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <poll.h>
#include <span>
#include <unistd.h>

namespace Kvasir::Linux {

// How the driver reads and writes its descriptor: the kernel's read() and write(). A program that is its own
// network - a simulation that wants thousands of runs a second - gives the driver's traits another one with the
// same contract and no system call: a whole frame a call; a negative count with errno EAGAIN for "nothing there"
// and "no room now"; zero from a read for "the other end is gone".
struct PosixIo {
    static auto read(int                  descriptor,
                     std::span<std::byte> into) {
        return ::read(descriptor, into.data(), into.size());
    }

    static auto write(int                        descriptor,
                      std::span<std::byte const> from) {
        return ::write(descriptor, from.data(), from.size());
    }
};

struct DefaultTraits {
    // Frames one pass reads before it goes on to transmit, and frames it writes before it returns: a flood on
    // either side cannot keep poll() from coming back.
    static constexpr int receiveBatchFrames  = 16;
    static constexpr int transmitBatchFrames = 16;

    // serviceSlow's period (ARP, neighbour discovery, address configuration), as the hardware drivers run it.
    static constexpr std::chrono::milliseconds slowService{4};

    // What a read and a write of the descriptor are (PosixIo above).
    using Io = PosixIo;
};

// Which way a frame went, as the observer is told.
enum class Direction : std::uint8_t { in, out };

template<typename Clock_, typename Config_, typename DriverTraits = DefaultTraits>
struct FdLink
  : Kvasir::Net::LinkDriverBase<FdLink<Clock_, Config_, DriverTraits>,
                                Kvasir::Net::NetStack<Clock_, Config_>> {
    using Config     = Config_;
    using Clock      = Clock_;
    using time_point = typename Clock::time_point;
    using Stack      = Kvasir::Net::NetStack<Clock, Config>;
    using Traits     = Kvasir::Net::net_traits_of_t<Config>;

    static_assert(Kvasir::Net::validateMacIsAValue<Config>());

    static constexpr bool hasDhcp    = Stack::hasDhcp;
    static constexpr bool wantDhcpv6 = Stack::wantDhcpv6;

    static constexpr int receiveBatchFrames  = DriverTraits::receiveBatchFrames;
    static constexpr int transmitBatchFrames = DriverTraits::transmitBatchFrames;
    static_assert(receiveBatchFrames >= 1 && transmitBatchFrames >= 1,
                  "a pass moves at least one frame");

    // Destination, source and type: the header every frame starts with. The descriptor carries nothing in front of
    // it (no packet information header, no virtio header) and no frame check sequence behind it.
    static constexpr std::size_t ethernetHeaderBytes = 14;
    static constexpr std::size_t maximumFrameBytes   = Traits::ipMtu + ethernetHeaderBytes;
    // A read asks for one byte more than the link carries, so that a longer frame is seen as longer and not as a
    // full-size one (a datagram read cuts what does not fit and says nothing).
    static constexpr std::size_t readBytes = maximumFrameBytes + 1;
    static_assert(readBytes <= Traits::ethMtu,
                  "a full frame and the byte behind it must fit a packet slot");

    Stack stack;

    Kvasir::Net::HostContext<Traits>& host{stack.host};

    // The application API - openUdp, connectTcp, tcpListen, accept, the multicast joins - is LinkDriverBase's
    // (LinkDriver.hpp), the same on every driver.

    // Sees every frame the descriptor carried, as it was on the wire: each one read, before any check or drop, and
    // each one written. A capture file or a checker hangs here; nobody by default.
    Kvasir::Net::FunctionRef<void(std::span<std::byte const>, Direction)> observer{};

    // Outbound frames the descriptor did not take yet (its queue was full): they leave in order on a later pass.
    Kvasir::Net::TxStagingRing<Traits> txStage{};

    explicit FdLink(Kvasir::Net::SecretKey key) : stack{key} {
        stack.host.packetSink
          = Kvasir::Net::PacketSink<Traits>::template bind<&FdLink::stagePacket>(*this);
        stack.host.stagesInto(txStage);
    }

    // ----- the descriptor --------------------------------------------------------------------------------------

    // The link comes up on `descriptor`. `mac` replaces Config::mac for this run: two processes on one network
    // need two hardware addresses and one binary.
    void attach(int                                    descriptor,
                std::optional<Kvasir::Net::MacAddress> mac = std::nullopt) {
        descriptor_ = descriptor;
        host.mac    = mac ? *mac : Config::mac;
        if constexpr(!hasDhcp) {
            host.ip      = Config::ipConfig.ownIp;
            host.gateway = Config::ipConfig.gateway;
            host.subnet  = Config::ipConfig.subnetMask;
        }
        auto const now = Clock::now();
        slowServiceAt_ = now;
        ready_         = true;
        stack.onLinkUp(now);
    }

    // The link goes down: everything learned on it is dropped (NetStack::onLinkLost) and the staged frames with it.
    // Returns the descriptor, which is the caller's again.
    int detach() {
        int const descriptor = descriptor_;
        if(ready_) {
            ready_ = false;
            health_.stageLost += static_cast<std::uint32_t>(txStage.clear());
            stack.onLinkLost(Clock::now());
        }
        descriptor_ = -1;
        return descriptor;
    }

    [[nodiscard]] int descriptor() const { return descriptor_; }

    [[nodiscard]] bool ready() const { return ready_; }

    // Sleep until the descriptor has a frame to read, can take a staged one, or `timeout` has passed; true when it
    // was the descriptor. (The kernel's poll(): for a descriptor of the kernel's, whatever DriverTraits::Io is.) For the application's loop only: nothing in the driver or the stack calls it. Without a
    // descriptor it only sleeps.
    [[nodiscard]] bool wait(std::chrono::milliseconds timeout) const {
        pollfd waitFor{.fd
                       = descriptor_,   // a negative one is ignored by poll(): the call is a sleep
                       .events  = static_cast<short>(POLLIN | (txStage.empty() ? 0 : POLLOUT)),
                       .revents = 0};
        return ::poll(&waitFor, 1, static_cast<int>(timeout.count())) > 0;
    }

    // ----- counters --------------------------------------------------------------------------------------------

    struct Health {
        std::uint32_t framesRead{};
        std::uint32_t framesWritten{};
        std::uint32_t stageDrops{};
        std::uint32_t injectedDrops{};
        std::uint32_t rxInjectedDrops{};
        std::uint32_t rxOversize{};
        std::uint32_t rxRunts{};
        std::uint32_t rxCopied{};
        std::uint32_t txRefused{};
        std::uint32_t descriptorFailures{};
        std::uint32_t stageLost{};

        static constexpr auto fields() {
            using F = Kvasir::Net::CounterField<Health>;
            return std::array{
              F{"frames_read", &Health::framesRead, "frames read from the descriptor", true},
              F{"frames_written", &Health::framesWritten, "frames written to the descriptor", true},
              F{"stage_drops", &Health::stageDrops, "outbound frame dropped, staging full"},
              F{"injected_drops",
                &Health::injectedDrops,
                "outbound frame dropped by fault injection"},
              F{"rx_injected_drops",
                &Health::rxInjectedDrops,
                "inbound frame dropped by fault injection"},
              F{"rx_oversize",
                &Health::rxOversize,
                "inbound frame longer than the link carries; dropped"},
              F{"rx_runts",
                &Health::rxRunts,
                "inbound frame shorter than an Ethernet header; dropped"},
              F{"rx_copied",
                &Health::rxCopied,
                "inbound frame copied: the packet pool had no slot for it", true},
              F{"tx_refused",
                &Health::txRefused,
                "the descriptor's queue was full; the frame stayed staged", true},
              F{"descriptor_failures",
                &Health::descriptorFailures,
                "a read or write failed for good; the link went down"},
              F{"stage_lost", &Health::stageLost, "staged frames dropped as the link went down"}
            };
        }
    };

    [[nodiscard]] Health health() const { return health_; }

    [[nodiscard]] bool healthy() const { return health_.descriptorFailures == 0; }

    // Fault injection state (compiled out unless Traits::faultInjection).
    [[nodiscard]] Kvasir::Net::FaultInjectorT<Traits::faultInjection>& faults() {
        return Kvasir::Net::FaultInjectorT<Traits::faultInjection>::instance();
    }

    // ----- the pass --------------------------------------------------------------------------------------------

    void poll() {
        if(!ready_) { return; }
        auto const now = Clock::now();

        receive(now);
        if(!ready_) { return; }

        // TCP drives the data path - service it every pass for latency; the housekeeping layers at their rate.
        stack.serviceFast(now);
        if(now >= slowServiceAt_) {
            slowServiceAt_ = now + DriverTraits::slowService;
            stack.serviceSlow(now);
            // Frames out, nothing in, the neighbour asked and silent (Net/LinkSilence.hpp; counted by the stack).
            // A descriptor has nothing to re-initialise: the verdict is taken, and the next frame in lifts it.
            (void)stack.silentLinkRestart();
        }

        // After the services, so that what this pass answered leaves in this pass.
        transmit();
    }

private:
    int        descriptor_{-1};
    bool       ready_{false};
    time_point slowServiceAt_{};
    Health     health_{};

    std::array<std::byte, readBytes> rxScratch_{};

    bool stagePacket(Kvasir::Net::Packet<Traits>&& frame) {
        if(!ready_) { return false; }
        // Fault injection: drop the frame as if the wire ate it. Reported as sent: the loss must be invisible here.
        if(faults().fire(Kvasir::Net::FaultKind::txDrop)) {
            ++health_.injectedDrops;
            return true;
        }
        if(txStage.push(std::move(frame))) { return true; }
        ++health_.stageDrops;
        return false;
    }

    // "Try again later": nothing to read, or no room to write. Everything else is a failure of the descriptor.
    [[nodiscard]] static bool wouldBlock(int error) {
#if EAGAIN != EWOULDBLOCK
        // POSIX lets the two differ; where they are one value (Linux) naming both is a comparison said twice.
        if(error == EWOULDBLOCK) { return true; }
#endif
        return error == EAGAIN || error == ENOBUFS;
    }

    void descriptorFailed() {
        ++health_.descriptorFailures;
        NET_LOG_W("fdlink: the descriptor failed - link down");
        ready_ = false;
        health_.stageLost += static_cast<std::uint32_t>(txStage.clear());
        stack.onLinkLost(Clock::now());
    }

    void receive(time_point now) {
        for(int frames = 0; frames < receiveBatchFrames; ++frames) {
            // Straight into a pool packet when there is one: a datagram then stays in that packet up to the
            // application. Without one the frame is still read - into the scratch buffer, parsed in place - because
            // the frame that frees pool slots (an answer the stack is waiting for) may be the next one.
            auto       packet = host.pool->allocate(readBytes);
            auto const into   = packet ? packet.data() : std::span<std::byte>{rxScratch_};
            auto const count  = DriverTraits::Io::read(descriptor_, into);
            if(count < 0) {
                if(errno == EINTR) { continue; }
                if(!wouldBlock(errno)) { descriptorFailed(); }
                return;
            }
            auto const length = static_cast<std::size_t>(count);
            if(length == 0) {
                // A stream-like descriptor at its end (the peer of a socket pair closed): the wire is gone.
                descriptorFailed();
                return;
            }
            ++health_.framesRead;
            observer(into.first(length), Direction::in);
            if(length > maximumFrameBytes) {
                ++health_.rxOversize;
                continue;
            }
            if(length < ethernetHeaderBytes) {
                ++health_.rxRunts;
                continue;
            }
            if(faults().fire(Kvasir::Net::FaultKind::rxDrop)) {
                ++health_.rxInjectedDrops;
                continue;
            }
            if(packet) {
                packet.shrink(length);
                stack.onFrame(std::move(packet), now);
            } else {
                ++health_.rxCopied;
                stack.onFrame(into.first(length), now);
            }
            if(!ready_) { return; }
        }
    }

    void transmit() {
        for(int frames = 0; frames < transmitBatchFrames; ++frames) {
            auto* const frame = txStage.front();
            if(frame == nullptr) { return; }
            auto const bytes = frame->data();
            auto const count = DriverTraits::Io::write(descriptor_, bytes);
            if(count < 0) {
                if(errno == EINTR) { continue; }
                if(wouldBlock(errno)) {
                    ++health_.txRefused;
                } else {
                    descriptorFailed();
                }
                return;
            }
            ++health_.framesWritten;
            observer(bytes, Direction::out);
            txStage.pop();
        }
    }
};

}   // namespace Kvasir::Linux

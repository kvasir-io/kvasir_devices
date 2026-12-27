#pragma once

#include "../Log.hpp"
#include "Backend.hpp"
#include "Descriptors.hpp"
#include "Hot.hpp"
#include "kvasir/Util/Config.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cassert>
#include <chrono>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <kvasir/Atomic/Queue.hpp>
#include <kvasir/Util/Periodic.hpp>
#include <optional>
#include <ranges>
#include <span>
#include <string_view>
#include <utility>

namespace Kvasir::USB {

// Standard requests addressed to one endpoint: GET_STATUS and SET/CLEAR_FEATURE(ENDPOINT_HALT).
// Endpoint provides address, halted, halt() and clearHalt().
template<typename Derived,
         typename Endpoint>
bool handleEndpointRequest(SetupPacket const& pkt) {
    using Direction = SetupPacket::Direction;
    using Request   = SetupPacket::Request;

    if(pkt.type() != SetupPacket::Type::standard
       || pkt.recipient() != SetupPacket::Recipient::endpoint || pkt.wIndex != Endpoint::address)
    {
        return false;
    }
    switch(pkt.bRequest) {
    case Request::getStatus:
        {
            if(pkt.direction() != Direction::deviceToHost) { return false; }
            std::array<std::byte, 2> const status{static_cast<std::byte>(Endpoint::halted)};
            return Derived::ep0INDataPhase(status, pkt.wLength);
        }
    case Request::setFeature:
    case Request::clearFeature:
        {
            if(pkt.direction() != Direction::hostToDevice || pkt.wValue != 0 /* ENDPOINT_HALT */) {
                return false;
            }
            if(pkt.bRequest == Request::setFeature) {
                Endpoint::halt();
            } else {
                Endpoint::clearHalt();
            }
            Derived::acknowledgeSetupRequest();
            using namespace std::string_view_literals;
            UC_LOG_D("USB: EP{:#04x} halt {}",
                     Endpoint::address,
                     pkt.bRequest == Request::setFeature ? "set"sv : "cleared"sv);
            return true;
        }
    default: return false;
    }
}

}   // namespace Kvasir::USB

namespace Kvasir::USB::Detail {

// SET_INTERFACE on one interface: alternate setting 0 is the only one, and selecting it resets the
// interface's endpoints (restart).
// Restart is a template argument (a function), so the call is direct.
template<typename Derived,
         auto Restart>
bool handleSetInterface(SetupPacket const& pkt,
                        std::size_t        interfaceNumber) {
    bool const toInterface = pkt.recipient() == SetupPacket::Recipient::interface;
    if(pkt.type() != SetupPacket::Type::standard || !toInterface
       || pkt.direction() != SetupPacket::Direction::hostToDevice
       || pkt.bRequest != SetupPacket::Request::setInterface || pkt.wIndex != interfaceNumber
       || pkt.wValue != 0)
    {
        return false;
    }
    Restart();
    Derived::acknowledgeSetupRequest();
    return true;
}

// How much one arm of an endpoint may carry: a packet, unless the backend says more
// (Endpoint::maxTransfer, Backend.hpp). A whole number of packets.
template<typename EP>
inline constexpr std::size_t maxTransferOf
  = static_cast<std::size_t>(KVASIR_CONFIG_OR(EP, maxTransfer, maxPacketSize));

// A size the host sees as "more follows": a whole number of full packets.
constexpr bool endsOnPacketBoundary(std::size_t size) {
    return size != 0 && size % maxPacketSize == 0;
}

// The IN half of a bulk function.
//
//   Framed = true    send() is one message. A message that is empty or fills its last packet is
//                    followed by a zero-length packet, so the host's read returns exactly that
//                    message. Message lengths are queued next to the ring, so the next message can
//                    be written while the current one is going out.
//   Framed = false   a byte stream; flush() ends the host's transfer.
//
//   ShortMessages    framed, and every message one packet at most, read by the host with a read of one packet
//                    each (CMSIS-DAP v2: the host reads its packet size, 64 bytes, per response): a message that
//                    fills its packet ends the host's transfer by itself, and no zero-length packet follows it - one
//                    would be the next read's, an empty message.
//
// The application fills the ring, the interrupt empties it (single producer, single consumer).
// As many packets as the controller takes at once (EP::queueDepth) are kept armed, so where that
// is more than one the host never has to wait for the interrupt between two packets.
//
// Stopping takes the endpoint's packets back and resets its data toggle; sending resumes once the
// controller has let go of them - at once, or in abortDone() where cancelling is a request
// (EP::asyncCancel). A halt clear hands the unsent packets over again and keeps the ring: nothing
// lost, nothing repeated. SET_CONFIGURATION, SET_INTERFACE and a bus reset drop everything.
template<typename Derived,
         std::size_t EndpointNumber,
         std::size_t MaxMessageSize,
         bool        Framed,
         std::size_t RingBytes     = 0,
         bool        ShortMessages = false>
struct BulkInEndpoint {
    using EP
      = EndpointOf<Derived, EndpointNumber, EndpointDirection::in, EndpointTransferType::bulk>;

    static constexpr std::uint8_t address
      = makeEndpointAddress(EndpointDirection::in, static_cast<std::uint8_t>(EndpointNumber));

    // Framed: room for one message being sent and one being written - unless the config says
    // otherwise (Config::sendRingSize), down to one message: send() then waits for the last one.
    static constexpr std::size_t ringSize
      = RingBytes != 0 ? RingBytes : (Framed ? 2 * MaxMessageSize + 1 : MaxMessageSize);
    static_assert(ringSize > MaxMessageSize || !Framed,
                  "the send ring has to hold a whole message (a ring of N holds N - 1 bytes)");
    static_assert(!ShortMessages || (Framed && MaxMessageSize <= maxPacketSize),
                  "short messages are framed, each one packet at most");

    // What one arm carries: a packet on most controllers, a run of them where the controller
    // splits a transfer into packets itself.
    static constexpr std::size_t transferSize = maxTransferOf<EP>;
    static_assert(transferSize % maxPacketSize == 0 && transferSize != 0);

    // How many messages may be queued at once.
    static constexpr std::size_t maxQueuedMessages = 4;

    // How many packets may be with the controller.
    static constexpr std::uint8_t buffersPerEndpoint = static_cast<std::uint8_t>(EP::queueDepth);

    using RingType  = Kvasir::Atomic::Queue<std::byte, ringSize>;
    using SizeQueue = Kvasir::Atomic::
      Fifo<std::uint32_t, maxQueuedMessages, Kvasir::Atomic::OverflowPolicyIgnore>;

    static inline RingType ring{};

    // One staging buffer per packet with the controller: it stays there until it is sent, for a
    // replay.
    // Word aligned: a backend that takes a transfer in place lets its controller read from here.
    alignas(4) static inline std::array<std::array<std::byte,
                                                   transferSize>,
                                        buffersPerEndpoint> packets{};
    static inline std::array<std::uint16_t, buffersPerEndpoint> packetSizes{};
    // How much of a slot went out before a cancel took the rest back (only a controller that
    // splits a transfer into packets ever sends part of one).
    static inline std::array<std::uint16_t, buffersPerEndpoint> packetOffsets{};
    static inline std::uint8_t nextSlot{};   // where the next packet is put together

    // The packet put together in packets[nextSlot] and not yet handed over.
    static inline std::size_t stagedSize{};
    static inline bool        stagedEndsMessage{false};
    static inline bool        halted{false};
    static inline bool        restartPending{false};
    static inline bool        replayUnsent{false};   // for abortDone(): hand the unsent over again

    // Byte stream only: flush() was called, and whether the last packet was full - only then
    // does the host need a zero-length packet to see the end.
    static inline bool endOfTransferPending{false};
    static inline bool lastPacketFull{false};

    // Framed only: the length of each queued message, and what is left of the one going out.
    // The message stays open until the packet that ends the host's transfer is handed over.
    static inline std::conditional_t<Framed, SizeQueue, std::monostate> messageSizes{};
    static inline std::uint32_t                                         messageBytesLeft{};
    static inline bool                                                  messageOpen{false};

    // Hands the next packets to the controller. Runs in the interrupt, or from the application with
    // the interrupt masked. One packet a pass, each one handed over freeing its slot for the next, until
    // the controller has no free buffer or nothing is left: a loop rather than a call per packet (the
    // static stack bound, cmake/tools/stack_bound.py, would count a recursion once per level).
    [[USB_HOT]] static void armNext() {
        while(armOne_()) {}
    }

    // One packet, or the end of a transfer: true when one was handed over and another may follow.
    [[USB_HOT]] static bool armOne_() {
        if(halted || restartPending || !Derived::isConfigured()) { return false; }
        // Asked of the controller, not counted: two completions can raise a single interrupt.
        auto const free = EP::freeBuffers();
        if(std::ranges::none_of(free, std::identity{})) { return false; }
        if(stagedSize == 0) {
            if constexpr(Framed) {
                if(!messageOpen) {
                    if(!messageSizes.popInto(messageBytesLeft)) { return false; }
                    messageOpen = true;
                }
            }
            std::size_t size = std::min(ring.size(), transferSize);
            if constexpr(Framed) { size = std::min<std::size_t>(size, messageBytesLeft); }
            if(size == 0) { return endTransfer(free); }
            std::span<std::byte> chunk{packets[nextSlot].data(), size};
            if(!ring.popInto(chunk)) { return false; }
            stagedSize = size;
            if constexpr(Framed) {
                messageBytesLeft -= static_cast<std::uint32_t>(size);
                stagedEndsMessage = messageBytesLeft == 0;
            }
        }
        if(!handOver(stagedSize, free)) { return false; }
        if constexpr(Framed) {
            // A full last packet leaves the message open until a zero-length packet follows - unless the host
            // reads a packet per message.
            if(stagedEndsMessage && (ShortMessages || !endsOnPacketBoundary(stagedSize))) {
                messageOpen = false;
            }
        } else {
            lastPacketFull = endsOnPacketBoundary(stagedSize);
        }
        stagedSize = 0;
        // The controller has its copy, so the slot is free for the next packet.
        return true;
    }

    // With nothing left to send: the host sees the end of a transfer in a short packet, so an
    // empty message, or a transfer whose last packet was full, takes a zero-length packet. True
    // when a framed message's zero-length packet went out (the next message may follow).
    static bool endTransfer(typename EP::FreeBuffers const& free) {
        if constexpr(Framed) {
            if(messageOpen && handOver(0, free)) {
                messageOpen = false;
                return true;
            }
        } else {
            if(!endOfTransferPending) { return false; }
            if(lastPacketFull && !handOver(0, free)) { return false; }
            endOfTransferPending = false;
            lastPacketFull       = false;
        }
        return false;
    }

    // Hands what is in the current slot to the controller and moves on to the other slot.
    // In place where the backend can (the slot stays as it is until the transfer is over or taken
    // back, which is what tryTransferInPlace asks), copied otherwise.
    [[USB_HOT]] static bool arm(std::span<std::byte const>      data,
                                typename EP::FreeBuffers const& free) {
        if constexpr(requires { EP::template tryTransferInPlace<true>(data, free); }) {
            return EP::template tryTransferInPlace<true>(data, free);
        } else {
            return EP::template tryTransfer<true>(data, free);
        }
    }

    static bool handOver(std::size_t                     size,
                         typename EP::FreeBuffers const& free) {
        if(!arm(std::span{packets[nextSlot]}.first(size), free)) { return false; }
        packetSizes[nextSlot]   = static_cast<std::uint16_t>(size);
        packetOffsets[nextSlot] = 0;
        nextSlot                = static_cast<std::uint8_t>((nextSlot + 1) % buffersPerEndpoint);
        return true;
    }

    // The transfers an abort took back, in the order they were armed. Of the first, a controller
    // that splits transfers into packets may already have sent some: those are not sent again.
    static void handOverAgain(std::uint8_t count,
                              std::size_t  alreadySent) {
        for(std::uint8_t i = 0; i != count; ++i) {
            std::uint8_t const slot = static_cast<std::uint8_t>(
              (nextSlot + buffersPerEndpoint - count + i) % buffersPerEndpoint);
            // What an earlier cancel found sent stays sent.
            std::size_t const skip
              = std::min<std::size_t>(packetOffsets[slot] + (i == 0 ? alreadySent : 0),
                                      packetSizes[slot]);
            packetOffsets[slot] = static_cast<std::uint16_t>(skip);
            if(!arm(std::span{packets[slot]}.first(packetSizes[slot]).subspan(skip),
                    EP::freeBuffers()))
            {
                return;
            }
        }
    }

    static void bufferDone() { armNext(); }

    // What the packets still with the controller carry: the last armedBuffers() handed over, as they were armed, less
    // what a cancel found sent of one. 0 with none armed, or with only a zero-length one.
    static std::size_t armedBytes() {
        std::size_t const armed = std::min<std::size_t>(EP::armedBuffers(), buffersPerEndpoint);
        std::size_t       bytes{};
        for(std::size_t i = 0; i != armed; ++i) {
            std::size_t const slot
              = (nextSlot + buffersPerEndpoint - armed + i) % buffersPerEndpoint;
            // in size_t: two uint16_t would subtract as int
            std::size_t const size = packetSizes[slot];
            bytes += size - std::min<std::size_t>(packetOffsets[slot], size);
        }
        return bytes;
    }

    // Consumer-side flush: safe against the application filling the ring.
    static void dropQueued() {
        std::byte discard{};
        while(ring.popInto(discard)) {}
        if constexpr(Framed) {
            std::uint32_t size{};
            while(messageSizes.popInto(size)) {}
            messageOpen      = false;
            messageBytesLeft = 0;
        }
        stagedSize           = 0;
        endOfTransferPending = false;
        lastPacketFull       = false;
    }

    // Takes the endpoint's packets back from the controller.
    static void abortTransfers(bool keepQueued) {
        restartPending = true;
        replayUnsent   = keepQueued;
        if constexpr(EP::asyncCancel) {
            EP::cancel();
            if(!keepQueued) { dropQueued(); }
        } else {
            auto const unsent = EP::cancel();
            if(!keepQueued) { dropQueued(); }
            finishCancel(unsent);
        }
    }

    // SET_CONFIGURATION and SET_INTERFACE: everything in flight is dropped, and a halt ends - "the
    // Halt feature is reset to zero after either a SetConfiguration() or SetInterface() request
    // even if the requested configuration or interface is the same" (USB 2.0, 9.4.5).
    static void stop() {
        if(std::exchange(halted, false)) { EP::clearStall(); }
        abortTransfers(false);
    }

    static void busReset() {
        halted         = false;
        restartPending = false;
        replayUnsent   = false;
        dropQueued();
        static_cast<void>(EP::cancel());
        EP::reset();
    }

    // The controller has let go: unsent is how many armed packets it never sent.
    static void finishCancel(std::size_t unsent) {
        std::size_t const alreadySent = [] {
            if constexpr(requires { EP::sentOfCancelled(); }) {
                return EP::sentOfCancelled();
            } else {
                return std::size_t{0};
            }
        }();
        EP::resetDataToggle();
        auto const replay
          = static_cast<std::uint8_t>(std::exchange(replayUnsent, false) ? unsent : 0);
        if(std::exchange(restartPending, false) && Derived::isConfigured() && !halted) {
            handOverAgain(replay, alreadySent);
            armNext();
        }
    }

    // Only where cancelling is a request (EP::asyncCancel): the controller's answer.
    static void abortDone() {
        if constexpr(EP::asyncCancel) { finishCancel(EP::cancelComplete()); }
    }

    static void halt() {
        halted = true;
        EP::stall();
    }

    static void clearHalt() {
        halted = false;
        EP::clearStall();
        abortTransfers(true);
    }

    // ---- what the application calls ----------------------------------------------------------

    static std::size_t writeAvailable() { return ring.max_size() - ring.size(); }

    // A byte stream: takes as much as the ring has room for and returns how much that was.
    [[USB_HOT]] static std::size_t write(std::span<std::byte const> data)
        requires(!Framed)
    {
        auto const chunk = data.first(std::min(writeAvailable(), data.size()));
        if(!chunk.empty()) { ring.push(chunk); }
        Derived::withIsrMasked([] { armNext(); });
        return chunk.size();
    }

    // Ends the host's current transfer once everything written so far has gone out.
    [[USB_HOT]] static void flush()
        requires(!Framed)
    {
        Derived::withIsrMasked([] {
            endOfTransferPending = true;
            armNext();
        });
    }

    // Whether a whole message fits right now.
    static bool isSendReady() {
        if(halted || !Derived::isConfigured()) { return false; }
        if constexpr(Framed) {
            return writeAvailable() >= MaxMessageSize && messageSizes.size() < maxQueuedMessages;
        } else {
            return writeAvailable() != 0;
        }
    }

    // One message, all of it or none of it.
    static bool send(std::span<std::byte const> data) {
        if(data.size() > MaxMessageSize) { return false; }
        return Derived::withIsrMasked([&] {
            if constexpr(Framed) {
                if(writeAvailable() < data.size() || messageSizes.size() >= maxQueuedMessages) {
                    return false;
                }
                if(!data.empty()) { ring.push(data); }
                // The bytes are in the ring before the interrupt learns of the message.
                messageSizes.push(static_cast<std::uint32_t>(data.size()));
            } else {
                if(writeAvailable() < data.size()) { return false; }
                if(!data.empty()) { ring.push(data); }
            }
            armNext();
            return true;
        });
    }
};

// The OUT half of a bulk function: a receive queue with back-pressure. The endpoint is armed only
// while the queue has room for a packet; otherwise the host is NAKed until the application reads.
//
// A halt clear keeps the queue: those bytes were acknowledged. A reconfiguration or a bus reset
// empties it, but the interrupt (the producer) only requests that; the reading side does it, and
// the endpoint is not armed again before.
template<typename Clock, typename Derived, std::size_t EndpointNumber, std::size_t RecvBufferSize>
struct BulkOutEndpoint {
    using EP
      = EndpointOf<Derived, EndpointNumber, EndpointDirection::out, EndpointTransferType::bulk>;

    static constexpr std::uint8_t address
      = makeEndpointAddress(EndpointDirection::out, static_cast<std::uint8_t>(EndpointNumber));

    using QueueType = Kvasir::Atomic::Queue<std::byte, RecvBufferSize>;

    // Where the controller gathers the packets of a transfer by itself (Backend.hpp,
    // armReceiveInto) it gets a whole transfer's room at a time: one interrupt and one copy into
    // the queue for up to maxReceive bytes, instead of one of each per packet.
    //
    // Such a transfer only completes with a short packet or when it is full, so a host that
    // writes exactly one full packet (cdc_acm does, without a zero-length one) would wait for its
    // echo forever, and what was acknowledged into a half-filled transfer would be lost to a halt
    // clear (found by the host tests, before any hardware). Hence:
    //   - the reading side takes a transfer back that holds bytes and has not grown for
    //     stalledAfter, with what it holds (service());
    //   - after that the endpoint arms packet by packet, where nothing can wait, until
    //     fullPacketsForTransfers full packets in a row say a stream is coming again;
    //   - a halt clear takes what the transfer holds into the queue before it cancels.
    static constexpr bool receivesInPlace
      = !EP::asyncCancel && requires(std::span<std::byte> dest) {
            { EP::armReceiveInto(dest) } -> std::same_as<bool>;
            { EP::received() } -> std::convertible_to<std::size_t>;
            { EP::receivedSoFar() } -> std::convertible_to<std::size_t>;
            { EP::takeBackReceive() } -> std::same_as<std::optional<std::size_t>>;
        };

    static constexpr std::size_t maxReceive = [] {
        if constexpr(receivesInPlace) {
            return static_cast<std::size_t>(EP::maxReceive);
        } else {
            return maxPacketSize;
        }
    }();
    static_assert(maxReceive % maxPacketSize == 0 && maxReceive != 0);

    // Short on purpose: taking a transfer back too early costs nothing but a few packets armed
    // one by one, while every message of whole packets waits this long for its last ones.
    // Measured on the SAM D21 (MiB/s host to device / echo of 1 KiB
    // messages): 2 ms 0.847 / 0.218, 700 us 0.845 / 0.318, 300 us 0.774 / 0.348; packet by
    // packet it was 0.486 / 0.341.
    static constexpr auto         stalledAfter            = std::chrono::microseconds{700};
    static constexpr std::uint8_t fullPacketsForTransfers = 4;

    // Word aligned, the controller's while a transfer is armed into it. Empty where packets are
    // read out of the controller one by one.
    alignas(4) static inline std::array<std::byte,
                                        receivesInPlace ? maxReceive : 0> staging{};
    // Of the transfer armed into staging, else 0. The interrupt's, and looked at by the reading
    // side without it masked (takeBackStalled()).
    static inline std::atomic<std::size_t> armedSize{};
    static inline std::uint8_t packetArmsLeft{};   // full packets to see before transfers again
    // The reading side's alone: what the armed transfer held when it last looked, and when that
    // changed (as the end of the wait for it to stall, stalledAfter from then). A new transfer that
    // happens to hold as much is taken back early - harmless, the bytes are only handed up sooner.
    static inline std::size_t             seenSoFar{};
    static inline Kvasir::Deadline<Clock> stalledAt{};

    static inline QueueType         queue{};
    static inline std::atomic<bool> paused{false};
    // A stop drops what the queue holds by then, and only that: the bytes the interrupt has pushed, ever, are counted
    // on its side, the ones the reading side took out on that side, and a stop asks the reading side to drop up to
    // the push count it saw (flushTo). Bytes the host sends after the stop are the next session's and stay - the
    // endpoint is armed again as soon as the cancel is over, not once the reading side has dropped the old bytes
    // (an endpoint armed only then met the host's retries of its first packet: an RP2350's controller answered that
    // packet with ACK and a DATA_SEQ_ERROR and dropped it, while the same arm before the host's first try took it).
    static inline std::atomic<bool>          flushPending{false};
    static inline std::atomic<std::uint32_t> flushTo{};
    static inline std::atomic<std::uint32_t> pushedTotal{};
    static inline std::uint32_t              poppedTotal{};
    static inline bool                       halted{false};
    static inline bool                       restartPending{false};
    // A transfer taken back by dropReceived() that had completed meanwhile: its bytes, pushed by bufferDone(), are
    // the session before's.
    static inline bool dropCompletion{false};

    static bool hasRoom() { return queue.max_size() - queue.size() >= maxPacketSize; }

    // The interrupt's side: into the queue, counted.
    [[USB_HOT]] static void push(std::span<std::byte const> bytes) {
        queue.push(bytes);
        pushedTotal.store(pushedTotal.load(std::memory_order_relaxed)
                            + static_cast<std::uint32_t>(bytes.size()),
                          std::memory_order_relaxed);
    }

    // Interrupt masked, or in the interrupt: what is queued now goes at the reading side's next look.
    static void requestFlush() {
        flushTo.store(pushedTotal.load(std::memory_order_relaxed), std::memory_order_relaxed);
        flushPending.store(true, std::memory_order_release);
    }

    // The reading side's: what it took out of the queue.
    static void popped(std::size_t count) { poppedTotal += static_cast<std::uint32_t>(count); }

    [[USB_HOT]] static void arm() {
        if(hasRoom()) {
            paused = false;
            if constexpr(receivesInPlace) {
                // As much as the queue can take afterwards, in whole packets.
                std::size_t const room = queue.max_size() - queue.size();
                std::size_t const size = packetArmsLeft != 0
                                         ? maxPacketSize
                                         : std::min(maxReceive, room - room % maxPacketSize);
                if(EP::armReceiveInto(std::span{staging}.first(size))) { armedSize = size; }
            } else {
                EP::armReceive(maxPacketSize);
            }
        } else {
            paused = true;
        }
    }

    // What the armed transfer holds goes into the queue (acknowledged bytes) or is dropped with
    // it. Interrupt masked, or in the interrupt.
    static void takeBack(bool keep) {
        if constexpr(receivesInPlace) {
            if(armedSize == 0) { return; }
            auto const held = EP::takeBackReceive();
            // Completed meanwhile: that is bufferDone()'s to take, with its completion - and to drop, where the bytes
            // go: its push would come after the stop's flush count (requestFlush) and survive it. A SAM interrupt
            // handles EP0's SETUP (a SET_INTERFACE) before the endpoint's completion of the same entry.
            if(!held) {
                if(!keep) { dropCompletion = true; }
                return;
            }
            armedSize = 0;
            if(keep) {
                // It fits: arm() sized the transfer by the queue's room, and the reading side only
                // makes more.
                assert(*held <= queue.max_size() - queue.size());
                push(std::span{staging}.first(*held));
            }
        }
    }

    static void abortTransfers(bool keepQueued) {
        restartPending = true;
        paused         = false;
        dropCompletion = false;
        if(!keepQueued) { requestFlush(); }
        takeBack(keepQueued);
        static_cast<void>(EP::cancel());
        if constexpr(!EP::asyncCancel) { finishCancel(); }
    }

    // SET_CONFIGURATION and SET_INTERFACE: everything in flight is dropped, and a halt ends - "the
    // Halt feature is reset to zero after either a SetConfiguration() or SetInterface() request
    // even if the requested configuration or interface is the same" (USB 2.0, 9.4.5).
    static void stop() {
        if(std::exchange(halted, false)) { EP::clearStall(); }
        abortTransfers(false);
    }

    static void busReset() {
        halted         = false;
        paused         = false;
        restartPending = false;
        dropCompletion = false;
        requestFlush();
        takeBack(false);
        static_cast<void>(EP::cancel());
        EP::reset();
        // whether the reset left a completion to come or not: nothing it would add is kept
        if constexpr(receivesInPlace) {
            armedSize      = 0;
            dropCompletion = false;
        }
    }

    // A new session of the application's own protocol, after the host restarted the interface itself (its
    // SET_INTERFACE: both sides' toggles at DATA0): what came before is dropped, and nothing else changes - the
    // packet armed stays armed, the toggle stays the host's. The host may write the moment the session's request is
    // acknowledged: a cancel here, armed again only when the controller let go, met that write - on an RP2350 the
    // session's first packets were ACKed and dropped (DATA_SEQ_ERROR), every one of them when the arm came late
    // (seen 199 of 200 with it held back 2 ms) - and a toggle reset here, of the device's side alone, lost the first
    // packet behind one the host had sent before the request. Interrupt masked, or in the interrupt.
    static void dropReceived() {
        requestFlush();
        if constexpr(receivesInPlace) {
            // a transfer that gathers packets in place holds the session before's bytes until it completes
            if(armedSize != 0 && !restartPending) {
                if(EP::takeBackReceive()) {
                    armedSize = 0;
                    if(!halted) { arm(); }
                } else {
                    dropCompletion = true;
                }
            }
        }
    }

    // The controller has let go; only now is the data toggle the endpoint's to set.
    static void finishCancel() {
        EP::resetDataToggle();
        if(std::exchange(restartPending, false) && Derived::isConfigured() && !halted) { arm(); }
    }

    // Only where cancelling is a request (EP::asyncCancel): the controller's answer.
    static void abortDone() {
        if constexpr(EP::asyncCancel) {
            static_cast<void>(EP::cancelComplete());
            finishCancel();
        }
    }

    // Nothing stays armed through a halt: the SAM D21 answers STALL and still writes the packet
    // into a transfer that is open, and counts it (seen on the part, against its
    // data sheet) - bytes the host was told were refused. What came before the halt is kept.
    static void halt() {
        halted = true;
        takeBack(true);
        EP::stall();
    }

    static void clearHalt() {
        halted = false;
        EP::clearStall();
        abortTransfers(true);
    }

    [[USB_HOT]] static void bufferDone() {
        if constexpr(receivesInPlace) {
            // A completion of a transfer that was taken back meanwhile has nothing to add.
            if(armedSize != 0) {
                armedSize             = 0;
                std::size_t const len = std::min<std::size_t>(EP::received(), staging.size());
                if(!std::exchange(dropCompletion, false)) { push(std::span{staging}.first(len)); }
                if(packetArmsLeft != 0 && len == maxPacketSize) { --packetArmsLeft; }
            }
            // A transfer that completed just as the halt came: the halt clear arms again.
            if(halted) { return; }
        } else {
            std::array<std::byte, maxPacketSize> tempBuffer{};
            std::size_t const                    len = EP::readCurrentBuffer(tempBuffer);
            push(std::span{tempBuffer.data(), len});
        }
        arm();
    }

    // The reading side: a transfer that holds bytes and has stopped growing is what a host leaves
    // behind that wrote whole packets and no short one. Looked at without the interrupt masked -
    // a hint - and taken back with it masked.
    static void takeBackStalled() {
        if constexpr(receivesInPlace) {
            if(armedSize <= maxPacketSize) { return; }
            std::size_t const soFar = EP::receivedSoFar();
            auto const        now   = Clock::now();
            if(soFar != seenSoFar) {
                seenSoFar = soFar;
                stalledAt.restart(stalledAfter, now);
                return;
            }
            if(soFar == 0 || stalledAt.armed(now)) { return; }
            Derived::withIsrMasked([] {
                if(armedSize == 0 || restartPending || flushPending) { return; }
                // While halted too: what the transfer holds was acknowledged before the halt,
                // and the queue's bytes stay readable through one. The halt clear arms again.
                takeBack(true);
                packetArmsLeft = fullPacketsForTransfers;
                if(!halted) { arm(); }
            });
            seenSoFar = 0;
        }
    }

    // The reading side, before every access: performs a requested flush, and arms a paused
    // endpoint again once there is room.
    [[USB_HOT]] static void service() {
        // A stop between the exchange and the drop asks again, with a later count: the loop drops up to that too.
        while(flushPending.exchange(false, std::memory_order_acquire)) {
            std::uint32_t const to = flushTo.load(std::memory_order_relaxed);
            std::byte           discard{};
            // in modular arithmetic: the counts wrap together
            while(static_cast<std::int32_t>(to - poppedTotal) > 0 && queue.popInto(discard)) {
                ++poppedTotal;
            }
        }
        takeBackStalled();
        if(!paused.load()) { return; }
        Derived::withIsrMasked([] {
            if(paused && !halted && !restartPending && !flushPending && Derived::isConfigured()
               && hasRoom())
            {
                arm();
            }
        });
    }
};

// What getRecvBuffer() hands out: the receive queue's reading side (a single consumer), which
// flushes the queue when the endpoint was stopped and lets a paused endpoint take data again.
template<typename Out>
struct RecvQueue {
    bool popInto(std::byte& out) {
        Out::service();
        bool const got = Out::queue.popInto(out);
        if(got) {
            Out::popped(1);
            Out::service();
        }
        return got;
    }

    template<typename Range>
    bool popInto(Range& range) {
        Out::service();
        bool const got = Out::queue.popInto(range);
        if(got) {
            Out::popped(std::ranges::size(range));
            Out::service();
        }
        return got;
    }

    [[nodiscard]] std::size_t size() const {
        Out::service();
        return Out::queue.size();
    }

    [[nodiscard]] bool empty() const { return size() == 0; }

    [[nodiscard]] constexpr std::size_t max_size() const { return Out::queue.max_size(); }
};

// A bulk function: BulkInEndpoint, plus BulkOutEndpoint when Bidirectional.
// Config::sendBufferSize sizes the send ring (framed: the largest message),
// Config::recvBufferSize the receive queue.
//
// A device with several bulk functions sizes each by its interface number instead, where RAM is
// short - any of these, the plain member or 4096 where one is missing:
//
//     static constexpr std::size_t sendBufferSize(std::size_t interfaceNumber);
//     static constexpr std::size_t recvBufferSize(std::size_t interfaceNumber);
//     static constexpr std::size_t sendRingSize(std::size_t interfaceNumber);   // framed: the ring,
//         // by default room for two messages; at least one message + 1
//     static constexpr bool shortMessages(std::size_t interfaceNumber);   // framed: BulkInEndpoint's
//         // ShortMessages, false where missing
template<typename Clock,
         typename Config,
         typename Derived,
         typename Mixin,
         std::size_t InterfaceNumber,
         std::size_t EndpointNumber,
         bool        Framed,
         bool        Bidirectional>
struct BulkDataAdapter {
private:
    friend Mixin;

    static constexpr std::size_t sendBufferSize = [] {
        if constexpr(requires { Config::sendBufferSize(InterfaceNumber); }) {
            return static_cast<std::size_t>(Config::sendBufferSize(InterfaceNumber));
        } else if constexpr(requires { Config::sendBufferSize; }) {
            return static_cast<std::size_t>(Config::sendBufferSize);
        } else {
            return std::size_t{4096};
        }
    }();

    static constexpr std::size_t recvBufferSize = [] {
        if constexpr(requires { Config::recvBufferSize(InterfaceNumber); }) {
            return static_cast<std::size_t>(Config::recvBufferSize(InterfaceNumber));
        } else if constexpr(requires { Config::recvBufferSize; }) {
            return static_cast<std::size_t>(Config::recvBufferSize);
        } else {
            return std::size_t{4096};
        }
    }();

    static constexpr std::size_t sendRingSize = [] {
        if constexpr(requires { Config::sendRingSize(InterfaceNumber); }) {
            return static_cast<std::size_t>(Config::sendRingSize(InterfaceNumber));
        } else {
            return std::size_t{0};   // BulkInEndpoint's default
        }
    }();

    static constexpr bool shortMessages = [] {
        if constexpr(requires { Config::shortMessages(InterfaceNumber); }) {
            return static_cast<bool>(Config::shortMessages(InterfaceNumber));
        } else {
            return false;
        }
    }();

    using In  = BulkInEndpoint<Derived,
                               EndpointNumber,
                               sendBufferSize,
                               Framed,
                               sendRingSize,
                               shortMessages>;
    using Out = BulkOutEndpoint<Clock,
                                Derived,
                                EndpointNumber,
                                Bidirectional ? recvBufferSize : std::size_t{2}>;

    static inline RecvQueue<Out> recvQueue{};

    // Callbacks (called by the Device through MixinTraits::Layout<...>::Bases)
    static bool endpointHandlerCallback(std::size_t epNum,
                                        bool        in) {
        if(epNum != EndpointNumber) { return false; }
        if(in) {
            In::bufferDone();
            return true;
        }
        if constexpr(Bidirectional) {
            Out::bufferDone();
            return true;
        }
        return false;
    }

    static bool abortDoneCallback(std::size_t epNum,
                                  bool        in) {
        if(epNum != EndpointNumber) { return false; }
        if(in) {
            In::abortDone();
            return true;
        }
        if constexpr(Bidirectional) {
            Out::abortDone();
            return true;
        }
        return false;
    }

    static bool setupPacketRequestCallback(SetupPacket const& pkt) {
        if(handleEndpointRequest<Derived, In>(pkt)) { return true; }
        if constexpr(Bidirectional) { return handleEndpointRequest<Derived, Out>(pkt); }
        return false;
    }

    static void resetCallback() {
        In::busReset();
        if constexpr(Bidirectional) { Out::busReset(); }
    }

    // SET_CONFIGURATION resets the data toggles whatever the value.
    static void configuredCallback(std::uint8_t) { restart(); }

    static void setupEndpointsCallback() {
        In::EP::setupEndpoint();
        if constexpr(Bidirectional) { Out::EP::setupEndpoint(); }
    }

public:
    /// The RAM the function's endpoints take: the send ring and the IN packets' staging, the receive queue and, where
    /// the controller gathers OUT transfers itself, their staging. What a firmware holds its budget against.
    static constexpr std::size_t ramBytes
      = sizeof(In::ring) + sizeof(In::packets)
      + (Bidirectional ? sizeof(typename Out::QueueType) + sizeof(Out::staging) : 0);

    // SET_INTERFACE on the owning interface: the same as a reconfiguration.
    static void restart() {
        In::stop();
        if constexpr(Bidirectional) { Out::stop(); }
    }

    // A session of the application's own protocol begins, the interface restarted by the host just before: IN as a
    // restart (its packets taken back, its ring dropped, DATA0 - the host reads nothing between its SET_INTERFACE and
    // the request, so its IN toggle is at DATA0 too), OUT only its received bytes dropped (BulkOutEndpoint::
    // dropReceived: armed packet and toggle kept).
    static void newSession() {
        In::stop();
        if constexpr(Bidirectional) { Out::dropReceived(); }
    }

    // ---- what the application calls ----------------------------------------------------------

    /// Whether send() would take a whole message (framed) or anything at all (stream).
    static bool isSendReady() { return In::isSendReady(); }

    /// One message (framed) or a block of the stream: all of it or none of it.
    static bool send(std::span<std::byte const> data) { return In::send(data); }

    /// Byte stream only: takes as much as there is room for and says how much that was.
    static std::size_t write(std::span<std::byte const> data)
        requires(!Framed)
    {
        return In::write(data);
    }

    static std::size_t writeAvailable() { return In::writeAvailable(); }

    /// Byte stream only: ends the host's current transfer once everything written so far has gone
    /// out. A framed endpoint does that at the end of every message by itself.
    static void flush()
        requires(!Framed)
    {
        In::flush();
    }

    static auto& getRecvBuffer()
        requires Bidirectional
    {
        return recvQueue;
    }

    /// Where the IN side stands, for diagnostics.
    struct SendDiagnostics {
        std::uint32_t queuedBytes;   // written, still waiting in the ring
        std::uint16_t heldBytes;     // taken out of the ring, waiting for a free buffer
        bool          armed;         // a packet is with the controller
        bool          restarting;    // waiting for an abort to finish
        bool          halted;
        // in the packets with the controller: 0 with only a zero-length one
        std::uint32_t armedBytes;
    };

    static SendDiagnostics sendDiagnostics() {
        return SendDiagnostics{.queuedBytes = static_cast<std::uint32_t>(In::ring.size()),
                               .heldBytes   = static_cast<std::uint16_t>(In::stagedSize),
                               .armed       = In::EP::armedBuffers() != 0,
                               .restarting  = In::restartPending,
                               .halted      = In::halted,
                               .armedBytes  = static_cast<std::uint32_t>(In::armedBytes())};
    }

    /// Zero what came in and has been read: the receive queue's free slots, the staging a controller that gathers a
    /// transfer itself fills (unless the transfer armed into it holds bytes already), and the controller's own OUT
    /// buffers where the endpoint can (its optional wipeBuffers(), Backend.hpp). Bytes still queued are kept. For a
    /// protocol whose requests carry secrets: once one is read, before it is answered, nothing of it stays in RAM the
    /// next image or a debugger could read. With the device's interrupt masked (Device::withIsrMasked), from the
    /// reading side's loop, where the host sends nothing meanwhile (it waits for an answer): a packet arriving in the
    /// middle may be damaged. False while received bytes wait in the controller to be taken: call it again later.
    /// What the interrupt copies a packet through on its own stack (bufferDone's packet buffer) is not reached here.
    static bool wipeReceived()
        requires Bidirectional
    {
        return Derived::withIsrMasked([] {
            Out::queue.wipeFree();
            if constexpr(Out::receivesInPlace) {
                if(Out::armedSize == 0 || Out::EP::receivedSoFar() == 0) {
                    for(std::byte& b : Out::staging) {
                        static_cast<std::byte volatile&>(b) = std::byte{};
                    }
                } else {
                    return false;
                }
            }
            if constexpr(requires { Out::EP::wipeBuffers(); }) {
                return Out::EP::wipeBuffers();
            } else {
                return true;
            }
        });
    }
};

}   // namespace Kvasir::USB::Detail

#pragma once
#include "kvasir/Net/Host.hpp"
#include "kvasir/Net/NetTraits.hpp"
#include "kvasir/Net/Packet.hpp"

#include <cstddef>
#include <span>
#include <utility>

namespace Kvasir::Net {

// ---------------------------------------------------------------------------
// Build an outgoing Ethernet frame in a pool packet.
//
// Protocol code used to do this:
//
//     std::array<std::byte, Traits::ethMtu> frame{};   // 1.5 KiB of stack
//     auto bytes = std::span{frame};
//     ... write headers and payload ...
//     host().send_frame(bytes.first(written));          // and copy it again
//
// which costs a kilobyte and a half of stack per call frame - several at once
// on a nested send path like TCP -> IPv4 -> ARP - and then copies the whole
// thing into a pool packet or driver buffer anyway. The pool already exists to
// hold frames; this just uses it for the outbound direction too.
//
//     FrameBuilder<Traits> frame{host()};
//     if(!frame) { return false; }        // pool empty: same as a full queue
//     auto bytes = frame.bytes();
//     ... write headers and payload ...
//     return frame.send(written);         // handed over, never copied
//
// A builder that is never sent releases its packet on destruction, so an early
// return cannot leak a slot.
// ---------------------------------------------------------------------------

template<NetTraitsLike Traits>
class [[nodiscard]] FrameBuilder {
public:
    // Acquires a packet whose payload is the Ethernet frame, with the pool's
    // standard headroom reserved in front of it.
    //
    // That headroom is not optional. A link driver prepends its own framing
    // before the Ethernet header - the CYW43 puts 22 bytes of gSPI, SDPCM and
    // BDC there - and does so by claiming headroom from the packet it is
    // handed. A frame built with none looks fine right up to the point the
    // driver tries to prepend to it, and then simply never reaches the wire.
    explicit FrameBuilder(HostContext<Traits>& host,
                          std::size_t          capacity = Traits::ethMtu)
      : host_{host}
      , packet_{host.pool != nullptr ? host.pool->allocate(capacity,
                                                           Traits::packetHeadroom)
                                     : Packet<Traits>{}} {
        // Every frame the stack builds itself comes through here - an ARP reply, a neighbour solicitation, a
        // reset, a fragment. Their callers treat "no packet" as "not sent, try again later", and none of them
        // said so.
        if(host.pool != nullptr && !packet_) { ++host.stats.packetPoolExhausted; }
    }

    FrameBuilder(FrameBuilder const&)            = delete;
    FrameBuilder& operator=(FrameBuilder const&) = delete;

    // False when the pool is empty. Callers treat that exactly as they treat a
    // full transmit queue: not sent, try again later.
    [[nodiscard]] explicit operator bool() const { return static_cast<bool>(packet_); }

    // The frame being built. A span: nothing here hands out a bare pointer.
    [[nodiscard]] std::span<std::byte> bytes() { return packet_.data(); }

    [[nodiscard]] std::size_t capacity() const { return packet_.size(); }

    // Hand the finished frame to the driver. `written` is what was actually
    // written; the rest of the slot goes back to the pool with it.
    [[nodiscard]] bool send(std::size_t written) {
        if(!packet_) { return false; }
        packet_.shrink(written);
        return host_.sendPacket(std::move(packet_));
    }

    // Take the packet out, sized to `written`, to hand somewhere else - the
    // neighbour cache parks it when the next hop is not yet resolved.
    [[nodiscard]] Packet<Traits> take(std::size_t written) {
        if(!packet_) { return {}; }
        packet_.shrink(written);
        return std::move(packet_);
    }

private:
    HostContext<Traits>& host_;
    Packet<Traits>       packet_;
};

}   // namespace Kvasir::Net

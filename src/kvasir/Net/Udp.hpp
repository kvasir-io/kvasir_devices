#pragma once
#include "kvasir/Net/Checksum.hpp"
#include "kvasir/Net/Endian.hpp"
#include "kvasir/Net/FunctionRef.hpp"
#include "kvasir/Net/Host.hpp"
#include "kvasir/Net/Hot.hpp"
#include "kvasir/Net/IpAddr.hpp"
#include "kvasir/Net/Ipv4.hpp"
#include "kvasir/Net/L3.hpp"
#include "kvasir/Net/NetTraits.hpp"
#include "kvasir/Net/Packet.hpp"

#include <algorithm>
#include <array>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <optional>
#include <span>
#include <string_view>
#include <type_traits>
#include <utility>

namespace Kvasir::Net {

namespace Detail {

    // Stands in for the arrival timestamp when nothing reads it. Assignable
    // from and convertible to the real thing, so no call site needs a guard;
    // it simply occupies no space.
    struct AbsentTimestamp {
        constexpr AbsentTimestamp() = default;

        constexpr AbsentTimestamp(HostTime<std::chrono::nanoseconds>) {}

        constexpr operator HostTime<std::chrono::nanoseconds>() const { return {}; }
    };

}   // namespace Detail

struct UdpEndpoint {
    IpAddr        ip{};
    std::uint16_t port{};
};

// What became of a datagram handed to sendTo. One bool used to cover four
// conditions, and a service that wanted to count or
// log "why not" had nothing to say. The split is exactly as fine as the
// layers below can honestly report:
//
//   not_open   the handle is empty / the socket is not bound
//   no_packet  the pool had no packet for the copy (or the caller's was empty)
//   refused    the IP layer would not take it. Deliberately ONE value for
//              everything Ipv4/Ipv6::send refuse (Dispatch::refused: no
//              route, no address yet, staging ring full, no place to park,
//              too large) - splitting those is an L3 change, not a UDP one,
//              and pretending to know here would be a lie with an enum's
//              authority.
//
// A datagram parked behind ARP/NDP (Dispatch::parked) is `queued`: it leaves
// when the neighbour answers, as Linux's udp_sendmsg returns the length for a
// datagram neigh_resolve_output queued (net/core/neighbour.c). Lost there, it
// is lost as on the wire - UDP promises no more - and counted by the cache.
enum class SendResult : std::uint8_t { queued, notOpen, noPacket, refused };

[[nodiscard]] constexpr bool ok(SendResult r) { return r == SendResult::queued; }

[[nodiscard]] constexpr std::string_view describe(SendResult r) {
    switch(r) {
    case SendResult::queued:   return "queued";
    case SendResult::notOpen:  return "socket not open";
    case SendResult::noPacket: return "out of packets";
    case SendResult::refused:  return "refused by the IP layer";
    }
    return "?";
}

// source(2) destination(2) length(2) checksum(2) - RFC 768.
struct UdpHeader {
    static constexpr std::size_t size                  = 8;
    static constexpr std::size_t sourcePortOffset      = 0;
    static constexpr std::size_t destinationPortOffset = 2;
    static constexpr std::size_t lengthOffset          = 4;
    static constexpr std::size_t checksumOffset        = 6;
};

// The four header fields, with the checksum left zero so the sum can then be
// taken over the whole datagram in place. `header` starts at the UDP header.
inline void writeUdpHeader(std::span<std::byte> header,
                           std::uint16_t        source,
                           std::uint16_t        destination,
                           std::uint16_t        total) {
    storeBigEndian<std::uint16_t>(header, UdpHeader::sourcePortOffset, source);
    storeBigEndian<std::uint16_t>(header, UdpHeader::destinationPortOffset, destination);
    storeBigEndian<std::uint16_t>(header, UdpHeader::lengthOffset, total);
    storeBigEndian<std::uint16_t>(header, UdpHeader::checksumOffset, 0);
}

// RFC 768: zero in the field means "the sender computed no checksum", so a
// checksum that genuinely comes out zero goes on the wire as all ones. The two
// are the same value in ones' complement; only the escape distinguishes them.
[[nodiscard]] inline std::uint16_t udpWireChecksum(std::uint16_t computed) {
    return computed == 0 ? 0xffff : computed;
}

// ---------------------------------------------------------------------------
// UdpSocketBase / UdpSocketSlot — a bound UDP endpoint with a zero-copy, datagram-boundary
// receive queue.
//
// Receive: each buffered datagram *is* the pool Packet<Traits> the driver read the
// frame into, narrowed down to the UDP payload - no copy anywhere between
// the bus and the application. receive() moves ownership to the caller; the
// packet returns to the pool when the returned Datagram goes out of scope.
//
// Send: allocate() hands out a pool Packet<Traits> with header headroom; the
// application writes the payload once and sendTo(Packet<Traits>&&) prepends
// UDP/IP/Ethernet headers in place. A received Datagram's packet can be sent
// straight back (echo) - its stripped headers are exactly the headroom the
// reply needs.
//
// Instances must be externally owned (e.g. as static members of the driver or
// the application). The demux wires `host` and `l3` on registration.
// ---------------------------------------------------------------------------
// The socket's behaviour, with the queue as a span rather than an array.
//
// Splitting it this way is what lets one handle type point at receive queues
// of different depths. A port that carries bulk traffic needs a queue deep
// enough to absorb a burst arriving between two poll passes; a port that
// serves a request/response protocol - mDNS, PTP, SNTP, DNS, DHCP - holds one
// small message at a time and pays for fifteen slots it never uses. On the
// shipped wired configuration that was 5.4 KiB of the 9.7 KiB the UDP sockets
// cost, for eight ports out of twelve.
//
// The cost of the split is one pointer and one length per socket instead of
// none - about 120 bytes across a whole device - and no virtual calls: the
// derived class is storage only, and every function here is non-virtual.
template<ClockLike Clock, NetTraitsLike Traits = DefaultNetTraits>
struct UdpSocketBase {
    using time_point = typename Clock::time_point;

    // When the frame carrying a datagram arrived. Captured on the way in,
    // because by the time the application drains the queue the shared "last
    // frame arrived at" field has been overwritten by every frame since - which
    // for PTP is the difference between a correct measurement and a meaningless
    // one.
    //
    // PTP is also the ONLY reader, so this is a feature rather than a fixture:
    // `Traits::udpRxTimestamps == false` swaps it for an empty type that still
    // converts to the epoch, which keeps every use site compiling unchanged while
    // giving back 8 bytes in every slot of every receive queue. Same idiom as
    // the TCP option state and the counters.
    using RxTimestamp = std::conditional_t<Traits::udpRxTimestamps,
                                           HostTime<std::chrono::nanoseconds>,
                                           Detail::AbsentTimestamp>;

    // What sits in the receive queue: sender, destination, the owning payload
    // packet, and when it arrived. Deliberately NOT the type handed to the
    // application (Datagram, below): that one carries a span and a truncation
    // flag as well, and every slot of every socket's queue - eight bulk ports
    // of sixteen plus the service ports (UdpSizing) - would pay for fields
    // that only exist on the way out. Built into a Datagram on pop().
    struct Queued {
        UdpEndpoint                       from{};
        IpAddr                            to{};
        Packet<Traits>                    pkt{};
        [[no_unique_address]] RxTimestamp arrival{};
    };

    // A received datagram - the ONE type both receive paths hand out.
    //
    //   receive()        owning: `pkt` holds the pool packet, `data` views it
    //   receive(buffer)  copying: `pkt` is empty, `data` views the filled
    //                    prefix of the caller's buffer, `truncated` says the
    //                    datagram was longer and the tail is gone
    //
    // It used to be two types (Datagram / RxResult) with `data()` on one and
    // `.data` on the other, and the three services that support both API
    // modes each carried both loops for that reason alone. One shape means
    // one loop, and a handler written for `drain(fn)` runs unchanged under
    // `drain<N>(fn)`.
    //
    // `to` is the address it was sent TO - our unicast address, a broadcast,
    // or a multicast group. A service could not tell these apart: mDNS
    // guessed from the source address, the DHCP client
    // could not tell a directed reply from a broadcast one, and nothing could
    // refuse to answer a request that arrived on a broadcast.
    //
    // `truncated`: every fixed-buffer consumer used to parse the prefix as a
    // whole message.
    struct [[nodiscard]] Datagram {
        UdpEndpoint                       from{};
        IpAddr                            to{};
        std::span<std::byte>              data{};
        Packet<Traits>                    pkt{};
        [[no_unique_address]] RxTimestamp arrival{};
        bool                              truncated{false};

        [[nodiscard]] bool toUnicast() const {
            return to.isV4()
                   ? (to.v4().octets[0] < std::byte{224} || to.v4().octets[0] > std::byte{239})
                       && to.v4() != Ipv4Address{"255.255.255.255"}
                   : !to.v6().isMulticast();
        }
    };

    // Set by UdpDemux::add() on registration; null until then.
    HostContext<Traits>* host{};
    L3<Clock, Traits>*   l3{};
    std::uint16_t        localPort{};
    bool                 inUse{false};
    // Bulk traffic leaves the last frames of the driver's staging ring free, as TCP's new data does (sendFrom).
    PortClass portClass{PortClass::bulk};

    [[nodiscard]] bool bound() const { return inUse; }

    // A datagram is waiting. The copying receivers ask first, so an idle pass
    // does not zero a receive buffer for nothing.
    [[nodiscard]] bool pending() const { return count_ != 0; }

    // How many datagrams wait, and whether the next one finds the queue full.
    [[nodiscard]] std::size_t queued() const { return count_; }

    [[nodiscard]] bool full() const { return count_ >= queue_.size(); }

    // Whether the driver's staging ring takes a datagram from this port now: what sendTo asks of it, before there is
    // one to send (UdpPort::answer).
    [[nodiscard]] bool roomToSend() const {
        return host != nullptr && !host->stagingFull()
            && (portClass != PortClass::bulk || host->roomForNewData());
    }

    // It has none, and a datagram waits for its answer (UdpPort::answer). One that found none for `limit` is given up
    // and those behind it with it: their packets back to the pool, each counted as an answer the link did not take.
    [[NET_COLD]] void waitForRoom(time_point               now,
                                  typename Clock::duration limit) {
        if(!waits_) {
            waits_      = true;
            waitsSince_ = now;
        } else if(now - waitsSince_ >= limit) {
            host->stats.udpSendRefused += static_cast<std::uint32_t>(count_);
            reset();
        }
    }

    // Give up the oldest buffered datagram, its packet back to the pool: UdpDemux::makeRoom.
    void dropOldest() {
        if(count_ != 0) { static_cast<void>(pop()); }
    }

    // Drop all buffered datagrams; called by UdpDemux::add() when binding. Whether they were read is no matter of the
    // next application's (sendTo).
    void reset() {
        while(count_ != 0) { static_cast<void>(pop()); }
        mayAnswer_ = false;
    }

    // ---- zero-copy interface ----------------------------------------------

    // Take ownership of the oldest buffered datagram.
    [[nodiscard]] std::optional<Datagram> receive() {
        if(count_ == 0) { return std::nullopt; }
        Queued   queued = take();
        Datagram out{.from    = queued.from,
                     .to      = queued.to,
                     .data    = queued.pkt.data(),
                     .pkt     = std::move(queued.pkt),
                     .arrival = queued.arrival};
        return out;
    }

    // A pool packet with `size` payload bytes and header headroom in front.
    // Empty when the pool is exhausted ("not sent, retry").
    //
    // The payload is NOT cleared: it is whatever the slot last held - a TCP
    // segment, a DHCP lease, a form body off the portal. Write every byte
    // before sendTo, or use allocate_zeroed. A service that wrote four
    // bytes of a 1024-byte packet put the other 1020 on the wire with
    // every datagram, for as long as the feature existed.
    [[nodiscard]] Packet<Traits> allocate(std::size_t size) {
        if(host == nullptr || host->pool == nullptr) { return {}; }
        return host->pool->allocate(size);
    }

    // The same, with the payload zeroed - one memset, and no way to leak the
    // previous occupant. The copying sendTo has the same effect for free
    // (the application's buffer is what goes out), so this is what makes
    // the two APIs equivalent for a partially filled datagram.
    //
    // memset, not std::ranges::fill: at -Oz clang keeps the fill a byte loop
    // (no loop rotation, so no memset idiom) - measured on an RP2350 at 250 MHz
    // as 6.8 % of all PC samples during a UDP download, ~24 us per 1024-byte
    // datagram, where the library's word-wise memset takes ~1 us.
    [[nodiscard]] Packet<Traits> allocateZeroed(std::size_t size) {
        auto packet = allocate(size);
        if(packet) {
            auto const payload = packet.data();
            std::memset(payload.data(), 0, payload.size());
        }
        return packet;
    }

    // Send pkt.data() as one datagram; the UDP header is prepended in place.
    // The packet is always consumed. The source address is the one selected
    // for `to` - what a datagram nobody asked for leaves from.
    SendResult sendTo(UdpEndpoint      to,
                      Packet<Traits>&& pkt,
                      time_point       now) {
        return sendFrom(IpAddr{}, to, std::move(pkt), now);
    }

    // An answer to `request`: to its sender, and FROM the address the request was sent to. RFC 1122 section
    // 4.1.3.5: "A request/response application that uses UDP should use a source address for the response that
    // is the same as the specific destination address of the request." A peer matches the answer by the address
    // it asked: answered from another of ours - source selection for a link-local peer says "our link-local
    // address", whichever it reached us at - a connected socket drops the datagram and its host answers with a
    // port unreachable. A request sent to a group or to the broadcast address is answered from the address
    // selected for its sender (HostContext::sourceFrom).
    //
    // `pkt` may be the request's own packet (an echo): sender and address are read before it is touched.
    SendResult reply(Datagram const&  request,
                     Packet<Traits>&& pkt,
                     time_point       now) {
        UdpEndpoint const to    = request.from;
        IpAddr const      local = request.to;
        return send(local, to, std::move(pkt), now);
    }

    SendResult reply(Datagram const&            request,
                     std::span<std::byte const> data,
                     time_point                 now) {
        if(l3 == nullptr || host == nullptr) { return SendResult::notOpen; }
        auto pkt = allocate(data.size());
        if(!pkt) {
            ++host->stats.packetPoolExhausted;
            return SendResult::noPacket;
        }
        std::ranges::copy(data, pkt.data().begin());
        return reply(request, std::move(pkt), now);
    }

    // The same as sendTo, to leave from `local` - one address of ours; unset, the one selected for `to`.
    SendResult sendFrom(IpAddr           local,
                        UdpEndpoint      to,
                        Packet<Traits>&& pkt,
                        time_point       now) {
        // What a bulk port sends of its own accord takes a part of the staging ring, and so of the pool, not all of it:
        // what does not follow a datagram the application took, as its answer - one, however many it took since the
        // last (reply() is not asked).
        if(portClass == PortClass::bulk && !mayAnswer_ && host != nullptr && !host->roomForSource())
        {
            host->sourceHeld = true;
            pkt.reset();
            ++host->stats.udpSendRefused;
            return SendResult::refused;
        }
        return send(local, to, std::move(pkt), now);
    }

    // ---- copying convenience wrappers -------------------------------------

    SendResult sendTo(UdpEndpoint                to,
                      std::span<std::byte const> data,
                      time_point                 now) {
        if(l3 == nullptr || host == nullptr) { return SendResult::notOpen; }
        auto pkt = allocate(data.size());
        if(!pkt) {
            ++host->stats.packetPoolExhausted;
            return SendResult::noPacket;
        }
        std::ranges::copy(data, pkt.data().begin());
        return sendTo(to, std::move(pkt), now);
    }

    // Pop the oldest datagram into `buffer`; the returned span aliases buffer.
    std::optional<Datagram> receive(std::span<std::byte> buffer) {
        if(count_ == 0) { return std::nullopt; }
        Queued            queued = take();
        std::size_t const n      = std::min(queued.pkt.size(), buffer.size());
        // `truncated` says so to a reader that looks; this to everybody else.
        if(n < queued.pkt.size() && host != nullptr) { ++host->stats.udpRxTruncated; }
        std::ranges::copy(queued.pkt.data().first(n), buffer.begin());
        return Datagram{.from      = queued.from,
                        .to        = queued.to,
                        .data      = buffer.first(n),
                        .arrival   = queued.arrival,
                        .truncated = n < queued.pkt.size()};
    }

    // ---- demux side --------------------------------------------------------

    // Called by the demux when a datagram arrives for this port. When the
    // frame arrived in a pool packet, `owner` transfers its ownership and the
    // datagram is queued zero-copy; otherwise one copy into a fresh packet.
    [[NET_HOT]] void onRx(IpAddr                     src,
                          IpAddr                     dst,
                          std::span<std::byte const> udp,
                          Packet<Traits>*            owner) {
        if(udp.size() < UdpHeader::size) { return; }
        std::uint16_t const udpLength = loadBigEndian<std::uint16_t>(udp, UdpHeader::lengthOffset);
        if(udpLength < UdpHeader::size || udpLength > udp.size()) { return; }
        std::uint16_t const sourcePort
          = loadBigEndian<std::uint16_t>(udp, UdpHeader::sourcePortOffset);
        std::size_t const datalen = static_cast<std::size_t>(udpLength) - UdpHeader::size;

        if(count_ >= queue_.size()) {   // queue full, drop - and say so
            if(host != nullptr) { ++host->stats.udpDroppedNoRoom; }
            return;
        }

        // Zero copy is only possible when the datagram actually lives inside
        // the frame packet - a reassembled IP fragment points into the
        // reassembly buffer instead and must be copied.
        bool const inOwner = owner != nullptr && *owner && spanContains(owner->data(), udp);

        Packet<Traits> stored{};
        if(inOwner) {
            // narrow the frame packet down to the UDP payload - zero copy
            auto const front = static_cast<std::size_t>(udp.data() - owner->data().data());
            stored           = std::move(*owner);
            stored.remove_prefix(front + UdpHeader::size);
            stored.shrink(datalen);
        } else {
            if(host == nullptr || host->pool == nullptr) { return; }
            stored = host->pool->allocate(datalen);
            if(!stored) {
                ++host->stats.packetPoolExhausted;
                return;   // pool exhausted, drop
            }
            std::ranges::copy(udp.subspan(UdpHeader::size, datalen), stored.data().begin());
        }

        RxTimestamp arrival{};
        if(host != nullptr) { arrival = host->rxTimestamp; }
        queue_[(head_ + count_) % queue_.size()] = Queued{
          .from    = UdpEndpoint{src, sourcePort},
          .to      = dst,
          .pkt     = std::move(stored),
          .arrival = arrival
        };
        ++count_;
    }

protected:
    explicit UdpSocketBase(std::span<Queued> storage) : queue_{storage} {}

private:
    SendResult send(IpAddr           local,
                    UdpEndpoint      to,
                    Packet<Traits>&& pkt,
                    time_point       now) {
        if(l3 == nullptr || host == nullptr) { return SendResult::notOpen; }
        if(!pkt) { return SendResult::noPacket; }
        // The staging ring's last frames are for what cannot wait (Traits::txStagingReserve): a flood of datagrams took
        // them all, and the answer to a neighbour's question, our own question, an acknowledgement found none. The
        // stack's own clients and what else is on a service port send a datagram now and then and wait for the
        // answer: they may take them.
        if(portClass == PortClass::bulk && !host->roomForNewData()) {
            pkt.reset();
            ++host->stats.udpSendRefused;
            return SendResult::refused;
        }
        std::uint16_t const total = static_cast<std::uint16_t>(UdpHeader::size + pkt.size());
        // No headroom for the header: the packet was not made by allocate().
        if(!pkt.prepend(UdpHeader::size)) {
            ++host->stats.udpSendRefused;
            return SendResult::refused;
        }

        auto const header = pkt.data();
        writeUdpHeader(header, localPort, to.port, total);
        // The address the layer below writes into the header is the one the checksum is summed with.
        IpAddr const        source = host->sourceFrom(local, to.ip);
        std::uint16_t const checksum
          = l4ChecksumIp(source, to.ip, std::to_underlying(IpProto::udp), pkt.data());
        storeBigEndian<std::uint16_t>(header, UdpHeader::checksumOffset, udpWireChecksum(checksum));

        if(!handedOn(
             l3->sendFrom(source, to.ip, std::to_underlying(IpProto::udp), std::move(pkt), now)))
        {
            // The services that answer or ask - the resolver, the address clients and servers - do not look at
            // what a send returns: this is where a datagram that did not leave is seen at all.
            ++host->stats.udpSendRefused;
            return SendResult::refused;
        }
        mayAnswer_ = false;
        return SendResult::queued;
    }

    Queued pop() {
        Queued d = std::move(queue_[head_]);
        head_    = (head_ + 1) % queue_.size();
        --count_;
        waits_ = false;   // whoever took it, and why: the next one's wait is its own
        return d;
    }

    // The application takes the oldest datagram.
    Queued take() {
        mayAnswer_ = true;
        return pop();
    }

    std::span<Queued> queue_{};
    std::size_t       head_{0};
    std::size_t       count_{0};
    // The oldest datagram waits for room (waitForRoom), and since when.
    bool waits_{false};
    // The application took a datagram, or several, and has sent none since: the next one may be an answer (sendTo).
    bool       mayAnswer_{false};
    time_point waitsSince_{};
};

// The storage - a slot in the stack's socket table. `MaxDatagrams` is the
// only thing that varies between a bulk port and a service port, and it
// varies here rather than in the interface. "Slot" because `UdpSocket` is
// the name of the application's owning handle over one of these
// (Handles.hpp); the table entry is not what an application ever names.
template<ClockLike     Clock,
         NetTraitsLike Traits       = DefaultNetTraits,
         std::size_t   MaxDatagrams = Traits::udpRxDatagrams>
struct UdpSocketSlot : UdpSocketBase<Clock, Traits> {
    using Base     = UdpSocketBase<Clock, Traits>;
    using Datagram = typename Base::Datagram;
    using Queued   = typename Base::Queued;

    UdpSocketSlot() : Base{std::span<Queued>{storage_}} {}

    UdpSocketSlot(UdpSocketSlot const&)            = delete;
    UdpSocketSlot& operator=(UdpSocketSlot const&) = delete;

private:
    std::array<Queued, MaxDatagrams> storage_{};
};

// ---------------------------------------------------------------------------
// Broadcast helper (used by DHCP before the host has an IP).
// ---------------------------------------------------------------------------
template<ClockLike     Clock,
         NetTraitsLike Traits = DefaultNetTraits>
inline bool udpSendBroadcast(Ipv4Layer<Clock,
                                       Traits>&         ip,
                             Ipv4Address                src,
                             Ipv4Address                dst,
                             std::uint16_t              sport,
                             std::uint16_t              dport,
                             std::span<std::byte const> data,
                             MacAddress                 dstMac = broadcastMac) {
    if(UdpHeader::size + data.size() > Traits::ipMtu) { return false; }
    std::uint16_t const total = static_cast<std::uint16_t>(UdpHeader::size + data.size());
    // written in the frame, in place: no datagram buffer on the stack (Ipv4Layer::sendWithMac)
    return ip.sendWithMac(
      src,
      dst,
      IpProto::udp,
      total,
      [&](std::span<std::byte> datagram) {
          writeUdpHeader(datagram, sport, dport, total);
          std::ranges::copy(data, datagram.subspan(UdpHeader::size).begin());
          std::uint16_t const checksum
            = l4Checksum(src, dst, std::to_underlying(IpProto::udp), datagram);
          storeBigEndian<std::uint16_t>(datagram,
                                        UdpHeader::checksumOffset,
                                        udpWireChecksum(checksum));
      },
      dstMac);
}

// ---------------------------------------------------------------------------
// UdpDemux — type-erased dispatch table; no socket storage of its own.
//
// Users create UdpSocketSlot<Clock, Traits, DgN> instances elsewhere and register them
// via add(). The demux stores a type-erased callback so heterogeneous socket
// sizes (different DgN) can all coexist in the same table.
// ---------------------------------------------------------------------------
template<ClockLike     Clock,
         NetTraitsLike Traits = DefaultNetTraits,
         // Every socket that can be bound, whichever pool it came from. Sizing
         // this from the bulk pool alone leaves the service sockets with
         // nowhere in the dispatch table to go: they allocate fine and then
         // fail to bind, so the ports that open LAST - the DNS and SNTP
         // ephemerals, discovery - are the ones that silently never come up.
         std::size_t MaxSockets = Traits::udpSockets + Traits::udpServiceSockets>
struct UdpDemux {
    using time_point = typename Clock::time_point;

    // Raw pointers here by design: UdpDemux is a member of the driver, which
    // is non-movable after construction. The host and l3 members of the
    // driver are initialised before UdpDemux uses them, so lifetime is safe.
    HostContext<Traits>* host{};
    L3<Clock, Traits>*   l3{};

    UdpDemux(HostContext<Traits>* h,
             L3<Clock,
                Traits>*          l)
      : host{h}
      , l3{l} {}

    // Register an externally-owned socket at `port`. Returns false if the port
    // is already bound or there is no free slot.
    [[nodiscard]] bool isBound(std::uint16_t port) const {
        for(auto const& e : entries_) {
            if(e.active && e.port == port) { return true; }
        }
        return false;
    }

    bool add(UdpSocketBase<Clock,
                           Traits>& s,
             std::uint16_t          port) {
        if(isBound(port)) { return false; }
        for(auto& e : entries_) {
            if(!e.active) {
                s.host      = host;
                s.l3        = l3;
                s.localPort = port;
                s.inUse     = true;
                s.reset();
                e.port    = port;
                e.active  = true;
                e.socket  = &s;
                e.deliver = Delivery::template bind<&UdpSocketBase<Clock, Traits>::onRx>(s);
                return true;
            }
        }
        return false;   // no free slot in the dispatch table
    }

    // Unregister a socket. The socket's state is reset so it can be re-registered.
    void remove(UdpSocketBase<Clock,
                              Traits>& s) {
        for(auto& e : entries_) {
            if(e.active && e.socket == &s) {
                e.active = false;
                break;
            }
        }
        s.reset();
        s.inUse     = false;
        s.host      = nullptr;
        s.l3        = nullptr;
        s.localPort = 0;
    }

    // `owner` (may be null) is the pool packet holding the whole frame; a
    // matching socket takes ownership of it for zero-copy delivery.
    [[NET_HOT]] void onRx(L4In const&     pkt,
                          time_point      now,
                          Packet<Traits>* owner = nullptr) {
        if(pkt.payload.size() < UdpHeader::size) {
            ++host->stats.framesDroppedMalformed;
            return;
        }

        // The length field, checked BEFORE anything answers.
        //
        // The socket-level onRx checks it too, and has to, but by then this
        // function has already decided whether a port is bound and sent an
        // ICMP Port Unreachable if not. A datagram whose own header does not
        // make sense is not one to answer - it is one to discard - and
        // answering it lets a two-byte lie in a stub packet elicit an ICMP
        // error out of us.
        std::uint16_t const stated
          = loadBigEndian<std::uint16_t>(pkt.payload, UdpHeader::lengthOffset);
        if(stated < UdpHeader::size || stated > pkt.payload.size()) {
            ++host->stats.framesDroppedMalformed;
            return;
        }

        // Verify the checksum.
        //
        // This was missing entirely. The transmit path computed one and the
        // receive path never looked, so a datagram whose payload was corrupted
        // in flight reached the application as though nothing had happened -
        // precisely the failure the checksum exists to prevent, and invisible
        // because a corrupted payload looks like data. TCP has always verified
        // its own; UDP simply did not.
        //
        // Found by replaying real captured frames whose checksums an
        // independent implementation disagreed with the stack about.
        //
        // RFC 768: over IPv4 an all-zero field means the sender declined to
        // compute one, which is legal and must be accepted. RFC 8200 section
        // 8.1: over IPv6 it is mandatory, so a zero there is a broken sender
        // and the datagram goes.
        std::uint16_t const carried
          = loadBigEndian<std::uint16_t>(pkt.payload, UdpHeader::checksumOffset);
        bool const notComputed = pkt.dst.isV4() && carried == 0;
        if(!notComputed
           && l4ChecksumIp(pkt.src,
                           pkt.dst,
                           std::to_underlying(IpProto::udp),
                           std::span<std::byte const>{pkt.payload.data(), stated})
                != 0)
        {
            ++host->stats.framesDroppedChecksum;
            return;
        }

        std::uint16_t const destination
          = loadBigEndian<std::uint16_t>(pkt.payload, UdpHeader::destinationPortOffset);
        for(auto const& entry : entries_) {
            if(entry.active && entry.port == destination) {
                ++host->stats.udpDatagramsReceived;
                if(!roomInPool(*entry.socket, pkt.payload, stated - UdpHeader::size, owner)) {
                    return;
                }
                entry.deliver(pkt.src, pkt.dst, pkt.payload, owner);
                return;
            }
        }
        ++host->stats.udpDroppedNoSocket;
        // No listener: tell the sender (ICMP/ICMPv6 Port Unreachable).
        if(l3 != nullptr) { l3->sendPortUnreachable(pkt, now); }
    }

private:
    using Socket = UdpSocketBase<Clock, Traits>;

    // Whether the datagram may be queued and leave the pool its reserve (PacketPool::receiveReserve): kept in
    // the frame's packet - where the socket keeps it, UdpSocketBase::onRx - it takes no more, copied it takes one
    // of `size` bytes. One that would take the reserve makes room first (makeRoom). A full queue is not asked: the
    // socket drops the datagram itself, counted there.
    [[NET_HOT]] bool roomInPool(Socket const&              to,
                                std::span<std::byte const> udp,
                                std::size_t                size,
                                Packet<Traits> const*      owner) {
        if(host->pool == nullptr || to.full()) { return true; }
        bool const kept = owner != nullptr && *owner && spanContains(owner->data(), udp);
        return host->pool->leavesReserve(size, kept) || makeRoom(to, size, kept);
    }

    // The socket holding the most datagrams gives up its oldest, as long as it holds more than the one this
    // datagram is for: a socket that is read gets its datagram whatever the sockets nobody reads hold, and those
    // share what is left. Otherwise this datagram goes - the newest, as a full queue drops it. Strictly more: so
    // the one chosen holds at least one, each pass drops it, and the loop ends (an oldest in a tiny slot frees no
    // frame slot - the next pass takes another).
    [[NET_COLD]] bool makeRoom(Socket const& to,
                               std::size_t   size,
                               bool          kept) {
        while(!host->pool->leavesReserve(size, kept)) {
            Socket* most = nullptr;
            for(auto const& entry : entries_) {
                if(entry.active
                   && entry.socket->queued() > (most != nullptr ? most->queued() : to.queued()))
                {
                    most = entry.socket;
                }
            }
            if(most == nullptr) {
                // No packet for it at all - the application holds them, not a queue: the socket finds none and
                // says so (packet_pool_exhausted), as without a reserve.
                if(!kept && host->pool->availableFor(size) == 0) { return true; }
                ++host->stats.udpDroppedPoolReserve;
                return false;
            }
            most->dropOldest();
            ++host->stats.udpEvicted;
        }
        return true;
    }

    // Where a datagram for a bound port goes. The socket is referenced, never
    // owned - the pool that holds it outlives the demux.
    using Delivery = FunctionRef<void(IpAddr, IpAddr, std::span<std::byte const>, Packet<Traits>*)>;

    struct Entry {
        std::uint16_t port{};
        bool          active{};
        Socket*       socket{};   // its identity, and its queue when the pool needs room
        Delivery      deliver{};
    };

    std::array<Entry, MaxSockets> entries_{};
};

}   // namespace Kvasir::Net

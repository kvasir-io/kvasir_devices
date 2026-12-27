#pragma once
#include "kvasir/Net/Endian.hpp"
#include "kvasir/Net/Ethernet.hpp"
#include "kvasir/Net/FrameBuilder.hpp"
#include "kvasir/Net/Host.hpp"
#include "kvasir/Net/Hot.hpp"
#include "kvasir/Net/Log.hpp"
#include "kvasir/Net/NeighborCache.hpp"
#include "kvasir/Net/NetTraits.hpp"

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <ranges>
#include <span>

namespace Kvasir::Net {

// The ARP half of the shared neighbor-resolution knobs (NeighborCache.hpp).
template<NetTraitsLike Traits>
struct ArpNeighborPolicy {
    static constexpr std::size_t               cacheEntries    = Traits::arpCacheEntries;
    static constexpr std::size_t               pendingFrames   = Traits::arpPending;
    static constexpr std::chrono::milliseconds entryTtl        = Traits::arpEntryTtl;
    static constexpr std::chrono::milliseconds retryInterval   = Traits::arpRequestRetry;
    static constexpr std::uint8_t              maxRetries      = Traits::arpRequestRetries;
    static constexpr bool                      reachability    = Traits::neighborReachability;
    static constexpr std::chrono::milliseconds reachableTime   = Traits::neighborReachableTime;
    static constexpr std::chrono::milliseconds delayFirstProbe = Traits::neighborDelayFirstProbe;
    static constexpr std::uint8_t              maxProbes       = Traits::neighborMaxProbes;
};

// ARP (RFC 826) for IPv4 over Ethernet. The cache, the parked frames and their
// retry logic come from NeighborCache; what is left here is the wire format -
// parsing an ARP frame, answering requests for our address, and building the
// request NeighborCache asks for when a next hop is unknown.
template<ClockLike Clock, NetTraitsLike Traits = DefaultNetTraits>
struct ArpResolver : NeighborCache<Ipv4Address, Clock, Traits, ArpNeighborPolicy<Traits>> {
    using Base       = NeighborCache<Ipv4Address, Clock, Traits, ArpNeighborPolicy<Traits>>;
    using time_point = typename Base::time_point;

    // When we last answered a conflict, and whether we ever have. See onArp.
    //
    // The bool is not redundant. A default-constructed time_point IS a real
    // instant - the clock's epoch - so `defended_at_ == time_point{}` means
    // "never defended" and "defended at t=0" at the same time, and a device
    // whose first conflict arrives at boot then answers every single one. The
    // host test caught exactly that. (Cyw43Raw::scannedOnce had the same trap;
    // it asks an Instant now, Net/Instant.hpp.)
    time_point defendedAt_{};
    bool       hasDefended_{false};

    static constexpr std::uint16_t hType     = 1;        // Ethernet
    static constexpr std::uint16_t pType     = 0x0800;   // IPv4
    static constexpr std::uint8_t  hLen      = 6;
    static constexpr std::uint8_t  pLen      = 4;
    static constexpr std::uint16_t opRequest = 1;
    static constexpr std::uint16_t opReply   = 2;
    static constexpr std::size_t   arpSize   = 28;
    static constexpr std::size_t   frameSize = EthHeader::size + arpSize;

    // RFC 5227 DEFEND_INTERVAL: the shortest gap between two defensive
    // announcements for the same address.
    static constexpr std::chrono::seconds defendInterval{10};

    // RFC 5227 section 1.1, ANNOUNCE_NUM and ANNOUNCE_INTERVAL: how often an address taken into use is announced, and
    // the time between two of them.
    static constexpr std::uint8_t         announcements = 2;
    static constexpr std::chrono::seconds announceInterval{2};

    // Field offsets within the ARP body (RFC 826).
    static constexpr std::size_t hardwareTypeOffset   = 0;
    static constexpr std::size_t protocolTypeOffset   = 2;
    static constexpr std::size_t hardwareLengthOffset = 4;
    static constexpr std::size_t protocolLengthOffset = 5;
    static constexpr std::size_t operationOffset      = 6;
    static constexpr std::size_t senderMacOffset      = 8;
    static constexpr std::size_t senderIpOffset       = 14;
    static constexpr std::size_t targetMacOffset      = 18;
    static constexpr std::size_t targetIpOffset       = 24;

    using Base::Base;
    using Base::host;

    // Handle an inbound ARP frame (the Ethernet payload). Learns the sender,
    // answers requests addressed to us, and releases any parked frames.
    [[NET_COLD]] void onArp(std::span<std::byte const> body,
                            time_point                 now) {
        // Too short, or not Ethernet and IPv4: counted like every other frame that cannot be read, so that an ARP
        // packet this stack does not take is not a frame that simply disappears. The two lengths as well - RFC 826
        // has the addresses "n bytes ... n from the ar$hln field" and "m from the ar$pln field", and they are read
        // below where six and four put them: a packet that says otherwise has other octets there.
        if(body.size() < arpSize || loadBigEndian<std::uint16_t>(body, hardwareTypeOffset) != hType
           || loadBigEndian<std::uint16_t>(body, protocolTypeOffset) != pType
           || body[hardwareLengthOffset] != std::byte{hLen}
           || body[protocolLengthOffset] != std::byte{pLen})
        {
            ++host().stats.framesDroppedMalformed;
            return;
        }
        ++host().stats.arpReceived;

        std::uint16_t const operation = loadBigEndian<std::uint16_t>(body, operationOffset);
        MacAddress const    senderMac{body.subspan(senderMacOffset).first<6>()};
        Ipv4Address const   senderIp{body.subspan(senderIpOffset).first<4>()};
        Ipv4Address const   targetIp{body.subspan(targetIpOffset).first<4>()};

        // Only a *request* aimed at us earns a cache slot of its own: we are
        // about to reply and will very likely need that MAC again. A reply is
        // never sufficient reason, however it is addressed - an unsolicited
        // reply is the whole ARP-poisoning vector, and accepting a flood of
        // them from forged addresses evicts every real neighbour we know.
        // (A reply we *did* ask for still lands, because NeighborCache::learn
        // treats a frame parked on that address as evidence we solicited it.)
        // Somebody else is using our address (RFC 5227).
        //
        // Checked BEFORE the cache is touched, because the one thing that must
        // not happen is learning the intruder's MAC for our own address and
        // then answering our own traffic to it.
        //
        // This is worth detecting because the symptom otherwise is not a
        // network error at all: two hosts answer every ARP request, each one's
        // TCP connections are reset by the other's stack, and the result looks
        // like a flaky link or a broken peer. Nothing in this stack could see
        // it, while IPv6 has had Duplicate Address Detection all along. The
        // trigger is not exotic either: two DHCP servers with overlapping pools
        // can hand the same address to different hosts, and the resulting
        // duplicate-address fault looks nothing like a DHCP bug.
        // A probe in progress: somebody answering for the candidate, or
        // somebody else probing the same candidate (sender 0.0.0.0, target
        // ours), is the conflict RFC 5227 section 2.1.1 describes.
        if(!probing_.isUnspecified() && !(senderMac == host().mac)
           && (senderIp == probing_ || (senderIp.isUnspecified() && targetIp == probing_)))
        {
            probeConflict_ = true;
            ++host().stats.ipv4AddressConflicts;
            return;
        }

        if(host().hasIp() && senderIp == host().ip && !(senderMac == host().mac)) {
            ++host().stats.ipv4AddressConflicts;
            // DEFEND, but only at a bounded rate, and never relinquish.
            //
            // RFC 5227 section 2.4 offers two responses: defend the address with
            // a broadcast announcement, or stop using it. Announcing is what
            // every general-purpose stack does and is usually enough - the other
            // party is often a host probing before it commits, and a single
            // announcement makes it back off. Giving the address up is NOT done
            // here: a false positive would take a working device off the network
            // for good, which is a worse failure than the one being handled.
            //
            // The rate limit is the important half. Answering every conflicting
            // ARP with an announcement is how two hosts saturate a link arguing,
            // so at most one per DefendInterval, and the counter above records
            // every conflict regardless of whether it was answered.
            if(!hasDefended_ || now - defendedAt_ >= defendInterval) {
                defendedAt_  = now;
                hasDefended_ = true;
                NET_LOG_W("arp: {} is also claimed by {} - announcing ours",
                          host().ip.octets,
                          senderMac.octets);
                announceOnce(now);
            }
            return;
        }

        bool const addressedToUs = targetIp == host().ip && host().hasIp();
        bool const mayCreate     = operation == opRequest && addressedToUs;
        // The answer to a question of ours names us as its target (RFC 826, "Packet Reception": the reply swaps the
        // two); a reply to somebody else, or an announcement made as one, is none.
        this->learn(senderIp,
                    senderMac,
                    now,
                    mayCreate,
                    /*override=*/true,
                    /*answer=*/operation == opReply && addressedToUs);

        // Not to a group hardware address (learn refused and counted it): the reply would reach every station of it.
        if(operation == opRequest && addressedToUs && !isGroupMac(senderMac)) {
            sendReply(senderIp, senderMac);
        }
    }

    // The address has come into use - a lease was committed, the link of a configured one is up. RFC 5227 section
    // 2.3: the host "MUST then announce that it is commencing to use this address by broadcasting ANNOUNCE_NUM ARP
    // Announcements, spaced ANNOUNCE_INTERVAL seconds apart", so that nobody keeps "stale ARP cache entries left
    // over from some other host that may previously have been using the same address". The first now, the second
    // from sendOwed(). Nobody asks for one again: one the link does not take stays due, and the time to the next
    // counts from the one that left.
    void announce(time_point now) { announceTimes(announcements, now); }

    // One announcement: the defence (section 2.4: "broadcasting one single ARP Announcement"), or a caller that
    // repeats it itself (NetStack::announcePresence). A second one still to come is not sent beside it: this is it.
    void announceOnce(time_point now) { announceTimes(1, now); }

    // The link has gone: what was still to be announced on it is for nobody on the next one.
    void stopAnnouncing() { announcementsLeft_ = 0; }

    // Every pass of NetStack::serviceSlow. Without an address the call only forgets what was due.
    void sendOwed(time_point now) {
        if(announcementsLeft_ != 0 && (now >= announceAt_ || !host().hasIp())) {
            sendAnnouncement(now);
        }
    }

    // ---- RFC 5227 address conflict detection, the PROBE half ----------------
    //
    // Before an address is committed (a DHCP lease, a static configuration),
    // ask the link whether anyone already has it: an ARP request with sender
    // IP 0.0.0.0 (so nobody learns a mapping from it) and the candidate as
    // target. Any reply for the candidate, or another host's probe for it,
    // during the wait is a conflict. The defence half below (announce on a
    // later conflict) existed; the probe did not, so the device adopted a
    // duplicate lease without ever asking and the server-side DECLINE
    // handling had no client that could trigger it.
    void beginProbe(Ipv4Address candidate) {
        probing_       = candidate;
        probeConflict_ = false;
    }

    // The `left` probes still to go, each when it is due and the link takes it; true once every one has left. One the
    // link refused asked nobody. `next` is when the next is due, and with none left the end of the wait for an
    // objection. RFC 5227 section 2.1.1 has them "spaced randomly, PROBE_MIN to PROBE_MAX seconds apart" (1 to 2 s)
    // and the address used ANNOUNCE_WAIT (2 s) "after the transmission of the last ARP Probe": in sixths of
    // Traits::arpProbeTime one to two, and two. Three that leave together are one probe to a link that loses what
    // comes in a moment, or to a host that is busy for one.
    [[nodiscard]] bool sendProbes(std::uint8_t& left,
                                  time_point&   next,
                                  time_point    now) {
        if(left == 0) { return true; }
        if(now < next || !sendProbe()) { return false; }
        --left;
        constexpr std::chrono::milliseconds unit = Traits::arpProbeTime / 6;
        std::chrono::milliseconds const     spread{
          static_cast<std::int64_t>(keyedDraw(host().secret, now, 0x5E1F'07A3ULL)
                                    % static_cast<std::uint64_t>(unit.count() + 1))};
        next = now + unit + (left == 0 ? unit : spread);
        return left == 0;
    }

    [[nodiscard]] bool probeConflicted() const { return probeConflict_; }

    void endProbe() { probing_ = Ipv4Address{}; }

    // False: not sent - no address of ours to ask from, no packet, or the link did not take it.
    [[nodiscard]] bool sendRequest(Ipv4Address       target,
                                   MacAddress const& to = broadcastMac) {
        if(!host().hasIp() || !host().placeToAsk(frameSize)) { return false; }
        FrameBuilder<Traits> frame{host(), frameSize};
        if(!frame) { return false; }
        // The target MAC is what we are asking for, so it goes out as zeroes
        // in the ARP body while the Ethernet destination is the broadcast.
        auto const bytes = frame.bytes();
        build(bytes, opRequest, host().mac, host().ip, to, target);
        auto const body = bytes.subspan(EthHeader::size);
        std::ranges::fill(body.subspan(targetMacOffset, 6), std::byte{0});
        return host().asked(frame.send(frameSize));
    }

    // One the link does not take is gone, and counted: whoever asked asks again.
    void sendReply(Ipv4Address targetIp,
                   MacAddress  targetMac) {
        FrameBuilder<Traits> frame{host(), frameSize};
        if(frame) {
            build(frame.bytes(), opReply, host().mac, host().ip, targetMac, targetIp);
            if(frame.send(frameSize)) { return; }
        }
        ++host().stats.neighborAnswersRefused;
    }

    // NeighborCache hook: "who has this IPv4 address?"
    [[nodiscard]] bool solicitNeighbor(Ipv4Address target) { return sendRequest(target); }

    // NeighborCache hook: "are you still there?", asked of the neighbour itself. RFC 1122 section 2.3.2.1 (2),
    // the unicast poll: "Actively poll the remote host by periodically sending a point-to-point ARP Request to
    // it, and delete the entry if no ARP Reply is received from N successive polls."
    [[nodiscard]] bool probeNeighbor(Ipv4Address       target,
                                     MacAddress const& hardwareAddress) {
        return sendRequest(target, hardwareAddress);
    }

private:
    time_point   announceAt_{};   // when the next one is due, while any are left
    Ipv4Address  probing_{};
    bool         probeConflict_{false};
    std::uint8_t announcementsLeft_{0};

    void announceTimes(std::uint8_t times,
                       time_point   now) {
        announcementsLeft_ = times;
        announceAt_        = now;
        sendAnnouncement(now);
    }

    // An ARP Announcement: a request with sender and target both our address, broadcast. It tells every listener
    // which hardware address has it, and refreshes their caches.
    [[NET_COLD]] void sendAnnouncement(time_point now) {
        if(!host().hasIp()) {
            announcementsLeft_ = 0;
            return;
        }
        if(!host().placeToAsk(frameSize)) { return; }
        FrameBuilder<Traits> frame{host(), frameSize};
        if(!frame) { return; }
        auto const bytes = frame.bytes();
        build(bytes, opRequest, host().mac, host().ip, broadcastMac, host().ip);
        // Target MAC zero, as in a request: a gratuitous ARP is a request for
        // our own address, which is what makes every listener refresh.
        auto const body = bytes.subspan(EthHeader::size);
        std::ranges::fill(body.subspan(targetMacOffset, 6), std::byte{0});
        if(!host().asked(frame.send(frameSize))) { return; }
        --announcementsLeft_;
        announceAt_ = now + announceInterval;
    }

    [[nodiscard]] bool sendProbe() {
        if(!host().placeToAsk(frameSize)) { return false; }
        FrameBuilder<Traits> frame{host(), frameSize};
        if(frame) {
            auto const bytes = frame.bytes();
            build(bytes, opRequest, host().mac, Ipv4Address{}, broadcastMac, probing_);
            auto const body = bytes.subspan(EthHeader::size);
            std::ranges::fill(body.subspan(targetMacOffset, 6), std::byte{0});
            return host().asked(frame.send(frameSize));
        }
        return host().asked(false);
    }

    // Ethernet header + ARP body into the front of `frame` (>= FrameSize).
    static void build(std::span<std::byte> frame,
                      std::uint16_t        operation,
                      MacAddress const&    senderMac,
                      Ipv4Address          senderIp,
                      MacAddress const&    targetMac,
                      Ipv4Address          targetIp) {
        auto const body = EthHeader::write(frame, targetMac, senderMac, EtherType::arp);
        storeBigEndian<std::uint16_t>(body, hardwareTypeOffset, hType);
        storeBigEndian<std::uint16_t>(body, protocolTypeOffset, pType);
        body[hardwareLengthOffset] = static_cast<std::byte>(hLen);
        body[protocolLengthOffset] = static_cast<std::byte>(pLen);
        storeBigEndian<std::uint16_t>(body, operationOffset, operation);
        std::ranges::copy(senderMac.octets, body.begin() + senderMacOffset);
        std::ranges::copy(senderIp.octets, body.begin() + senderIpOffset);
        std::ranges::copy(targetMac.octets, body.begin() + targetMacOffset);
        std::ranges::copy(targetIp.octets, body.begin() + targetIpOffset);
    }
};

}   // namespace Kvasir::Net

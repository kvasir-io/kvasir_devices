#pragma once
// The half of ARP (IPv4) and Neighbor Discovery (IPv6) that is not about ARP or
// NDP: turning a next-hop address into a link-layer address, and holding the
// frames that cannot leave until that mapping exists.
//
// Both protocols answer the same question - "which MAC goes in front of this
// frame?" - the same way: a small expiring cache, a parking area for frames
// whose next hop is unresolved, and a retry timer that keeps asking until an
// answer arrives or the attempt budget runs out. Only the address family, the
// sizing/timing knobs and the message that asks differ, so those are the
// template parameters and the rest is written once instead of twice.
//
// A resolver derives from this and supplies solicitNeighbor(Address):
// ArpResolver emits an ARP request, NdpResolver a Neighbor Solicitation, and
// both say whether the link took it. The
// members that need the hook take the object as a deduced `this` parameter, so
// calling them through the derived reference binds the hook at compile time -
// no function pointer is stored, nothing is type-erased, and the call inlines
// like a direct one. A resolver that forgot the hook fails to compile at the
// call.
//
// Lifetime: the cache references the HostContext it sends through, which - as
// everywhere in this stack - must outlive it. Parked frames are copies in the
// cache's own storage, so the caller's buffer (or Packet) is free the moment
// sendResolved() returns; a parked frame goes out when the address resolves
// and is dropped when the attempts run out. sendResolved says which of the three
// it was (Dispatch): sent, parked - as good as sent to the layer above, whose own
// retransmission covers a parked frame dropped later (TCP's timer) - or refused,
// the caller's cue to retry at its own layer (TCP does, UDP does not). Nothing is
// allocated: cache and parking area are fixed arrays sized by the Policy.

#include "kvasir/Net/Address.hpp"
#include "kvasir/Net/Endian.hpp"
#include "kvasir/Net/Ethernet.hpp"
#include "kvasir/Net/FaultInjection.hpp"
#include "kvasir/Net/Host.hpp"
#include "kvasir/Net/Hot.hpp"
#include "kvasir/Net/Instant.hpp"
#include "kvasir/Net/NetTraits.hpp"
#include "kvasir/Net/Packet.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <span>
#include <type_traits>
#include <utility>

namespace Kvasir::Net {

// The per-protocol knobs, lifted out of the traits so the shared code names
// them once. Arp.hpp and Ipv6.hpp each provide a policy that forwards the
// matching NetTraits constants.
template<typename P>
concept NeighborPolicyLike = requires {
    { P::cacheEntries } -> std::convertible_to<std::size_t>;
    { P::pendingFrames } -> std::convertible_to<std::size_t>;
    { P::entryTtl } -> std::convertible_to<std::chrono::milliseconds>;
    { P::retryInterval } -> std::convertible_to<std::chrono::milliseconds>;
    { P::maxRetries } -> std::convertible_to<std::uint8_t>;
    // Neighbour unreachability detection (RFC 4861 section 7.3; for ARP the unicast poll of RFC 1122 section
    // 2.3.2.1): whether; how long a confirmation holds; how long after the first frame to a neighbour nothing
    // has confirmed the first probe goes out; how many probes, retryInterval apart, may go unanswered.
    { P::reachability } -> std::convertible_to<bool>;
    { P::reachableTime } -> std::convertible_to<std::chrono::milliseconds>;
    { P::delayFirstProbe } -> std::convertible_to<std::chrono::milliseconds>;
    { P::maxProbes } -> std::convertible_to<std::uint8_t>;
};

template<std::equality_comparable Address,
         ClockLike                Clock,
         NetTraitsLike            Traits,
         NeighborPolicyLike       Policy>
struct NeighborCache {
    using time_point = typename Clock::time_point;

    struct Entry {
        Address    address{};
        MacAddress hardwareAddress{};
        // Not set: the slot never held a neighbour (probeLastHeard). Not the clock's epoch: with an entryTtl of zero
        // a neighbour learned at the epoch expires at it.
        Instant<Clock> expiry{};
        bool           valid{false};

        // With Policy::reachability, the states of RFC 4861 section 7.3.2 - REACHABLE while `reachableUntil` is
        // ahead; STALE when it is not set or past; and with `probeAt` set a frame went out to a stale
        // neighbour and a probe is due then: DELAY while `probes` is 0, PROBE after. `reachableUntil` is when
        // that frame went out, then - or when its first probe became due by doubt().
        struct Reach {
            Instant<Clock> reachableUntil{};
            Instant<Clock> probeAt{};
            std::uint8_t   probes{0};
        };

        struct NoReach {};

        [[no_unique_address]] std::conditional_t<Policy::reachability, Reach, NoReach> reach{};
    };

    // A frame waiting for its next hop's hardware address.
    //
    // This holds a pool packet, not a copy. Holding a full ethMtu array per
    // entry - which is what this used to do - reserved kilobytes permanently
    // for a queue that is almost always empty, and paid a whole-frame memcpy
    // on every parked send. The pool exists precisely so buffers can be lent
    // out for exactly as long as they are needed.
    struct Pending {
        Address        nexthop{};
        Packet<Traits> frame{};
        time_point     nextRetry{};
        std::uint8_t   retries{};
        bool           used{false};
        // When it was parked: the count of frames parked here before it (flushPending).
        std::uint16_t order{};
    };

    // When an address was last asked for. RFC 1122 section 2.3.2.1: "A mechanism to prevent ARP flooding
    // (repeatedly sending an ARP Request for the same IP address, at a high rate) MUST be included. The
    // recommended maximum rate is 1 per second per destination." RFC 4861 section 7.2.2, of Neighbor
    // Solicitations: "at most one solicitation per neighbor every RetransTimer milliseconds". Both are
    // Policy::retryInterval here (arpRequestRetry, ndpRetry: 1 s). Without it every send to an unresolved
    // address asked again - a burst of N datagrams was N broadcasts - and each parked frame retried on its own
    // timer, N frames for one address N questions per interval.
    //
    // Kept apart from the parked frames, because the frame is not what was asked about: a send the pool could
    // not park, a parked frame overwritten by another address's or one that gave up must not reset the
    // address's limit. A record older than the interval is free; when every record is fresh a NEW address is
    // not asked now (its parked frame asks on its next retry), which also bounds the addresses asked about per
    // interval to `pendingFrames`.
    //
    // `owed`: the link did not take the question - its staging ring full, no packet to build it in. Nobody was asked,
    // so no answer is waited for; service() asks as soon as the link takes it.
    struct Solicitation {
        time_point at{};
        Address    address{};
        bool       used{false};
        bool       owed{false};
    };

    std::array<Entry, Policy::cacheEntries>         cache{};
    std::array<Pending, Policy::pendingFrames>      pending{};
    std::array<Solicitation, Policy::pendingFrames> solicitations{};

    explicit NeighborCache(HostContext<Traits>& host) : host_{host} {}

    // Forget every neighbour and drop every parked frame. For a link that
    // went down: the addresses learned on it belong to the old segment, and
    // a frame parked for a next hop that no longer exists would otherwise
    // sit through its retries against the new one. The addresses learned on
    // the link go with it, before this runs (NetStack::onLinkLost: the lease,
    // every IPv6 address, the link-local one while SLAAC starts over): a
    // frame that would have left from one is counted as such
    // (dropFromGoneSource); one from a configured address is just dropped.
    void clear() {
        for(auto& entry : cache) { entry = Entry{}; }
        for(auto& parked : pending) {
            if(parked.used) { (void)dropFromGoneSource(parked); }
            parked.frame.reset();
            parked = Pending{};
        }
        for(auto& record : solicitations) { record = Solicitation{}; }
    }

    [[nodiscard]] std::optional<MacAddress> lookup(Address address) const {
        for(auto const& entry : cache) {
            if(entry.valid && entry.address == address) { return entry.hardwareAddress; }
        }
        return std::nullopt;
    }

    void insert(Address    address,
                MacAddress hardwareAddress,
                time_point now) {
        Entry* slot = nullptr;
        for(auto& entry : cache) {
            if(entry.valid && entry.address == address) {
                slot = &entry;
                break;
            }
        }
        if(slot == nullptr) {
            for(auto& entry : cache) {
                if(!entry.valid) {
                    slot = &entry;
                    break;
                }
            }
        }
        if(slot == nullptr) {   // evict the entry closest to expiry
            slot = &cache.front();
            for(auto& entry : cache) {
                if(entry.expiry.at() < slot->expiry.at()) { slot = &entry; }
            }
        }
        slot->address         = address;
        slot->hardwareAddress = hardwareAddress;
        slot->expiry          = now + Policy::entryTtl;
        slot->valid           = true;
        // New, or at a new hardware address: nothing has confirmed that frames reach it there (RFC 4861
        // section 7.3.3: "the state SHOULD also be set to STALE").
        slot->reach = {};
    }

    // Send `frame` (a complete Ethernet frame whose first 6 bytes are a dst-MAC
    // placeholder) to `nexthop`. If the link-layer address is cached the frame
    // goes out immediately: sent, or refused when the driver does not take it.
    // Otherwise the frame is parked and a solicitation is emitted (at most one
    // per address per retry interval): parked, or refused when there was no
    // place or packet to park it in (both counted where they happen).
    [[nodiscard]] Dispatch sendResolved(this auto&           self,
                                        Address              nexthop,
                                        std::span<std::byte> frame,
                                        time_point           now) {
        if(auto hardwareAddress = self.lookup(nexthop)) {
            std::ranges::copy(hardwareAddress->octets, frame.begin());
            self.noteUse(nexthop, now);
            return self.host().sendFrame(frame) ? Dispatch::sent : Dispatch::refused;
        }
        bool const parked = self.parkCopy(nexthop, frame, now);
        self.solicit(nexthop, now);
        return parked ? Dispatch::parked : Dispatch::refused;
    }

    // Zero-copy variant: on a cache hit the packet goes to the driver without a
    // copy; on a miss it is parked via the copying path (rare - the first frame
    // to a not-yet-resolved host). The packet is always consumed.
    // `frame` is taken by value, not as Packet&&: clang 23.1.1's lifetime
    // analysis (-Wlifetime-safety-*) segfaults on a deduced-`this` member with
    // an rvalue-reference parameter called with a prvalue (builder.take(len)).
    [[nodiscard]] Dispatch sendResolved(this auto&     self,
                                        Address        nexthop,
                                        Packet<Traits> frame,
                                        time_point     now) {
        if(auto hardwareAddress = self.lookup(nexthop)) {
            std::ranges::copy(hardwareAddress->octets, frame.data().begin());
            self.noteUse(nexthop, now);
            return self.host().sendPacket(std::move(frame)) ? Dispatch::sent : Dispatch::refused;
        }
        bool const parked = self.parkPacket(nexthop, std::move(frame), now);
        self.solicit(nexthop, now);
        return parked ? Dispatch::parked : Dispatch::refused;
    }

    // Whether the address is known - for a sender that keeps what it has to say until then, instead of leaving a frame
    // here, where a later one may push it out (freeSlot). It has waited for `waited`, and the address is asked for as
    // for a parked frame meanwhile: Policy::maxRetries times, a retry interval apart (service).
    [[NET_COLD]] [[nodiscard]] bool resolve(this auto&                self,
                                            Address                   address,
                                            std::chrono::milliseconds waited,
                                            time_point                now) {
        if(self.lookup(address)) { return true; }
        if(waited < Policy::maxRetries * Policy::retryInterval) { (void)self.ask(address, now); }
        return false;
    }

    // A neighbor announced itself (ARP sender fields, NDP link-layer options):
    // remember it and release whatever was waiting on it.
    //
    // `mayCreate` says whether this announcement is reason enough to take a
    // cache slot for an address we were not previously interested in. It is
    // false for anything unsolicited - a gratuitous ARP reply, an NDP NA
    // nobody asked for - because otherwise any host on the link can fill the
    // cache with entries for addresses that do not exist and evict the ones
    // that do (RFC 4861 section 7.2.5 requires exactly this restraint). Such
    // announcements still *refresh* an entry we already hold, which is what
    // keeps a peer that legitimately changed its MAC reachable.
    //
    // `override` is RFC 4861's Override flag (section 7.2.5): whether an
    // advertisement may REPLACE a differing cached link-layer address. ARP
    // has no such flag and passes true; NDP passes what the NA said. With it
    // clear, a differing address is left alone whether or not we solicited -
    // a solicited NA with Override clear is how a proxy answers without
    // claiming to be the owner.
    //
    // `answer`: the message is one that a question draws - an ARP reply to us, an NA with the Solicited flag. Only
    // that confirms the neighbour as reachable, and only where we asked: RFC 4861 section 7.3.1, any other message
    // "confirms only the one-way path from the sender to the recipient node". Its request to us while we probe it
    // tells that we hear it, not that it hears us; the probe runs on (Linux v6.12 the same, arp_process and
    // ndisc_recv_na: NUD_REACHABLE for these two, else NUD_STALE, which leaves an entry with that address as it is).
    void learn(Address    address,
               MacAddress hardwareAddress,
               time_point now,
               bool       mayCreate = true,
               bool       override  = true,
               bool       answer    = true) {
        // A group hardware address is no neighbour's own - the rule RFC 1812 section 3.3.2 gives routers: "A router
        // MUST not believe any ARP reply that claims that the Link Layer address of another host or router is a
        // broadcast or multicast address". Learned, everything sent to that neighbour went to every station of the
        // group. Neither cached nor answered (Arp::onArp and icmpv6OnReceive ask isGroupMac too). Linux learns it
        // (arp_process and ndisc_recv_ns hand the address to neigh_update as given): a deliberate departure.
        if(isGroupMac(hardwareAddress)) {
            ++host_.get().stats.neighborGroupMacRefused;
            return;
        }
        // Did *we* ask? A frame parked on this address means we sent a
        // request and are waiting for exactly this answer; so does a question
        // about it within the last retry interval with no frame behind it (the
        // silent-link watch's probe, probeLastHeard), or a unicast probe of the
        // entry within that interval, which may have gone without a record
        // (probing). Those are the evidence available at this layer that an
        // announcement was invited.
        bool const solicited
          = pendingFor(address) || askedRecently(address, now) || probing(address, now);
        bool const confirms   = solicited && answer;
        bool const permissive = Traits::neighborUnsolicitedMayCreate;

        Entry* existing = nullptr;
        for(auto& entry : cache) {
            if(entry.valid && entry.address == address) {
                existing = &entry;
                break;
            }
        }

        if(existing == nullptr) {
            // Creating an entry costs a cache slot, so an announcement nobody
            // asked for must not do it - otherwise any host on the link can
            // fill the cache with addresses that do not exist and evict the
            // ones in use (RFC 4861 section 7.2.5).
            if(!mayCreate && !solicited && !permissive) {
                ++host_.get().stats.neighborUnsolicitedIgnored;
                return;
            }
        } else if(existing->hardwareAddress == hardwareAddress) {
            // Same answer as we already hold: no trust needed to extend it.
            existing->expiry = now + Policy::entryTtl;
            if(confirms) { confirmEntry(*existing, now); }
            flushPending(address, hardwareAddress);
            return;
        } else if(!override || (!solicited && !mayCreate && !permissive)) {
            // Section 7.2.5: Override clear and the address differs - the
            // cached one stands.
            //
            // A *different* hardware address for a neighbour we already know,
            // arriving unbidden, is the ARP/NDP spoofing attack in its entirety
            // - one packet redirects everything we send to that peer. Refuse
            // it. A peer that genuinely moved becomes reachable again when the
            // entry expires and we ask for ourselves - or at once, when its
            // announcement is one we would have created an entry from anyway
            // (an ARP request addressed to us, an NA with Override set): the
            // same trust that may take a slot may move one.
            ++host_.get().stats.neighborUnsolicitedIgnored;
            // "If the state of the entry is REACHABLE, set it to STALE, but do not update the entry in any other
            // way" (section 7.2.5, Override clear): the next frame to it has it asked.
            if constexpr(Policy::reachability) {
                if(!override && reachable(*existing, now)) { existing->reach = {}; }
            }
            return;
        }

        insert(address, hardwareAddress, now);
        if(confirms) { confirm(address, now); }
        flushPending(address, hardwareAddress);
    }

    // Was this address asked for within the last retry interval (a Solicitation record, see mayAsk)?
    [[nodiscard]] bool askedRecently(Address    address,
                                     time_point now) const {
        for(auto const& record : solicitations) {
            if(record.used && !record.owed && record.address == address
               && now - record.at < Policy::retryInterval)
            {
                return true;
            }
        }
        return false;
    }

    // Was this neighbour probed within the last retry interval - PROBE (RFC 4861 section 7.3.2), the next probe
    // still ahead (`probeAt` is set a retry interval after each)? A probe may go without a record (service), so
    // this, not askedRecently, says its answer was invited. Not in DELAY: nothing was asked then.
    [[nodiscard]] bool probing([[maybe_unused]] Address    address,
                               [[maybe_unused]] time_point now) const {
        if constexpr(Policy::reachability) {
            for(auto const& entry : cache) {
                if(entry.valid && entry.address == address) {
                    return entry.reach.probes > 0 && !entry.reach.probeAt.reached(now);
                }
            }
        }
        return false;
    }

    // Is a frame parked waiting for this address' hardware address?
    [[nodiscard]] bool pendingFor(Address address) const {
        for(auto const& parked : pending) {
            if(parked.used && parked.nexthop == address) { return true; }
        }
        return false;
    }

    // Release every frame parked on `address` now that its MAC is known - unless the address it leaves from went
    // while it waited (dropFromGoneSource): an answer can arrive before the next service() pass has looked.
    //
    // In the order they were parked, not of their places: a place freed by another neighbour's answer takes the next
    // frame, which then sits ahead of older ones - two SYN-ACKs of one handshake left with their timestamps going
    // back (RFC 7323 section 5.4: the peer's PAWS drops the older). Linux queues behind an unresolved neighbour and
    // sends in that order (v6.12 net/core/neighbour.c: __neigh_event_send onto the tail of arp_queue, __neigh_update
    // from its head). Out of line: an answer to a question, from ARP's and NDP's receive paths and service().
    [[NET_COLD]] void flushPending(Address    address,
                                   MacAddress hardwareAddress) {
        for(;;) {
            Pending* oldest = nullptr;
            for(auto& parked : pending) {
                if(parked.used && parked.nexthop == address
                   && (oldest == nullptr
                       || static_cast<std::int16_t>(parked.order - oldest->order) < 0))
                {
                    oldest = &parked;
                }
            }
            if(oldest == nullptr) { return; }
            if(dropFromGoneSource(*oldest)) { continue; }
            std::ranges::copy(hardwareAddress.octets, oldest->frame.data().begin());
            sendParked(*oldest);
        }
    }

    // The question the link refused, once more. Refused again, its time stays: a retry interval after it was last asked
    // for, who sends to the address may ask himself (mayAsk). The ring may be full at every pass and have room in
    // between. Out of line as probeDue() is: service() runs every few milliseconds in the hot set, these two rarely.
    [[NET_COLD]] void askOwed(this auto&    self,
                              Solicitation& record,
                              time_point    now) {
        if(self.solicitNeighbor(record.address)) {
            record.owed = false;
            record.at   = now;
        }
    }

    // A frame went out to a stale neighbour, and it is time to probe it or to give it up.
    [[NET_COLD]] void probeDue(this auto& self,
                               Entry&     entry,
                               time_point now) {
        // RFC 4861 section 7.3.3: "If no response is received after waiting RetransTimer
        // milliseconds after sending the MAX_UNICAST_SOLICIT solicitations, retransmissions cease
        // and the entry SHOULD be deleted. Subsequent traffic to that neighbor will recreate the
        // entry and perform address resolution again." Deleted as an expired one is: no longer used,
        // still the neighbour heard from last - wiped, it left the silent-link watch nobody to ask
        // (probeLastHeard), and a receive path that died behind it was never restarted.
        if(entry.reach.probes >= Policy::maxProbes) {
            ++self.host_.get().stats.neighborUnreachable;
            entry.valid = false;
            return;
        }
        // "Upon entering the PROBE state, a node sends a unicast Neighbor Solicitation message to
        // the neighbor using the cached link-layer address", and again "every RetransTimer
        // milliseconds" - and never more often than that to one neighbour, whoever asks: held while
        // its own address was asked within the interval. It takes a record of the question when one
        // is free, and goes without one when none is: the records are shared by every question, and
        // frames to `pendingFrames` addresses nobody has (forged sources) take all of them each
        // interval - a probe that waited for one never left, was never counted, and an entry in use
        // (noteUse) then stayed on a dead or wrong hardware address while that traffic lasted.
        //
        // One the link refused was not sent: neither counted nor waited for, it is due again on the next
        // pass. Counted, three that met a full staging ring gave up a neighbour that was there and had
        // been asked nothing. But not for ever: refused twice as long after the first was due as the
        // probes would have taken, the entry goes all the same - a neighbour that is gone, or has another
        // hardware address, must not stay in use because the link has no room. One that is there answers
        // the question to everybody that the next frame to it asks.
        Solicitation* const record = self.mayAsk(entry.address, now);
        bool                taken  = true;
        if(record != nullptr || !self.askedRecently(entry.address, now)) {
            taken = self.probeNeighbor(entry.address, entry.hardwareAddress);
            if(taken) {
                ++self.host_.get().stats.neighborProbesSent;
                ++entry.reach.probes;
            } else {
                if(record != nullptr) { record->used = false; }
                if(now - entry.reach.reachableUntil.at()
                   >= Policy::delayFirstProbe + 2 * Policy::maxProbes * Policy::retryInterval)
                {
                    ++self.host_.get().stats.neighborUnreachable;
                    entry.valid = false;
                    return;
                }
            }
        }
        if(taken) { entry.reach.probeAt = now + Policy::retryInterval; }
    }

    // Periodic upkeep: expire cache entries and retransmit/drop parked frames.
    void service(this auto& self,
                 time_point now) {
        for(auto& record : self.solicitations) {
            if(record.owed) { self.askOwed(record, now); }
        }
        for(auto& entry : self.cache) {
            if(!entry.valid) { continue; }
            if constexpr(Policy::reachability) {
                if(entry.reach.probeAt.reached(now)) { self.probeDue(entry, now); }
            }
            if(entry.expiry.reached(now)) { entry.valid = false; }
        }
        for(auto& parked : self.pending) {
            if(!parked.used || self.dropFromGoneSource(parked)) { continue; }
            if(auto hardwareAddress = self.lookup(parked.nexthop)) {
                // With every other frame that waits for it, in order.
                self.flushPending(parked.nexthop, *hardwareAddress);
                continue;
            }
            if(now >= parked.nextRetry) {
                if(parked.retries >= Policy::maxRetries) {
                    // Give up. The packet must be handed back explicitly:
                    // clearing `used` alone would leave the pool slot held
                    // until this Pending entry happened to be reused, which is
                    // a slow leak of the very resource the queue depends on.
                    // Counted: the counter existed, was described in the
                    // metrics dump, and was never incremented.
                    ++self.host_.get().stats.neighborResolutionFailed;
                    parked.frame = Packet<Traits>{};
                    parked.used  = false;   // the upper layer (TCP) will retry
                    continue;
                }
                // A retry whose address another parked frame asked for within the interval is
                // counted as an attempt all the same: the frame's life stays bounded by maxRetries.
                ++parked.retries;
                parked.nextRetry = now + Policy::retryInterval;
                self.solicit(parked.nexthop, now);
            }
        }
    }

    // Ask once more for the neighbour heard from last - the entry learned or refreshed last, valid, expired or given
    // up (only clear() forgets them) - through the resolver's hook, like a resolution (one question per address per
    // retry interval). What the silent-link watch asks a link nothing arrives from (LinkSilence.hpp): the answer
    // is a received frame. False when no neighbour was ever learned here.
    [[nodiscard]] bool probeLastHeard(this auto& self,
                                      time_point now) {
        Entry const* last = nullptr;
        for(auto const& entry : self.cache) {
            if(entry.expiry.set() && (last == nullptr || last->expiry.at() < entry.expiry.at())) {
                last = &entry;
            }
        }
        if(last == nullptr) { return false; }
        self.solicit(last->address, now);
        return true;
    }

    // ---- reachability (Policy::reachability) --------------------------------------------------------------

    // Reachability confirmed from above. RFC 4861 section 7.3.1: "receipt of a (new) acknowledgment indicates
    // that previously sent data reached the peer". Of an entry there is: "upper-layer advice has no effect on
    // entries in the INCOMPLETE state", and none is made of it.
    void confirm([[maybe_unused]] Address    address,
                 [[maybe_unused]] time_point now) {
        if constexpr(Policy::reachability) {
            if(Entry* const entry = find(address)) { confirmEntry(*entry, now); }
        }
    }

    // The opposite advice: what was sent to this neighbour goes unanswered. RFC 1122 section 2.3.2.1 (4) has it
    // "invalidate the corresponding cache entry"; here the entry is asked about first - its unicast probes begin on
    // the next service pass, not when the last confirmation has run out and delayFirstProbe is over - and whoever
    // doubts goes on sending meanwhile. An answer ends it, or advice that the neighbour is reachable; three probes
    // unanswered drop the entry, as ever. From REACHABLE straight to PROBE is a step of our own: to RFC 4861 (appendix
    // E.1) such advice "could serve as a hint that the forward path [...] might not be working". Nothing while it is
    // being probed: begun again, the probes would never be over for as long as somebody doubts, nor the entry gone.
    [[NET_COLD]] void doubt([[maybe_unused]] Address    address,
                            [[maybe_unused]] time_point now) {
        if constexpr(Policy::reachability) {
            Entry* const entry = find(address);
            if(entry == nullptr || entry->reach.probes != 0) { return; }
            // Kept once a probe is due: an entry whose probes the link refuses is given up by it (service()).
            if(!entry->reach.probeAt.set()) { entry->reach.reachableUntil = now; }
            entry->reach.probeAt = now;
        }
    }

    // Whether something has confirmed the neighbour within Policy::reachableTime. Without the policy: whether
    // the cache has it.
    [[nodiscard]] bool isReachable(Address                     address,
                                   [[maybe_unused]] time_point now) const {
        for(auto const& entry : cache) {
            if(!entry.valid || !(entry.address == address)) { continue; }
            if constexpr(Policy::reachability) {
                return reachable(entry, now);
            } else {
                return true;
            }
        }
        return false;
    }

    // A frame goes out to this neighbour. Section 7.3.3: "The first time a node sends a packet to a neighbor
    // whose entry is STALE, the sender changes the state to DELAY and sets a timer to expire in
    // DELAY_FIRST_PROBE_TIME seconds." And an entry that carries traffic is not aged out under it: what ends
    // it is a probe that goes unanswered.
    [[gnu::always_inline]] void noteUse([[maybe_unused]] Address    address,
                                        [[maybe_unused]] time_point now) {
        if constexpr(Policy::reachability) {
            Entry* const entry = find(address);
            if(entry == nullptr) { return; }
            entry->expiry = now + Policy::entryTtl;
            if(!entry->reach.probeAt.set() && !reachable(*entry, now)) {
                entry->reach.reachableUntil = now;
                entry->reach.probeAt        = now + Policy::delayFirstProbe;
                entry->reach.probes         = 0;
            }
        }
    }

    [[nodiscard]] HostContext<Traits>& host() const { return host_.get(); }

private:
    std::reference_wrapper<HostContext<Traits>> host_;
    std::uint16_t parked_{0};   // frames parked so far, modulo 2^16: the next one's Pending::order

    [[NET_WARM]] [[nodiscard]] Entry* find(Address address) {
        for(auto& entry : cache) {
            if(entry.valid && entry.address == address) { return &entry; }
        }
        return nullptr;
    }

    void confirmEntry([[maybe_unused]] Entry&     entry,
                      [[maybe_unused]] time_point now) {
        if constexpr(Policy::reachability) {
            entry.reach.reachableUntil = now + Policy::reachableTime;
            entry.reach.probeAt.clear();
            entry.reach.probes = 0;
        }
    }

    template<typename E>
    [[nodiscard]] static bool reachable(E const&   entry,
                                        time_point now) {
        return entry.reach.reachableUntil.set() && !entry.reach.reachableUntil.reached(now);
    }

    // The one place a solicitation to everybody leaves: the resolver's hook, unless the address was asked for
    // within Policy::retryInterval or no record is free (see Solicitation), counted then. (A unicast probe of an
    // entry in use asks through mayAsk too, but does not wait for a free record: service.)
    void solicit(this auto& self,
                 Address    address,
                 time_point now) {
        if(!self.ask(address, now)) { ++self.host_.get().stats.neighborSolicitsLimited; }
    }

    // False: not now (mayAsk).
    [[nodiscard]] bool ask(this auto& self,
                           Address    address,
                           time_point now) {
        Solicitation* const record = self.mayAsk(address, now);
        if(record == nullptr) { return false; }
        record->owed = !self.solicitNeighbor(address);
        return true;
    }

    // Whether `address` may be asked for now: the question's record when it may, else nullptr.
    [[nodiscard]] Solicitation* mayAsk(Address    address,
                                       time_point now) {
        Solicitation* free = nullptr;
        for(auto& record : solicitations) {
            bool const fresh = record.used && now - record.at < Policy::retryInterval;
            if(record.used && record.address == address) {
                if(fresh) { return nullptr; }
                free = &record;
                break;
            }
            if(!fresh && free == nullptr) { free = &record; }
        }
        if(free != nullptr) { *free = Solicitation{.at = now, .address = address, .used = true}; }
        return free;
    }

    // A frame parked here was built whole, its source address in it, when it was sent; the address can go while it
    // waits - a lease that ran out, a DHCP NAK, another lease in its place, an IPv6 address whose valid lifetime
    // ended, a DHCPv6 address withdrawn, declined or replaced. Released afterwards, it left from an address that is
    // no longer the host's (RFC 2131 section 4.4.5: the client "MUST ... stop using the address"; RFC 4862 section
    // 5.5.4: "An invalid address MUST NOT be used as a source address in outgoing communications"), and an answer
    // to it would go to whoever holds that address now. Dropped and counted instead, on the first pass after the
    // change (service) or when the neighbour's answer would release it (flushPending); the upper layer sends
    // again, from the address it has then (TCP's connection on the address that went ends: Tcp::followAddress). A
    // deprecated IPv6 address is still the host's (isOurUnicast). True when it was dropped.
    [[nodiscard]] bool dropFromGoneSource(Pending& parked) {
        if(!host().sourceGone(parked.frame.data())) { return false; }
        ++host().stats.neighborParkedSourceGone;
        parked.frame = Packet<Traits>{};
        parked.used  = false;
        return true;
    }

    void sendParked(Pending& parked) {
        if(!host().sendPacket(std::move(parked.frame))) { ++host().stats.neighborFlushDropped; }
        // Hand the packet back explicitly, exactly as the give-up path above
        // does and for exactly the same reason.
        //
        // `std::move` here is a cast, not a transfer: whether the packet
        // actually leaves depends on the sink taking it. A driver's sink does
        // when it has room - `TxStagingRing::push` moves - and does NOT when
        // it is full, because push returns false without moving so that the
        // caller still owns the frame and can retry. This entry is not going
        // to retry: `used` is cleared either way. Without this line the pool
        // slot then stays held until this Pending entry happens to be reused -
        // bounded by PendingFrames, and still the exact resource the parking
        // queue depends on.
        //
        // Found by test_neighbor_cache, which watched the pool not come back.
        parked.frame = Packet<Traits>{};
        parked.used  = false;
    }

    Pending* freeSlot() {
        static_assert(Policy::pendingFrames != 0,
                      "a neighbour cache has at least one place to park a frame");
        Pending* longest = pending.data();
        for(auto& parked : pending) {
            if(!parked.used) { return &parked; }
            // Which has waited longest: the one asked about most often, and of those the one whose next
            // question is due first.
            if(parked.retries > longest->retries
               || (parked.retries == longest->retries && parked.nextRetry < longest->nextRetry))
            {
                longest = &parked;
            }
        }
        // Every place is taken, and losing one parked frame is what a full parking area means; the upper layer
        // (TCP) sends again. The frame that has waited longest gives way - it has had the most of its chances -
        // and is counted. It used to be whichever sat in the first place: the same place every time, so the
        // connection whose frame had landed there lost it again on every retry, and nothing said so.
        ++host().stats.neighborParkedDropped;
        longest->frame = Packet<Traits>{};
        longest->used  = false;
        return longest;
    }

    // Whether a frame may wait here, in the packet it holds, and leave the pool its receive reserve
    // (PacketPool::receiveReserve) - the slot the driver reads the next frame into and the one an answer is built
    // in. The parking area is no queue the application empties, but it is one nobody else does
    // either while the neighbour is silent: sockets the application did not read held the pool down to the
    // reserve, telemetry for a neighbour gone from the link parked in the last two slots, and from then on not
    // one ARP request for our address was answered, not one segment acknowledged - the parked frames gave up
    // after their retries and the next datagrams took their slots again. A frame not parked is a frame not sent,
    // as from a full parking area, and counted the same way: the upper layer sends again, the solicitation still
    // goes out. An armed table_full (FaultInjection.hpp) refuses the place the same way.
    [[nodiscard]] bool mayPark(std::size_t size) {
        if(FaultInjectorT<Traits::faultInjection>::instance().fire(FaultKind::tableFull)) {
            ++host().stats.neighborParkedDropped;
            return false;
        }
        if(host().pool->leavesReserve(size, /*taken=*/true)) { return true; }
        ++host().stats.neighborParkedDropped;
        return false;
    }

    void arm(Pending&   slot,
             Address    nexthop,
             time_point now) {
        slot.nexthop   = nexthop;
        slot.nextRetry = now + Policy::retryInterval;
        slot.retries
          = 1;   // the sendResolved() that parked asked (or was held back by the limit): one attempt
        slot.used  = true;
        slot.order = parked_++;
    }

    // Park a frame the caller owns elsewhere: it has to be copied into a pool
    // packet, because the caller's buffer is usually a stack array that will
    // be gone by the time the address resolves. False: not parked.
    [[nodiscard]] bool parkCopy(Address              nexthop,
                                std::span<std::byte> frame,
                                time_point           now) {
        if(host().pool == nullptr) { return false; }
        auto packet = host().pool->allocate(frame.size(), 0);
        if(!packet) {
            ++host().stats.packetPoolExhausted;
            return false;   // pool exhausted: drop, exactly as a full queue would
        }
        if(!mayPark(frame.size())) { return false; }   // the packet goes back
        std::copy(frame.begin(), frame.end(), packet.data().begin());
        Pending* slot = freeSlot();
        slot->frame   = std::move(packet);
        arm(*slot, nexthop, now);
        return true;
    }

    // Park a packet the caller already owns - no copy at all. False: not parked.
    [[nodiscard]] bool parkPacket(Address          nexthop,
                                  Packet<Traits>&& frame,
                                  time_point       now) {
        if(host().pool != nullptr && !mayPark(frame.size())) {
            frame.reset();
            return false;
        }
        Pending* slot = freeSlot();
        slot->frame   = std::move(frame);
        arm(*slot, nexthop, now);
        return true;
    }
};

}   // namespace Kvasir::Net

#pragma once
#include "kvasir/Net/Dns.hpp"
#include "kvasir/Net/DnsMessage.hpp"
#include "kvasir/Net/Durations.hpp"
#include "kvasir/Net/EphemeralPort.hpp"
#include "kvasir/Net/FrameWriter.hpp"
#include "kvasir/Net/Handles.hpp"
#include "kvasir/Net/Hot.hpp"
#include "kvasir/Net/Instant.hpp"
#include "kvasir/Net/Isn.hpp"
#include "kvasir/Net/NetTraits.hpp"
#include "kvasir/Net/Tick.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <chrono>
#include <cstdint>
#include <optional>
#include <span>
#include <string_view>
#include <utility>

namespace Kvasir::Net {

// ---------------------------------------------------------------------------
// Multicast DNS responder (RFC 6762) - the thing that makes `device.local`
// work with no DNS server anywhere.
//
// It is DNS on a multicast group: a querier asks the group, and whichever host
// owns the name answers. That is the whole idea, and it is why this file is
// mostly reuse - the wire format is DNS, so DnsMessage.hpp already has the
// name codec and the compression-pointer defences that are the dangerous part.
//
// What this implements:
//
//   * answering A and AAAA queries for our own `<hostname>.local`, the AAAA
//     RRSet with every IPv6 address valid on the interface, the link-local
//     one among them (sections 6.2 and 10.2), and the other address family
//     in the Additional Section (section 6.2)
//   * negative answers (section 6.1): a type the name has no record of - an
//     AAAA question before there is an IPv6 address, a TXT question - is
//     answered with an NSEC record in the restricted form of section 6.1,
//     and an answer that carries one address family only has that NSEC in
//     its Additional Section (section 6.2)
//   * known-answer suppression (section 7.1): an answer the query already
//     holds with at least half its TTL is not given again
//   * announcing at startup, so caches learn the name without being asked;
//     again on an address change (section 8.4), and once more when another
//     host's copy of a record of ours has less than half its TTL (section 6.6)
//   * the unicast-response bit (RFC 6762 section 5.4), because a querier that
//     asks for a unicast reply gets one
//   * probing (section 8) - the name is asked for before it is used, and
//     another one taken when somebody has it - and conflict detection: a
//     record of ours with other data, in any section of a response
//   * the source check of section 11: a response, and a query sent to us
//     directly, is taken only from the local link
//   * a query sent to us directly is answered by unicast (section 5.5), a
//     response from a port other than 5353 is ignored, a unicast one taken
//     only within two seconds of a probe, and the answer to a probe waits
//     250 ms at most where others wait the second (section 6)
//   * a legacy querier's answer repeats its ID and its question (section 6.7)
//   * both ".local." zones of section 20, the IPv4 one on 224.0.0.251 and the
//     IPv6 one on ff02::fb: both groups joined, the probes, announcements and
//     goodbyes sent to each zone the host has an address for (the IPv6 one
//     from the link-local address), an answer to the zone its query came in,
//     the second between two multicasts kept in each zone; with the link-local
//     address alone the IPv6 zone serves the name, and a zone that opens later
//     has it asked for again (section 8)
//
// What it does not implement, deliberately:
//
//   * DNS-SD service enumeration (`_http._tcp.local` PTR/SRV/TXT). That is a
//     separate layer and belongs with whatever service is being advertised.
//   * The truncated query's known answers that follow it (section 7.2), IP TTL
//     and hop limit 255 (section 11): Mdns.md, "Known limitations".
//
// The responder keeps its socket and its name across link loss; the link
// coming back is a "Link Change" (section 8), and linkChanged() - which
// HostServices::reset() calls - asks for the name again before it is used.
// stop() exists for the case where the name really is being withdrawn (a
// rename, a shutdown): it sends the goodbye RFC 6762 section 10.1 asks for -
// the records with TTL 0 - so caches on the link forget us now instead of in
// two minutes.
// ---------------------------------------------------------------------------

namespace mdns {

    inline constexpr std::uint16_t port = 5353;

    // 224.0.0.251 and ff02::fb. Parsed once, at compile time - re-parsing the
    // text per announcement was runtime work for a constant.
    inline constexpr Ipv4Address group4{"224.0.0.251"};
    inline constexpr Ipv6Address group6{"ff02::fb"};

    inline constexpr std::uint16_t typeA    = 1;
    inline constexpr std::uint16_t typeAaaa = 28;
    // RFC 4034 section 4: the record that says which types a name has - and so which it has not (section 6.1).
    inline constexpr std::uint16_t typeNsec = 47;
    inline constexpr std::uint16_t classIn  = 1;

    // Section 6: a record's class matches the question's "unless the qclass is "ANY" (255)".
    inline constexpr std::uint16_t classAny = 255;

    // Top bit of the class field. In a question it asks for a unicast reply;
    // in an answer it tells caches to flush what they had for this name.
    inline constexpr std::uint16_t unicastResponse = 0x8000;
    inline constexpr std::uint16_t cacheFlush      = 0x8000;

    // The flags word, RFC 1035 section 4.1.1: OPCODE is its bits 11-14, RD bit 8. An answer is a response with AA
    // set (section 18.4: "In response messages for Multicast domains, the Authoritative Answer bit MUST be set").
    inline constexpr std::uint16_t opcodeMask       = 0x7800;
    inline constexpr std::uint16_t recursionDesired = 0x0100;
    inline constexpr std::uint16_t answerFlags      = 0x8400;

    // Section 6: a responder "MUST NOT (except in the one special case of answering probe queries) multicast a
    // record on a given interface until at least one second has elapsed since the last time that record was
    // multicast"; answering a probe by multicast, it "is only required to delay its transmission as necessary to
    // ensure an interval of at least 250 ms".
    inline constexpr std::chrono::milliseconds multicastSpacing{1000};
    inline constexpr std::chrono::milliseconds probeAnswerSpacing{250};

    // Section 6: a querier "MUST only accept unicast responses if they answer a recently sent query (e.g., sent
    // within the last two seconds) that explicitly requested unicast responses".
    inline constexpr std::chrono::milliseconds unicastWindow{2000};

    // RFC 6762 section 10: host records use 120 seconds.
    inline constexpr Seconds32 hostTtl{120};
    // Sections 6.6 and 7.1 judge another host's copy of a record of ours by "half the true TTL".
    inline constexpr Seconds32 halfHostTtl = hostTtl / 2;

    // Section 6.7: what a legacy (one-shot, port other than 5353) querier is
    // answered with at most.
    inline constexpr Seconds32 legacyTtl{10};

    // RFC 6762 section 8.3: startup announcements go out "one second apart"
    // (a responder MAY send up to eight, with at least one second between).
    inline constexpr std::chrono::milliseconds announceInterval{1000};

    // Section 8.4 has a changed address announced and names no time for it: how often a responder looks whether one
    // has changed. Less than the 250 ms between two probes, and seldom enough that a pass with nothing to do is not
    // the one that pays for the walk over the addresses.
    inline constexpr std::chrono::milliseconds addressLook{100};

    // A probe or an announcement the link refused is offered to it again after this: soon enough for the place that
    // HostContext::asked() keeps, and not on every pass while a link takes nothing.
    inline constexpr std::chrono::milliseconds refusedRetry{1};

    // Probing, RFC 6762 section 8.1: query type "ANY" for the name; "250 ms after the first query, the host
    // should send a second; then, 250 ms after that, a third", the first after "a short random delay time,
    // uniformly distributed in the range 0-250 ms".
    inline constexpr std::uint16_t             typeAny = 255;
    inline constexpr std::chrono::milliseconds probeInterval{250};
    inline constexpr std::uint8_t              probes = 3;
    // Section 8.2: the loser of a tie "defers to the winning host by waiting one second, and then begins probing
    // for this record again".
    inline constexpr std::chrono::milliseconds tieWait{1000};
    // Section 8.1: "If fifteen conflicts occur within any ten-second period, then the host MUST wait at least
    // five seconds before each successive additional probe attempt."
    inline constexpr std::uint8_t              conflictBurst = 15;
    inline constexpr std::chrono::milliseconds conflictWindow{10'000};
    inline constexpr std::chrono::milliseconds conflictWait{5'000};

    [[nodiscard]] inline bool toTheGroup(IpAddr const& to) {
        return to == IpAddr{group4} || to == IpAddr{group6};
    }

    // Section 11: an IPv4 source is on a local subnet "if, for (one of) the address(es) configured on the interface
    // receiving the packet, (I & M) == (P & M)" - with no address configured, none is. An IPv6 one "if, for any of
    // the on-link IPv6 prefixes on the interface ..., the first 'n' bits of the IPv6 source address match the first
    // 'n' bits of the prefix address": Ipv6Layer::onLink, the link-local prefix among them.
    template<typename Stack>
    [[nodiscard]] bool onOurSubnet(Stack const&  stack,
                                   IpAddr const& source) {
        if(source.isV4()) {
            return stack.host.hasIp() && stack.ipv4.sameSubnet(stack.host.ip, source.v4());
        }
        return stack.ipv6.onLink(source.v6());
    }

    // Same section, "The test for whether a response originated on the local link": sent to 224.0.0.251 or
    // ff02::fb, it is "necessarily deemed to have originated on the local link, regardless of source IP address";
    // sent to an address of ours, it did when its source is on our subnet. The querier's test; the responder has its
    // own copy (MdnsResponder::fromTheLink), kept as it was so that a firmware without the querier builds the same.
    template<typename Stack>
    [[nodiscard]] bool fromTheLink(Stack const&       stack,
                                   UdpEndpoint const& from,
                                   IpAddr const&      to) {
        return toTheGroup(to) || onOurSubnet(stack, from.ip);
    }

}   // namespace mdns

template<typename Stack, ClockLike Clock, NetTraitsLike Traits = DefaultNetTraits>
struct MdnsResponder {
    using time_point = typename Clock::time_point;

    explicit MdnsResponder(Stack& stack) : stack_{stack} {}

    // `hostname` is the label without the domain: "node" becomes "node.local".
    bool start(std::string_view hostname) {
        if(started_) { return true; }
        auto const now = Clock::now();

        hostLength_ = static_cast<std::uint8_t>(std::min(hostname.size(), host_.size()));
        std::copy_n(hostname.begin(), hostLength_, host_.begin());
        number_ = 1;
        if(!buildName()) { return false; }

        port_ = stack_.openUdp(mdns::port, PortClass::service);
        if(!port_) { return false; }
        // RFC 6762 section 5: queries arrive on 224.0.0.251 and on "the mDNS IPv6 link-local multicast address
        // FF02::FB" - section 20's two zones. Without the joins the IP layer drops what comes to them, and a
        // snooping switch forwards neither to this port (RFC 4541 section 3: of the link-scope IPv6 groups only
        // ff02::1 is flooded). A join before the link-local address is reported once there is one (Slaac, RFC
        // 3590 section 4).
        (void)stack_.joinMulticast(mdns::group4);
        (void)stack_.joinMulticast(mdns::group6);

        started_ = true;
        zones_   = zones();
        startOver(now);
        return true;
    }

    [[nodiscard]] bool started() const { return started_; }

    // Section 8: "Whenever a Multicast DNS responder starts up, wakes up from sleep, receives an indication of a
    // network interface "Link Change" event, or has any other reason to believe that its network connectivity may
    // have changed in some relevant way, it MUST perform the two startup steps below: Probing (Section 8.1) and
    // Announcing (Section 8.3)." The name in use is asked for again - another is taken only if somebody on the
    // link has it. HostServices::reset() calls this, on the first pass after a link loss (Node runs the services
    // while the link is up). Safe to call when not started.
    void linkChanged() {
        if(!started_) { return; }
        startOver(Clock::now());
    }

    // Withdraw the name: goodbye records (TTL 0, section 10.1), then release
    // the port. Safe to call when not started.
    void stop() {
        if(!started_) { return; }
        // Section 10.1: a goodbye - the records with a TTL of zero - for a name that was ours. One still being
        // asked for was never announced, and has nothing to take back. Every address record, and no NSEC: a
        // negative answer with a TTL of zero would only say that a type might exist after all.
        if(phase_ == Phase::established) {
            auto records       = plan(true, true, false);
            records.additional = 0;
            multicast(static_cast<std::uint8_t>(zones() & ~asking_), records, Kind::goodbye);
        }
        // RFC 2236 section 3 and RFC 2710 section 4: the Leave Group and the Done, so a router stops forwarding
        // the groups to us - and the next start() joins them anew, not a second time.
        (void)stack_.leaveMulticast(mdns::group4);
        (void)stack_.leaveMulticast(mdns::group6);
        port_.reset();
        started_           = false;
        phase_             = Phase::stopped;
        announcementsLeft_ = 0;
        conflict_          = false;
    }

    // The name is ours: probing has ended without an objection (or the traits leave probing out).
    [[nodiscard]] bool established() const { return phase_ == Phase::established; }

    [[nodiscard]] bool conflictDetected() const { return conflict_; }

    // A conflict latches until the application clears it: it is a fact
    // about the link, not about one packet, and the application decides
    // what to do (rename, log, stop).
    void clearConflict() { conflict_ = false; }

    [[nodiscard]] DnsName const& name() const { return name_; }

    // Tick, not now: see Tick.hpp.
    void service(Tick<Clock> const& tick) {
        auto const now = tick.now;
        if(!started_) { return; }

        // Section 20: a zone the host has an address for is one more "connection to the logical "IPv4 Ethernet
        // segment"" or IPv6 one - a lease after the link-local address, the link-local address back after its
        // test. The name was not asked for in it: section 8's "any other reason to believe that its network
        // connectivity may have changed in some relevant way" - probing and announcing there. A zone that closes
        // takes nothing with it but its sends.
        if(auto const usable = zones(); usable != zones_) {
            auto const opened = static_cast<std::uint8_t>(usable & ~zones_);
            zones_            = usable;
            asking_ &= usable;
            if(opened != 0) { open(opened, now); }
        }
        drain(now);

        if((phase_ == Phase::probing || asking_ != 0) && now >= nextProbe_) {
            if(probesSent_ < mdns::probes) {
                // Section 8.1: the host "MUST send a Multicast DNS query asking for those resource records" - to
                // each zone it has an address for, or to those it asks in. Without one nothing leaves: an IPv4
                // probe would go from 0.0.0.0, which RFC 1122 section 3.2.1.3 (a) keeps for a host learning its
                // address, an IPv6 one from :: (RFC 4291 section 2.5.2: "must not be used as the source address").
                // A probe that did not leave asked nobody, so the probing waits for an address instead of claiming
                // the name unasked.
                // Nor did one the link refused: it stays due in the zones that did not take it, and the interval to
                // the next begins when every zone has.
                if(auto const to = asking(); to != 0) {
                    auto const due  = static_cast<std::uint8_t>(to & ~probeTaken_);
                    auto const left = multicast(due, addressRecords(), Kind::probe);
                    if(left != 0) { probedAt_ = now; }
                    probeTaken_ |= left;
                    nextProbe_ = now + mdns::refusedRetry;
                    if(stack_.host.asked(left == due)) {
                        probeTaken_ = 0;
                        ++probesSent_;
                        nextProbe_ = now + mdns::probeInterval;
                    }
                }
            } else if(phase_ == Phase::probing) {
                // Section 8.1: "If, by 250 ms after the third probe, no conflicting Multicast DNS responses
                // have been received, the host may move to the next step, announcing."
                establish(now);
            } else {
                // The same in the zones that opened: the name is ours there too, and announced (section 8.3).
                asking_ = 0;
                announceAddresses(now);
            }
        }

        // Section 8.4: "if any of a host's IP addresses change, it MUST re-announce those address records" - the
        // Announcing step of section 8.3; "The host does not need to repeat the Probing step". Nobody reports a
        // change - a lease, SLAAC, DHCPv6, a driver and the application each write the addresses themselves -, so
        // it is looked for, every mdns::addressLook. While the name is asked for, in every zone or in one that
        // opened, its announcement is still to come and carries what is there by then.
        if(phase_ == Phase::established && asking_ == 0 && now >= nextLook_) {
            nextLook_ = now + mdns::addressLook;
            if(!(addressPrint() == addressPrint_)) { announceAddresses(now); }
        }

        // Section 8.3: the announcement, twice, a second apart - the first may be lost. It multicasts the records
        // as an answer does, so section 6's second between two multicasts of a record holds for it too, both ways
        // - in each zone the name is ours in, and the announcement goes to all of them at once. One the link
        // refused stays due in the zones that did not take it.
        if(auto const to = static_cast<std::uint8_t>(zones_ & ~asking_ & ~announceTaken_);
           phase_ == Phase::established && announcementsLeft_ > 0 && now >= nextAnnounce_
           && spacedOut(now, mdns::multicastSpacing, to))
        {
            auto const left = multicast(to, plan(true, true, false), Kind::announcement);
            stamp(now, left);
            announceTaken_ |= left;
            nextAnnounce_ = now + mdns::refusedRetry;
            if(stack_.host.asked(left == to)) {
                announceTaken_ = 0;
                --announcementsLeft_;
                nextAnnounce_ = now + mdns::announceInterval;
            }
        }
    }

private:
    Stack&           stack_;
    UdpSocket<Stack> port_{};
    DnsName          name_{};
    time_point       nextAnnounce_{};
    time_point       nextLook_{};   // whether an address has changed (mdns::addressLook)
    std::uint8_t     announcementsLeft_{0};
    bool             started_{false};
    bool             conflict_{false};
    // Asking for the name (probing), or using it. `stopped` also before start().
    enum class Phase : std::uint8_t { stopped, probing, established };
    Phase        phase_{Phase::stopped};
    std::uint8_t probesSent_{0};
    // The zones that took the probe that is due, and the announcement that is: the others are still owed it.
    std::uint8_t probeTaken_{0};
    std::uint8_t announceTaken_{0};
    // The zones of section 20 the host had an address for at the last pass (zoneV4, zoneV6), and those of them
    // that opened while the name was ours in another: it is asked for there (probesSent_, nextProbe_), and used in
    // the others meanwhile.
    std::uint8_t zones_{0};
    std::uint8_t asking_{0};
    time_point   nextProbe_{};
    // When a probe of this round of probing last left, in any zone.
    Instant<Clock> probedAt_{};
    // The name as it was asked for, without ".local", and which name of the series this is: 1 is that name, n
    // is "<name>-<n>".
    std::array<char, 63> host_{};
    std::uint8_t         hostLength_{0};
    std::uint16_t        number_{1};

    // What our address records said when they were last announced, folded (section 8.4: a change is announced): the
    // IPv4 address, and every IPv6 one of the AAAA RRSet XORed into one - an address that comes or goes changes it.
    // Twenty octets.
    struct AddressPrint {
        Ipv4Address                  v4{};
        std::array<std::uint32_t, 4> v6{};

        friend bool operator==(AddressPrint const&,
                               AddressPrint const&) = default;
    };

    // The conflicts of the ten seconds that began at `conflictsSince_`.
    std::uint8_t conflicts_{0};
    // Between the two: in the octets before the time point that follows, the print grows the responder by 16
    // octets, not 24 (x86-64).
    AddressPrint   addressPrint_{};
    Instant<Clock> conflictsSince_{};
    // When our records were last multicast - an answer or an announcement - in each zone (zoneV4's, zoneV6's):
    // section 6's second is "on that particular interface", and the zones are two (section 20). Not set: never yet.
    std::array<Instant<Clock>, 2> lastMulticast_{};

    // The AAAA RRSet has a record for each of at most this many addresses: the link-local one, SLAAC's table and
    // DHCPv6's (v6At). A bit each in a word.
    static constexpr std::size_t maxV6 = Traits::slaacAddresses + 2;
    static_assert(maxV6 < 32,
                  "MdnsResponder: an IPv6 address is a bit of a 32-bit word");

    void drain(time_point now) {
        // Read in the packet it came in: no copy, and no buffer of a guessed size on the stack.
        while(auto const rx = port_.receive()) {
            onMessage(rx->from,
                      rx->to,
                      std::span<std::byte const>{rx->data.data(), rx->data.size()},
                      now);
        }
    }

    void onMessage(UdpEndpoint                from,
                   IpAddr                     to,
                   std::span<std::byte const> msg,
                   time_point                 now) {
        // Section 11: a querier "MUST only accept responses to that query that originate from the local link, and
        // silently discard any other response packets"; and section 5.5 has a responder "check that the source
        // address in the query packet matches the local subnet ... and silently ignore the packet if not". One
        // answer sent to our address from anywhere took our name, and one probe a second held it back for ever.
        if(!fromTheLink(from, to)) {
            ++stack_.host.stats.mdnsOffLinkIgnored;
            return;
        }
        if(msg.size() < dns::headerSize) { return; }
        std::uint16_t const flags = loadBigEndian<std::uint16_t>(msg, dns::flagsOffset);
        std::uint16_t const qd    = loadBigEndian<std::uint16_t>(msg, dns::qdCountOffset);
        std::uint16_t const an    = loadBigEndian<std::uint16_t>(msg, dns::anCountOffset);
        // Section 18.3: "Multicast DNS messages received with an OPCODE other than zero MUST be silently ignored";
        // section 18.11: "Multicast DNS messages received with non-zero Response Codes MUST be silently ignored."
        if((flags & (mdns::opcodeMask | dns::rcodeMask)) != 0) { return; }

        DnsReader r{msg, dns::headerSize};

        if((flags & dns::flagResponse) != 0) {
            // A response. What matters in it is somebody else answering for the name we ask for, or use - from
            // port 5353 only. Section 6: "Multicast DNS implementations MUST silently ignore any Multicast DNS
            // responses they receive where the source UDP port is not 5353."
            if(from.port != mdns::port) { return; }
            // Section 6: a querier "MUST only accept unicast responses if they answer a recently sent query (e.g.,
            // sent within the last two seconds) that explicitly requested unicast responses. A Multicast DNS
            // querier MUST silently ignore all other unicast responses." Our only queries are the probes, all of
            // them asking for unicast answers. Taken at any time, a host of our subnet claimed our name where no
            // other host heard it.
            if(!toTheGroup(to) && !probedWithin(mdns::unicastWindow, now)) { return; }
            // Section 6: "Any questions in the Question Section of a received Multicast DNS response MUST be
            // silently ignored" - stepped over, not read as the records they stand in front of.
            for(std::uint16_t i = 0; i < qd; ++i) {
                if(!r.question()) { return; }
            }
            // Section 9: a conflicting record "in any of the Resource Record Sections" - the authority and the
            // additional records as well as the answers.
            std::uint32_t const records = std::uint32_t{an}
                                        + loadBigEndian<std::uint16_t>(msg, dns::nsCountOffset)
                                        + loadBigEndian<std::uint16_t>(msg, dns::arCountOffset);
            // Our own multicast echoed back - by "some Ethernet switches and some 802.11 base stations" (section
            // 8.2) - never gets here: the IP layer drops a datagram from an address of ours
            // (Ipv4Layer::plausibleSource, Ipv6Layer's too). What comes from 0.0.0.0 is another host's.
            for(std::uint32_t i = 0; i < records; ++i) {
                auto const answer = r.record();
                if(!answer) { return; }
                if(!(answer->owner == name_)) { continue; }
                if(askingIn(to)) {
                    // Section 8.1: "any answer containing a record with that name, of any type, MUST be
                    // considered a conflicting response" - from the first probe on: "Apparently conflicting
                    // Multicast DNS responses received *before* the first probe packet is sent MUST be silently
                    // ignored".
                    if(probedAt_.set()) {
                        loseTheName(now);
                        return;
                    }
                    continue;
                }
                // Section 9: "a record with the same name, rrtype and rrclass, but inconsistent rdata ...
                // resource records with identical rdata are never considered inconsistent, even if they
                // originate from different hosts." Then the responder "MUST immediately reset its conflicted
                // unique record to probing state" - and the probing says who keeps the name.
                auto const kin = match(*answer, msg);
                if(kin == Match::conflicting) {
                    conflict_ = true;
                    ++stack_.host.stats.mdnsConflicts;
                    if constexpr(Traits::mdnsProbe) { beginProbing(now + firstDelay(now)); }
                    return;
                }
                // Section 6.6: our record from another host - a proxy - with "less than half the true TTL from A's
                // point of view": "A MUST mark its record to be announced via multicast", since "Queriers
                // receiving the record from B would use the TTL given by B". A goodbye (TTL 0) among them.
                if(kin == Match::ours && answer->ttl < mdns::halfHostTtl) { announce(now, 1); }
            }
            return;
        }

        // A name that is being asked for is not answered for; and another host's probe for the same name is a
        // tie, which its Authority Section breaks (section 8.2).
        if(askingIn(to)) {
            if(probedAt_.set()) { breakTie(msg, r, qd, an, now); }
            return;
        }

        // A query. Answer only for the name we own - RFC 6762 section 6 is
        // explicit that a responder must stay silent otherwise, or every
        // device on the link answers every query. A type the name has no
        // record of is answered with the NSEC record that says so (section
        // 6.1), once the name was claimed by probing.
        //
        // RFC 6762 section 6.7: a query from a source port other than 5353
        // is a LEGACY query - a stock resolver that has no idea it is talking
        // to mDNS. Its answer goes unicast, echoes the query's ID and its
        // question, carries a TTL of at most 10 and NO cache-flush bit. Every
        // one of those was once wrong (id 0, no question, cache-flush, TTL
        // 120), so a real resolver dropped the answer on the ID alone; the
        // host-side probe passed because it did not check the ID either.
        bool const legacy = from.port != mdns::port;
        // Section 5.5: "When a Multicast DNS responder receives a query via direct unicast, it SHOULD respond as it
        // would for "QU" questions" - by unicast, to a querier the check above found on our subnet. Section 6
        // names it beside the unicast-response bit and the legacy query as the three cases a response goes unicast.
        bool const direct = sentToUs(to);
        // Section 11: a unicast answer to a querier off our subnet "will probably be ignored", so it "SHOULD elect
        // to respond by multicast anyway". Not a legacy querier: it hears nothing but the unicast answer.
        bool const nearby = onOurSubnet(from.ip);

        // Every question in the message, folded into one answer: a querier
        // that packs A and AAAA into one message used to get one record.
        bool const haveA    = stack_.host.hasIp();
        bool const haveAaaa = v6Count() != 0;
        bool       wantA    = false;
        bool       wantAaaa = false;
        // Section 6.1: a question "for a type for which that name has no records" - answered with the NSEC record
        // that says so (plan()).
        bool negative = false;
        bool unicast  = legacy || direct;
        for(std::uint16_t i = 0; i < qd; ++i) {
            auto const asked = r.question();
            if(!asked) { return; }
            // Section 6: the class matches "unless the qclass is "ANY" (255)", and section 6.5 answers that with
            // every record that matches.
            auto const klass = static_cast<std::uint16_t>(asked->klass & ~mdns::unicastResponse);
            if(klass != mdns::classIn && klass != mdns::classAny) { continue; }
            if(!(asked->name == name_)) { continue; }
            // QTYPE 255 is ANY, which a querier uses to ask for everything.
            bool const any  = asked->type == mdns::typeAny;
            bool const a    = asked->type == mdns::typeA;
            bool const aaaa = asked->type == mdns::typeAaaa;
            // Without probing the name was never claimed for all types, and another type is not ours to deny.
            if(!Traits::mdnsProbe && !(any || a || aaaa)) { continue; }
            unicast  = unicast || ((asked->klass & mdns::unicastResponse) != 0 && nearby);
            wantA    = wantA || a || any;
            wantAaaa = wantAaaa || aaaa || any;
            negative = negative || !(any || a || aaaa) || (a && !haveA) || (aaaa && !haveAaaa);
        }
        if(!wantA && !wantAaaa && !negative) { return; }
        // Where the Question Section ends: a legacy querier's answer repeats it.
        std::size_t const questionsEnd = r.pos;

        // Section 7.1: "A Multicast DNS responder MUST NOT answer a Multicast DNS query if the answer it would give
        // is already included in the Answer Section with an RR TTL at least half the correct value." A record of
        // ours the querier holds with less, or with other data, is answered. The AAAA records are one RRSet, and a
        // response with some of them "MUST send the entire RRSet" (section 10.2): held back only when every one is
        // known. The known answers that follow a truncated query (section 7.2) are not waited for.
        bool          knownA    = false;
        std::uint32_t knownAaaa = 0;
        for(std::uint16_t i = 0; i < an; ++i) {
            auto const known = r.record();
            if(!known) { return; }
            if(!(known->owner == name_) || known->ttl < mdns::halfHostTtl
               || match(*known, msg) != Match::ours)
            {
                continue;
            }
            knownA = knownA || known->type == mdns::typeA;
            if(known->type == mdns::typeAaaa) {
                knownAaaa |= ownV6(msg.subspan(known->rdataPos, known->rdlength));
            }
        }
        bool const knownAllAaaa
          = knownAaaa != 0 && knownAaaa == (std::uint32_t{1} << v6Count()) - 1;
        Records const records = plan(
          wantA && !knownA,
          wantAaaa && !knownAllAaaa,
          negative,
          static_cast<std::uint8_t>((knownA ? recordA : 0) | (knownAllAaaa ? recordAaaa : 0)));
        if(records.answer == 0) { return; }

        // RFC 6762 section 6: a multicast answer for a given record at most
        // once per second, however many queriers ask. A unicast answer goes
        // to one host and is not a multiplier, so it is not held back. The
        // answer to a probe waits 250 ms at most: the rule holds "except in
        // the one special case of answering probe queries", which "is a high
        // priority and needs to be done without delay" - and a probe from off
        // our subnet, whose QU question section 11 answers by multicast, would
        // otherwise go unanswered for a second after any other answer, its
        // prober taking the name. Within the 250 ms it is not answered: the
        // prober asks again 250 ms later (section 8.1). A probe is the query
        // with a proposed record in its Authority Section (section 6).
        //
        // The multicast answer goes to the zone the query came in (section 20: the querier is "on the logical
        // "IPv6 Ethernet segment"", or the IPv4 one), and the second is counted in that zone.
        bool const         probe = loadBigEndian<std::uint16_t>(msg, dns::nsCountOffset) != 0;
        std::uint8_t const zone  = zoneOf(to);
        if(!unicast) {
            if(!spacedOut(now, probe ? mdns::probeAnswerSpacing : mdns::multicastSpacing, zone)) {
                ++stack_.host.stats.mdnsAnswersLimited;
                return;
            }
            stamp(now, zone);
        }
        sendAnswer(unicast ? from : groupOf(zone),
                   records,
                   legacy ? msg.first(questionsEnd) : std::span<std::byte const>{});
    }

    // ---- the zones (RFC 6762 section 20) -------------------------------------------------------------------

    // "Each physical link may have *two* unrelated ".local." zones, one for IPv4 and one for IPv6": a bit each.
    static constexpr std::uint8_t zoneV4 = 1;
    static constexpr std::uint8_t zoneV6 = 2;

    // The zones the host can send in: IPv4 with an address of ours, IPv6 with the link-local one - the source of
    // everything to ff02::fb (Host::sourceFor; RFC 6724 rule 2, the scope of the destination).
    [[nodiscard]] [[NET_HOT]] std::uint8_t zones() const {
        return static_cast<std::uint8_t>((stack_.host.hasIp() ? zoneV4 : 0)
                                         | (stack_.host.hasV6() ? zoneV6 : 0));
    }

    [[nodiscard]] static std::uint8_t zoneOf(IpAddr const& address) {
        return address.isV4() ? zoneV4 : zoneV6;
    }

    [[nodiscard]] static UdpEndpoint groupOf(std::uint8_t zone) {
        return zone == zoneV4 ? UdpEndpoint{IpAddr{mdns::group4}, mdns::port}
                              : UdpEndpoint{IpAddr{mdns::group6}, mdns::port};
    }

    // Have our records not been multicast within `spacing` before `now`, in any of `zones`?
    [[nodiscard]] bool spacedOut(time_point                now,
                                 std::chrono::milliseconds spacing,
                                 std::uint8_t              zones) const {
        for(std::size_t i = 0; i < lastMulticast_.size(); ++i) {
            auto const& last = lastMulticast_[i];
            if((zones >> i & 1U) != 0 && last.set() && now - last.at() < spacing) { return false; }
        }
        return true;
    }

    // They were multicast now, in `zones`.
    void stamp(time_point   now,
               std::uint8_t zones) {
        for(std::size_t i = 0; i < lastMulticast_.size(); ++i) {
            if((zones >> i & 1U) != 0) { lastMulticast_[i] = now; }
        }
    }

    // ---- probing (RFC 6762 section 8) ----------------------------------------------------------------------

    // The startup steps of section 8: probing, then announcing - or, with probing left out, announcing at once.
    void startOver(time_point now) {
        if constexpr(Traits::mdnsProbe) {
            // Section 8: the name is asked for before it is used.
            beginProbing(now + firstDelay(now));
        } else {
            establish(now);
        }
    }

    void beginProbing(time_point at) {
        phase_             = Phase::probing;
        asking_            = 0;
        announcementsLeft_ = 0;
        askAt(at);
    }

    // A round of probing: three probes, the first at `at`.
    void askAt(time_point at) {
        probesSent_ = 0;
        probeTaken_ = 0;
        probedAt_.clear();
        nextProbe_ = at;
    }

    // Zones that opened: while the name is ours, it is asked for in them alone - the others keep it, and answer
    // (section 20: the zones are "unrelated"). While it is asked for, the probing starts again, so that each zone
    // hears all three probes; without probing, it is announced.
    void open(std::uint8_t opened,
              time_point   now) {
        if(phase_ == Phase::established && Traits::mdnsProbe) {
            asking_ = static_cast<std::uint8_t>(asking_ | opened);
            askAt(now + firstDelay(now));
        } else {
            startOver(now);
        }
    }

    // The zones the probes go to: every one while the name is asked for, those that opened while it is ours.
    [[nodiscard]] std::uint8_t asking() const {
        return phase_ == Phase::probing ? zones_ : asking_;
    }

    // Is the name being asked for in the zone of `to` - not answered for, and a tie there broken?
    [[nodiscard]] bool askingIn(IpAddr const& to) const {
        return phase_ == Phase::probing || (asking_ & zoneOf(to)) != 0;
    }

    void establish(time_point now) {
        phase_ = Phase::established;
        announceAddresses(now);
    }

    // Every address record there is now, twice, since the first may be lost - and the addresses a later look
    // compares with. Rare, and out of line: inlined into its three callers it grew the pass by 144 octets
    // (Cortex-M33, -Os).
    [[NET_COLD]] void announceAddresses(time_point now) {
        addressPrint_ = addressPrint();
        nextLook_     = now + mdns::addressLook;
        announce(now, 2);
    }

    // The next pass announces, `times` times a second apart (section 8.3) - from now, as far as section 6's second
    // after the last multicast allows.
    void announce(time_point   now,
                  std::uint8_t times) {
        announcementsLeft_ = std::max(announcementsLeft_, times);
        announceTaken_     = 0;
        nextAnnounce_      = now;
    }

    // "A short random delay time, uniformly distributed in the range 0-250 ms", so that devices powered on
    // together do not probe together.
    [[nodiscard]] std::chrono::milliseconds firstDelay(time_point now) const {
        return std::chrono::milliseconds{
          static_cast<std::int64_t>(keyedDraw(stack_.host.secret, now, 0x6d44'4e53ULL) % 251U)};
    }

    // "<host>.local", or "<host>-<n>.local" from the second name on. A label has 63 octets at most: the host's
    // part gives way to the number.
    [[nodiscard]] bool buildName() {
        std::array<char, dns::maxName> text{};
        std::array<char, 6>            digits{};
        std::size_t                    digitCount = 0;
        for(std::uint16_t left = number_; number_ > 1 && left != 0; left /= 10) {
            digits[digitCount++] = static_cast<char>('0' + left % 10);
        }
        std::size_t const tail = digitCount == 0 ? 0 : digitCount + 1;
        std::size_t const head = std::min<std::size_t>(hostLength_, 63 - tail);
        std::size_t       n    = 0;
        for(std::size_t i = 0; i < head; ++i) { text[n++] = host_[i]; }
        if(digitCount != 0) { text[n++] = '-'; }
        while(digitCount != 0) { text[n++] = digits[--digitCount]; }
        for(char const c : std::string_view{".local"}) { text[n++] = c; }
        auto const encoded = DnsName::fromText(std::string_view{text.data(), n});
        if(!encoded) { return false; }
        name_ = *encoded;
        return true;
    }

    // Somebody has the name: "the probing host MUST defer to the existing host, and SHOULD choose new names". The
    // next one is asked for at once - or, after fifteen conflicts in ten seconds, five seconds later.
    void loseTheName(time_point now) {
        conflict_ = true;
        ++stack_.host.stats.mdnsConflicts;
        if(!conflictsSince_.set() || now - conflictsSince_.at() >= mdns::conflictWindow) {
            conflictsSince_ = now;
            conflicts_      = 0;
        }
        if(conflicts_ != 0xff) { ++conflicts_; }
        ++number_;
        (void)buildName();
        ++stack_.host.stats.mdnsRenames;
        beginProbing(now
                     + (conflicts_ >= mdns::conflictBurst ? mdns::conflictWait : firstDelay(now)));
    }

    // How a record with our name (the caller's check) stands to ours: one of ours - its type, class and data -,
    // one of our record sets with other data (section 9's conflict), or none of them - another class, another
    // type, a type we have no record of right now.
    enum class Match : std::uint8_t { other, ours, conflicting };

    [[nodiscard]] Match match(DnsRecord const&           record,
                              std::span<std::byte const> msg) const {
        if((record.klass & ~mdns::cacheFlush) != mdns::classIn) { return Match::other; }
        auto const data = msg.subspan(record.rdataPos, record.rdlength);
        bool       same = false;
        if(record.type == mdns::typeA && stack_.host.hasIp()) {
            same = std::ranges::equal(data, stack_.host.ip.octets);
        } else if(record.type == mdns::typeAaaa && v6Count() != 0) {
            same = ownV6(data) != 0;
        } else {
            return Match::other;
        }
        return same ? Match::ours : Match::conflicting;
    }

    // Every IPv6 address valid on the interface - the AAAA RRSet. Section 6.2: a response "MUST include all
    // addresses that are valid on the interface ... if an interface has both an IPv6 link-local and an IPv6
    // routable address, both should be included". The link-local one, each SLAAC address past its test - a
    // deprecated one is still valid (RFC 4862 section 5.5.4) - and the one DHCPv6 assigned, once tested, unless
    // SLAAC's table holds it too. A tentative address "is not considered assigned to an interface" (RFC 4862
    // section 5.4). The i-th of them, from 0; none past the last. Walked again for each: at most maxV6 of them,
    // and one function where a visitor would be one per caller.
    [[NET_WARM]] [[nodiscard]] Ipv6Address const* v6At(std::size_t i) const {
        auto const& host = stack_.host;
        auto const next = [&](Ipv6Address const& address) { return i-- == 0 ? &address : nullptr; };
        if(!host.v6LinkLocal.isUnspecified()) {
            if(auto const* address = next(host.v6LinkLocal)) { return address; }
        }
        for(auto const& entry : host.v6Addresses) {
            if(entry.inUse && !entry.tentative) {
                if(auto const* address = next(entry.address)) { return address; }
            }
        }
        if(host.v6HasDhcp && !host.v6DhcpTentative && !host.ownsV6(host.v6Dhcp)) {
            return next(host.v6Dhcp);
        }
        return nullptr;
    }

    [[nodiscard]] std::size_t v6Count() const {
        std::size_t count = 0;
        while(v6At(count) != nullptr) { ++count; }
        return count;
    }

    // Which of our IPv6 addresses `data` is: its bit (v6At's i); 0 for none.
    [[nodiscard]] std::uint32_t ownV6(std::span<std::byte const> data) const {
        std::uint32_t bits = 0;
        for(std::size_t i = 0; auto const* address = v6At(i); ++i) {
            if(std::ranges::equal(data, address->bytes)) { bits |= std::uint32_t{1} << i; }
        }
        return bits;
    }

    [[nodiscard]] AddressPrint addressPrint() const {
        AddressPrint print{stack_.host.ip, {}};
        for(std::size_t i = 0; auto const* address = v6At(i); ++i) {
            auto const words = std::bit_cast<std::array<std::uint32_t, 4>>(address->bytes);
            for(std::size_t word = 0; word < words.size(); ++word) {
                print.v6[word] ^= words[word];
            }
        }
        return print;
    }

    // One record as the tie-break compares it: class (without the cache-flush bit), type, the octets of its data.
    struct Proposed {
        std::uint16_t              klass{};
        std::uint16_t              type{};
        std::span<std::byte const> data{};
    };

    // Section 8.2: "first comparing the record class ..., then the record type, then raw comparison of the binary
    // content of the rdata ... interpreting the bytes as eight-bit UNSIGNED values", and of two that agree as far
    // as the shorter one goes, the longer is the later. Below zero: `a` is the earlier one.
    [[nodiscard]] static int order(Proposed const& a,
                                   Proposed const& b) {
        if(a.klass != b.klass) { return a.klass < b.klass ? -1 : 1; }
        if(a.type != b.type) { return a.type < b.type ? -1 : 1; }
        std::size_t const common = std::min(a.data.size(), b.data.size());
        for(std::size_t i = 0; i < common; ++i) {
            if(a.data[i] != b.data[i]) { return a.data[i] < b.data[i] ? -1 : 1; }
        }
        if(a.data.size() == b.data.size()) { return 0; }
        return a.data.size() < b.data.size() ? -1 : 1;
    }

    // Another host's query for the name we are asking for, while we ask. Its Authority Section says what it
    // would use; "the lexicographically later data wins. This means that if the host finds that its own data is
    // lexicographically later, it simply ignores the other host's probe. If the host finds that its own data is
    // lexicographically earlier, then it defers to the winning host by waiting one second, and then begins
    // probing for this record again." The same data on both sides is no conflict at all (section 8.2.1).
    void breakTie(std::span<std::byte const> msg,
                  DnsReader                  r,
                  std::uint16_t              questions,
                  std::uint16_t              answers,
                  time_point                 now) {
        bool aboutOurName = false;
        for(std::uint16_t i = 0; i < questions; ++i) {
            auto const asked = r.question();
            if(!asked) { return; }
            aboutOurName = aboutOurName || asked->name == name_;
        }
        if(!aboutOurName) { return; }
        for(std::uint16_t i = 0; i < answers; ++i) {
            if(!r.record()) { return; }
        }

        // Theirs, in the order the comparison takes them: sorted as they are found. Compared are as many as we
        // propose at most - the A record and the AAAA RRSet -, so the least of theirs are kept, and how many
        // there were; the last slot takes what falls off the end.
        std::array<Proposed, maxV6 + 2> theirs{};
        std::size_t                     theirCount = 0;
        auto const proposed = loadBigEndian<std::uint16_t>(msg, dns::nsCountOffset);
        for(std::uint16_t i = 0; i < proposed; ++i) {
            auto const record = r.record();
            if(!record) { return; }
            if(!(record->owner == name_)) { continue; }
            Proposed const one{static_cast<std::uint16_t>(record->klass & ~mdns::cacheFlush),
                               record->type,
                               msg.subspan(record->rdataPos, record->rdlength)};
            std::size_t    at = std::min(theirCount++, theirs.size() - 1);
            for(; at > 0 && order(one, theirs[at - 1]) < 0; --at) { theirs[at] = theirs[at - 1]; }
            theirs[at] = one;
        }
        if(theirCount == 0) { return; }   // a question, not a probe

        // Ours, in the same order - everything the probe proposes (section 8.2: "the Authority Section must
        // contain *all* the records"): the A record, then the AAAA records by their octets, each the least of
        // those above the one before (they are distinct addresses). Record by record; "if either list of records
        // runs out of records before any difference is found, then the list with records remaining is deemed to
        // have won the tiebreak" (section 8.2.1).
        int         result   = 0;
        std::size_t ourCount = 0;
        auto const  compare  = [&](std::uint16_t type, std::span<std::byte const> data) {
            if(result == 0 && ourCount < theirCount) {
                result = order(Proposed{mdns::classIn, type, data}, theirs[ourCount]);
            }
            ++ourCount;
        };
        if(stack_.host.hasIp()) { compare(mdns::typeA, stack_.host.ip.octets); }
        for(Ipv6Address const* previous = nullptr;;) {
            Ipv6Address const* least = nullptr;
            for(std::size_t i = 0; auto const* address = v6At(i); ++i) {
                if((previous == nullptr || previous->bytes < address->bytes)
                   && (least == nullptr || address->bytes < least->bytes))
                {
                    least = address;
                }
            }
            if(least == nullptr) { break; }
            compare(mdns::typeAaaa, least->bytes);
            previous = least;
        }
        if(result == 0 && ourCount != theirCount) { result = ourCount < theirCount ? -1 : 1; }
        if(result < 0) { askAt(now + mdns::tieWait); }
    }

    // Did a probe leave within `window` before `now`? The probes are the queries that ask for unicast answers
    // (section 8.1).
    [[nodiscard]] bool probedWithin(std::chrono::milliseconds window,
                                    time_point                now) const {
        return probedAt_.set() && now - probedAt_.at() < window;
    }

    [[nodiscard]] static bool toTheGroup(IpAddr const& to) {
        return to == IpAddr{mdns::group4} || to == IpAddr{mdns::group6};
    }

    // Section 11, "The test for whether a response originated on the local link": sent to 224.0.0.251 or ff02::fb,
    // it is "necessarily deemed to have originated on the local link, regardless of source IP address"; sent to an
    // address of ours, it did when its source is on our subnet.
    [[nodiscard]] bool fromTheLink(UdpEndpoint const& from,
                                   IpAddr const&      to) const {
        return toTheGroup(to) || onOurSubnet(from.ip);
    }

    // Same section: an IPv4 source is on a local subnet "if, for (one of) the address(es) configured on the
    // interface receiving the packet, (I & M) == (P & M)" - with no address configured, none is. An IPv6 one "if,
    // for any of the on-link IPv6 prefixes on the interface ..., the first 'n' bits of the IPv6 source address match
    // the first 'n' bits of the prefix address": Ipv6Layer::onLink, the link-local prefix among them.
    [[nodiscard]] bool onOurSubnet(IpAddr const& source) const {
        if(source.isV4()) {
            return stack_.host.hasIp() && stack_.ipv4.sameSubnet(stack_.host.ip, source.v4());
        }
        return stack_.ipv6.onLink(source.v6());
    }

    // Was the datagram sent to an address of ours, not to a group or a broadcast? Over IPv4 the address is
    // `host.ip`, while there is one (the IP layer takes nothing for 0.0.0.0: Ipv4Layer::isForUs); over IPv6 every
    // unicast destination the IP layer passed up is one of ours.
    [[nodiscard]] bool sentToUs(IpAddr const& to) const {
        if(to.isV4()) { return stack_.host.hasIp() && to.v4() == stack_.host.ip; }
        return !to.v6().isMulticast();
    }

    // ---- answers (RFC 6762 sections 6, 6.1, 6.2, 10) -----------------------------------------------------------

    // What a response carries, section by section: the A record, the AAAA RRSet (every address of v6At), the NSEC
    // record that says which of the two the name has (section 6.1) - a bit each, in the Answer Section (asked for)
    // or in the Additional Section (beside what was asked for, section 6.2).
    static constexpr std::uint8_t recordA    = 1;
    static constexpr std::uint8_t recordAaaa = 2;
    static constexpr std::uint8_t recordNsec = 4;

    struct Records {
        std::uint8_t answer{};
        std::uint8_t additional{};
    };

    // The response to questions for A (`wantA`), AAAA (`wantAaaa`), or a type the name has none of (`negative`:
    // any other type, or A or AAAA while that family has no address). Section 6.1: such a question is answered
    // "using a DNS NSEC record" - by a responder that "previously claimed unique ownership of that name using probe
    // queries for rrtype "ANY"", so with probing only. Section 6.2: an answer with an address record "SHOULD also
    // place any records of the other address type with the same name into the additional section", and where there
    // are none of them "the appropriate NSEC record SHOULD be placed into the additional section". What the querier
    // already holds (`known`, recordA and recordAaaa for every AAAA record; section 7.1) goes beside it neither. An
    // empty Answer Section is no response (section 6: a responder "MUST only respond when it has a positive,
    // non-null response to send, or it authoritatively knows that a particular record does not exist").
    [[nodiscard]] Records plan(bool         wantA,
                               bool         wantAaaa,
                               bool         negative,
                               std::uint8_t known = 0) const {
        auto const have = addressRecords().answer;
        // No address at all: nothing to say, not even that a type is missing (RFC 4034 section 4.1.2: "Blocks with
        // no types present MUST NOT be included").
        if(have == 0) { return {}; }
        Records records{
          static_cast<std::uint8_t>(((wantA ? recordA : 0) | (wantAaaa ? recordAaaa : 0)) & have)};
        if constexpr(Traits::mdnsProbe) {
            if(negative) { records.answer |= recordNsec; }
        }
        if((records.answer & (recordA | recordAaaa)) != 0) {
            records.additional = static_cast<std::uint8_t>(have & ~records.answer & ~known);
            if constexpr(Traits::mdnsProbe) {
                if(have != (recordA | recordAaaa)) {
                    records.additional |= recordNsec & ~records.answer;
                }
            }
        }
        return records;
    }

    // Our address records: the A record, the AAAA RRSet - what a probe proposes (section 8.2), as the records of
    // its one section.
    [[nodiscard]] Records addressRecords() const {
        return {static_cast<std::uint8_t>((stack_.host.hasIp() ? recordA : 0)
                                          | (v6At(0) != nullptr ? recordAaaa : 0))};
    }

    // What a message is: an answer (or an announcement), a goodbye (section 10.1: the records with TTL 0), or a
    // probe (section 8.1: our name as a question, the records in its Authority Section).
    enum class Kind : std::uint8_t { answer, announcement, goodbye, probe };

    // `records` for our name to `to` - the group of the zone the query came in, or a querier. `legacyQuery` is a
    // legacy querier's query (section 6.7) as far as its Question Section goes; empty for every other answer. Only
    // in a zone the host has an address for: over IPv4 from 0.0.0.0 never, as for the probe, nor over IPv6 from ::
    // - the source of a message to ff02::fb or to a link-local querier is the link-local address.
    void sendAnswer(UdpEndpoint const&         to,
                    Records const&             records,
                    std::span<std::byte const> legacyQuery = {}) {
        if((zones() & zoneOf(to.ip)) == 0) { return; }
        writeMessage(to, records, legacyQuery, Kind::answer);
    }

    // `records` to the group of every zone in `zones`, each its own copy of the same message.
    // The zones whose copy the link took.
    std::uint8_t multicast(std::uint8_t   zones,
                           Records const& records,
                           Kind           kind) {
        std::uint8_t left = 0;
        for(std::uint8_t zone = zoneV4; zone <= zoneV6; zone = static_cast<std::uint8_t>(zone << 1))
        {
            if((zones & zone) != 0 && writeMessage(groupOf(zone), records, {}, kind)) {
                left |= zone;
            }
        }
        return left;
    }

    // A compression pointer reaches 0x3fff (RFC 1035 section 4.1.4: "a two octet sequence" of which "the first two
    // bits are ones"); the owner name a later record points at sits behind the header and a received Question
    // Section, so behind no more than the largest message the pool holds.
    static_assert(std::max(Traits::ethMtu,
                           Traits::ipReassemblyBytes)
                    <= 0x3fff,
                  "MdnsResponder: a received message is longer than a compression pointer reaches");

    // The message itself, to `dst`: a response with `records`, or the probe that proposes them. Written in the
    // packet that is sent, not on the stack and copied: its size is known before. Section 18.14: "implementations
    // SHOULD use name compression wherever possible" - every owner after the first, and the NSEC's Next Domain
    // Name, is a pointer to the first; in a probe every owner points at the question's name.
    // True: the link took it.
    bool writeMessage(UdpEndpoint const&         dst,
                      Records const&             records,
                      std::span<std::byte const> legacyQuery,
                      Kind                       kind) {
        if(!port_ || records.answer == 0) { return false; }
        bool const probe = kind == Kind::probe;
        // Section 6.7: the answer to a legacy querier "MUST be a conventional unicast response as would be
        // generated by a conventional Unicast DNS server; for example, it MUST repeat the query ID and the question
        // given in the query message" - and such a server copies RD into its response (RFC 1035 section 4.1.1).
        // The Question Section goes in as it came: behind a header of the same size, at the same offset, so a
        // compression pointer in it still points where it did. Every other answer has none (section 6: "Multicast
        // DNS responses MUST NOT contain any questions in the Question Section").
        bool const legacy     = !legacyQuery.empty();
        auto const questions  = legacy ? legacyQuery.subspan(dns::headerSize) : legacyQuery;
        auto const queryField = [&](std::size_t offset) {
            return legacy ? loadBigEndian<std::uint16_t>(legacyQuery, offset) : std::uint16_t{0};
        };

        std::size_t const v6       = v6Count();
        auto const        countFor = [&](std::uint8_t section) {
            return static_cast<std::uint16_t>(
              (section & recordA) + ((section & recordAaaa) != 0 ? v6 : 0) + (section >> 2));
        };
        std::uint16_t const answers    = countFor(records.answer);
        std::uint16_t const additional = countFor(records.additional);
        auto const          all = static_cast<std::uint8_t>(records.answer | records.additional);
        // Our name, the first owner; every later one points at it.
        std::size_t const nameAt = dns::headerSize + questions.size();
        // RFC 4034 section 4.1.2: type N is bit N % 8 of octet N / 8 of block 0, the first bit the most significant
        // one, and "Trailing zero octets in the bitmap MUST be omitted" - A (1) is 0x40 in octet 0, AAAA (28) 0x08
        // in octet 3. Section 6.1: the Next Domain Name "contains the record's own name", "with name compression
        // ... exactly two bytes"; to a legacy querier, a conventional resolver, it goes uncompressed (RFC 4034
        // section 4.1.1: "A sender MUST NOT use DNS name compression on the Next Domain Name field").
        std::size_t const bitmapLength = v6 != 0 ? 4 : 1;
        std::size_t const nextName     = legacy ? name_.length : 2;
        std::size_t const nsecLength   = nextName + 2 + bitmapLength;
        std::size_t const recordCount  = std::size_t{answers} + additional;
        // The name once, in full: in the question of a probe (with its type and class), in the first record of a
        // response.
        std::size_t const size
          = nameAt + name_.length + (probe ? 4 + recordCount * 2 : (recordCount - 1) * 2)
          + recordCount * 10 + ((all & recordA) != 0 ? 4 : 0)
          + ((all & recordAaaa) != 0 ? 16 * v6 : 0) + ((all & recordNsec) != 0 ? nsecLength : 0);
        // These two are offered again until they leave; an answer without a place is lost, and counted as that.
        if((probe || kind == Kind::announcement) && !stack_.host.placeToAsk(size)) { return false; }
        auto pkt = port_.allocate(size);
        if(!pkt) {
            ++stack_.host.stats.packetPoolExhausted;
            return false;
        }
        FrameWriter writer{pkt.data()};
        // A probe: "a Multicast DNS query" (flags 0) with one question - the name, type ANY, "sent as "QU"
        // questions with the unicast-response bit set, to allow a defending host to respond immediately via
        // unicast" - and its records in the Authority Section (section 8.2).
        writer.advanceTo(dns::writeHeader(
          writer.remaining(),
          queryField(dns::idOffset),   // 0 for mDNS proper (section 18.1)
          probe ? std::uint16_t{0}
                : static_cast<std::uint16_t>(
                    mdns::answerFlags | (queryField(dns::flagsOffset) & mdns::recursionDesired)),
          probe ? std::uint16_t{1} : queryField(dns::qdCountOffset),
          probe ? std::uint16_t{0} : answers,
          additional));
        writer.write(questions);
        bool named = probe;
        if(probe) {
            storeBigEndian<std::uint16_t>(pkt.data(), dns::nsCountOffset, answers);
            writer.write(name_.wire());
            auto const question = writer.carve(4);
            if(writer.overflowed()) { return false; }
            storeBigEndian<std::uint16_t>(question, 0, mdns::typeAny);
            storeBigEndian<std::uint16_t>(question, 2, mdns::classIn | mdns::unicastResponse);
        }

        auto const pointer = [&] {
            storeBigEndian<std::uint16_t>(writer.carve(2),
                                          0,
                                          static_cast<std::uint16_t>(0xc000U | nameAt));
        };
        auto const putRecordHead = [&](std::uint16_t type, std::size_t dataLength) {
            if(named) {
                pointer();
            } else {
                writer.write(name_.wire());
                named = true;
            }
            auto const head = writer.carve(10);
            storeBigEndian<std::uint16_t>(head, 0, type);
            // Cache flush: this is the authoritative answer, drop anything
            // else remembered for the name. Not for a legacy querier, which
            // would read the bit as a class it does not know (section 6.7),
            // and whose TTL is capped at ten seconds for the same reason; nor
            // in a probe, a query (section 10.2: the bit is set "only ... in
            // records in the Resource Record Sections of Multicast DNS
            // responses"). The NSEC's TTL is the one the record "would have
            // had, had it existed" (section 6.1).
            storeBigEndian<std::uint16_t>(head,
                                          2,
                                          legacy || probe ? mdns::classIn
                                                          : (mdns::classIn | mdns::cacheFlush));
            Seconds32 const ttl = kind == Kind::goodbye ? Seconds32{0}
                                : legacy                ? mdns::legacyTtl
                                                        : mdns::hostTtl;
            storeBigEndian<std::uint32_t>(head, 4, ttl.count());
            storeBigEndian<std::uint16_t>(head, 8, static_cast<std::uint16_t>(dataLength));
        };

        for(std::uint8_t const section : {records.answer, records.additional}) {
            if((section & recordA) != 0) {
                putRecordHead(mdns::typeA, 4);
                writer.write(stack_.host.ip.octets);
            }
            if((section & recordAaaa) != 0) {
                for(std::size_t i = 0; auto const* address = v6At(i); ++i) {
                    putRecordHead(mdns::typeAaaa, 16);
                    writer.write(address->bytes);
                }
            }
            if((section & recordNsec) != 0) {
                putRecordHead(mdns::typeNsec, nsecLength);
                if(legacy) {
                    writer.write(name_.wire());
                } else {
                    pointer();
                }
                auto const bitmap = writer.carve(2 + bitmapLength);
                if(writer.overflowed()) { return false; }
                std::ranges::fill(
                  bitmap,
                  std::byte{0});   // block 0; the pool packet holds what its slot held
                bitmap[1] = static_cast<std::byte>(bitmapLength);
                if(stack_.host.hasIp()) { bitmap[2] = std::byte{0x40}; }
                if(v6 != 0) { bitmap[5] = std::byte{0x08}; }
            }
        }
        // Every octet written, none past the end: the payload of a pool packet is what its slot held before
        // (UdpSocketBase::allocate).
        if(writer.overflowed() || !writer.remaining().empty()) { return false; }

        return ok(port_.sendTo(dst, std::move(pkt)));
    }
};

// ---------------------------------------------------------------------------
// Multicast DNS querier (RFC 6762 section 5.1): `printer.local` to an address,
// with no DNS server anywhere - the other half of the responder above.
//
// A one-shot query, the kind section 5.1 calls "the most basic kind of
// Multicast DNS client": a standard DNS question sent to 224.0.0.251:5353 and
// [ff02::fb]:5353 from an ephemeral port, and the first answer taken. A
// responder answers such a query by unicast, to that port, with the query's ID
// and its question repeated (section 6.7, the legacy unicast response) - so the
// lookup needs no share of port 5353, which the responder holds, and no cache:
// it is DnsClient's shape (resolve/status/address/release on a DnsHandle, the
// owning DnsLookup), and a firmware that has a lookup in one has it in both.
//
// What it checks, because a reply is unauthenticated UDP from the link:
//
//   * the source port is 5353 (section 6: responses from another port are
//     "silently ignored"), and the source is on the local link (section 11:
//     a unicast reply's source on our subnet, or an on-link IPv6 prefix);
//   * a response (QR set), OPCODE and RCODE zero (sections 18.2, 18.3, 18.11);
//   * the ID is the query's (section 18.1: a legacy unicast response's "Query
//     Identifier MUST match the ID from the query message") - a random one,
//     and a random port, as DnsClient draws them;
//   * a record is the name's, class IN, the type asked for, of a TTL above
//     zero (section 10.1: TTL 0 is a goodbye) and of the type's length.
//
// An NSEC record of the name whose type bitmap lacks the type asked for ends
// the lookup as `noData` (section 6.1: a responder "authoritatively knows that
// a particular record does not exist"). No answer at all ends it as `timedOut`:
// Multicast DNS has no "no such name".
//
// The query is asked in every zone the host has an address for (section 20: a
// dual-stack host "should register its name(s) and perform its lookups both
// using IPv4 and IPv6"), asked again after a second (section 5.2: "the
// interval between the first two queries MUST be at least one second"), and
// given up three seconds after the first (section 5.1: "Typically, the timeout
// would also be shortened to two or three seconds").
//
// What it does not do: section 5.2's continuous querying (from port 5353, with
// a cache and known-answer suppression) - a lookup on a small device wants one
// answer, and port 5353 is the responder's; DNS-SD browsing (PTR, SRV, TXT);
// a name of our own, which our responder does not hear itself asked for.
// Mdns.md, "The querier".
//
// Built only where `ServiceSizing::mdnsQueries` is above zero: HostServices
// holds an empty stand-in otherwise, and a firmware without it pays nothing.
// ---------------------------------------------------------------------------

namespace mdns {

    // Is `name` in ".local." - a name the querier asks for, and only those? Section 3: "any fully qualified name
    // ending in ".local." is link-local", and "Any DNS query for a name ending with ".local." MUST be sent to the
    // mDNS IPv4 link-local multicast address 224.0.0.251 (or its IPv6 equivalent FF02::FB)": its last label before
    // the root, behind at least one other.
    [[nodiscard]] inline bool inLocal(DnsName const& name) {
        constexpr std::array<std::uint8_t, 7> local{5, 'l', 'o', 'c', 'a', 'l', 0};
        if(name.length < local.size() + 1) { return false; }
        auto const tail = name.wire().last(local.size());
        // The label in front of it ends where "local" begins: walked from the first, label by label.
        std::size_t at = 0;
        while(at < name.length - local.size()) {
            at += 1 + std::to_integer<std::size_t>(name.bytes[at]);
        }
        return at == name.length - local.size()
            && std::ranges::equal(tail, local, {}, DnsName::lower);
    }

    // Section 5.1: "Typically, the timeout would also be shortened to two or three seconds."
    inline constexpr std::chrono::milliseconds oneShotTimeout{3000};
    // Section 5.2: "the interval between the first two queries MUST be at least one second, the intervals between
    // successive queries MUST increase by at least a factor of two".
    inline constexpr std::chrono::milliseconds requeryInterval{1000};

}   // namespace mdns

template<typename Stack, ClockLike Clock, NetTraitsLike Traits = DefaultNetTraits>
struct MdnsQuerier {
    using time_point = typename Clock::time_point;

    explicit MdnsQuerier(Stack& stack) : stack_{stack} {}

    // Start a lookup of a name in ".local." (RFC 6762 section 3: only those go to Multicast DNS) - an AAAA record
    // with `wantV6`, an A record otherwise. An invalid handle when every slot is busy, no socket is free, or the
    // name is no legal name in ".local.". Without an address yet the question waits for one, within its time.
    [[nodiscard]] DnsHandle resolve(std::string_view name,
                                    bool             wantV6 = false) {
        auto const encoded = DnsName::fromText(name);
        if(!encoded || !mdns::inLocal(*encoded)) { return DnsHandle{}; }
        auto const free = std::ranges::find(queries_, DnsStatus::idle, &Query::status);
        if(free == queries_.end()) { return DnsHandle{}; }
        // Opened on demand, on a new random port each time the querier goes idle (section 5.1: "a high-numbered
        // ephemeral UDP source port" - never 5353, which "signals the presence of a fully compliant Multicast DNS
        // querier").
        if(!port_) { port_ = openEphemeralUdp(stack_, 0x6d51 /* 'mQ' */); }
        if(!port_) { return DnsHandle{}; }
        auto const now = Clock::now();
        Query&     q   = *free;
        q.name         = *encoded;
        q.wantV6       = wantV6;
        q.status       = DnsStatus::pending;
        q.asked        = 0;
        q.id           = random16(now);
        q.nextAsk      = now;
        q.deadline     = now + mdns::oneShotTimeout;
        ask(q, now);
        return DnsHandle{static_cast<std::uint8_t>(std::distance(queries_.begin(), free)),
                         q.generation};
    }

    // The owning form of resolve(): see DnsLookup. Prefer it.
    [[nodiscard]] DnsLookup<MdnsQuerier> lookup(std::string_view name,
                                                bool             wantV6 = false) {
        return {*this, resolve(name, wantV6)};
    }

    [[nodiscard]] DnsStatus status(DnsHandle handle) const {
        Query const* query = get(handle);
        return query == nullptr ? DnsStatus::idle : query->status;
    }

    [[nodiscard]] std::optional<IpAddr> address(DnsHandle handle) const {
        Query const* query = get(handle);
        if(query == nullptr || query->status != DnsStatus::resolved) { return std::nullopt; }
        return query->address;
    }

    // Give the slot back. A resolved address must be copied out first.
    void release(DnsHandle handle) {
        Query* query = get(handle);
        if(query == nullptr) { return; }
        query->status = DnsStatus::idle;
        ++query->generation;
    }

    // Read the answers, ask again, give up. Tick, not now: see Tick.hpp. Nothing to do without a socket, which is
    // open only while a lookup is (the pass of an idle querier is the one test, inlined where HostServices' pass is).
    void service(Tick<Clock> const& tick) {
        if(port_) { serviceOpen(tick); }
    }

    // Is any lookup outstanding, or holding a result not collected yet? The socket stays open while one is.
    [[nodiscard]] bool busy() const {
        return std::ranges::any_of(queries_,
                                   [](Query const& q) { return q.status != DnsStatus::idle; });
    }

    [[nodiscard]] bool started() const { return static_cast<bool>(port_); }

private:
    // The pass while a lookup is out: rare, and out of line (Hot.hpp, NET_COLD) - inlined, it made HostServices'
    // pass too large to be inlined into an application's loop, which then ran that pass from flash (9 KiB of loop
    // code out of RAM in an image measured with HOT_FUNCS=ram).
    [[NET_COLD]] void serviceOpen(Tick<Clock> const& tick) {
        auto const now = tick.now;
        while(auto const rx = port_.receive()) {
            onResponse(rx->from,
                       rx->to,
                       std::span<std::byte const>{rx->data.data(), rx->data.size()});
        }
        for(auto& q : queries_) {
            if(q.status != DnsStatus::pending) { continue; }
            if(now >= q.deadline) {
                q.status = DnsStatus::timedOut;
            } else if(now >= q.nextAsk) {
                ask(q, now);
            }
        }
        // The socket goes back once nothing is outstanding, as DnsClient's does: the next lookup draws a new port.
        if(!busy()) { port_ = UdpSocket<Stack>{}; }
    }

    struct Query {
        DnsName       name{};
        IpAddr        address{};
        time_point    nextAsk{};
        time_point    deadline{};
        std::uint16_t id{};
        std::uint16_t generation{0};
        std::uint8_t  asked{0};   // queries that left
        bool          wantV6{false};
        DnsStatus     status{DnsStatus::idle};
    };

    static_assert(Traits::mdnsQueries < 0xff,
                  "MdnsQuerier: a lookup's slot number has to fit eight bits (DnsHandle)");

    Stack&                                 stack_;
    UdpSocket<Stack>                       port_{};
    std::array<Query, Traits::mdnsQueries> queries_{};
    std::uint16_t                          sequence_{0};

    template<typename Self>
    [[nodiscard]] auto get(this Self& self,
                           DnsHandle  handle) -> decltype(self.queries_.data()) {
        if(!handle.valid() || handle.slot >= self.queries_.size()) { return nullptr; }
        auto& query = self.queries_[handle.slot];
        return query.generation == handle.generation ? &query : nullptr;
    }

    // The query's ID: unpredictable, as DnsClient's - drawn from the stack's key, the clock and a counter.
    [[nodiscard]] std::uint16_t random16(time_point now) {
        auto const mixed = keyedDraw(stack_.host.secret,
                                     now,
                                     (static_cast<std::uint64_t>(++sequence_) << 32) | 0x6d51U);
        return static_cast<std::uint16_t>(mixed >> 17);
    }

    // The question, to the group of every zone the host has an address for (section 20) - from IPv4 only with an
    // address of ours, from IPv6 with the link-local one, as the responder's messages go. Nothing leaves without
    // either, and the question is asked as soon as one is there.
    void ask(Query&     q,
             time_point now) {
        bool const v4 = stack_.host.hasIp();
        bool const v6 = stack_.host.hasV6();
        if(!v4 && !v6) { return; }
        // RFC 1035 section 4.1.1 and 4.1.2: the header, one question - name, QTYPE, QCLASS. Section 18: QR, OPCODE,
        // AA, TC, RD (18.6: "SHOULD be zero on transmission"), RA, Z, AD, CD and RCODE all zero, the ID the
        // legacy response repeats (6.7); QCLASS IN without the unicast-response bit, which section 5.4 gives a
        // querier on port 5353 - the answer to this one comes by unicast regardless (6.7).
        std::array<std::byte, dns::headerSize + dns::maxName + 4> buffer{};
        FrameWriter writer{std::span<std::byte>{buffer}};
        writer.advanceTo(dns::writeHeader(writer.remaining(), q.id, 0, 1, 0));
        writer.write(q.name.wire());
        auto const question = writer.carve(4);
        if(writer.overflowed()) { return; }
        storeBigEndian<std::uint16_t>(question, 0, q.wantV6 ? mdns::typeAaaa : mdns::typeA);
        storeBigEndian<std::uint16_t>(question, 2, mdns::classIn);
        auto const message = std::span<std::byte const>{writer.bytes()};
        if(v4) { (void)port_.sendTo(UdpEndpoint{IpAddr{mdns::group4}, mdns::port}, message); }
        if(v6) { (void)port_.sendTo(UdpEndpoint{IpAddr{mdns::group6}, mdns::port}, message); }
        // The next one a second later, then two (section 5.2's doubling) - the deadline comes first.
        q.nextAsk = now + mdns::requeryInterval * (1U << std::min<unsigned>(q.asked, 3U));
        ++q.asked;
    }

    void onResponse(UdpEndpoint const&         from,
                    IpAddr const&              to,
                    std::span<std::byte const> msg) {
        // Section 6: "Multicast DNS implementations MUST silently ignore any Multicast DNS responses they receive
        // where the source UDP port is not 5353."
        if(from.port != mdns::port) { return; }
        // Section 11: a querier "MUST only accept responses to that query that originate from the local link".
        if(!mdns::fromTheLink(stack_, from, to)) {
            ++stack_.host.stats.mdnsOffLinkIgnored;
            return;
        }
        if(msg.size() < dns::headerSize) { return; }
        std::uint16_t const flags = loadBigEndian<std::uint16_t>(msg, dns::flagsOffset);
        // Section 18.2: a response has QR set; sections 18.3 and 18.11: one with an OPCODE or an RCODE other than
        // zero "MUST be silently ignored".
        if((flags & dns::flagResponse) == 0 || (flags & (mdns::opcodeMask | dns::rcodeMask)) != 0) {
            return;
        }
        std::uint16_t const id = loadBigEndian<std::uint16_t>(msg, dns::idOffset);
        for(auto& q : queries_) {
            if(q.status == DnsStatus::pending && q.id == id) { take(q, msg); }
        }
    }

    // What the response says about `q`'s name: its address - in whichever section it stands, the Answer Section
    // as a rule (section 6.2 puts the other family in the Additional one) - or that it has none of the type.
    void take(Query&                     q,
              std::span<std::byte const> msg) {
        DnsReader r{msg, dns::headerSize};
        // Section 6.7: the question comes back with the answer. Stepped over: the records say what they are for.
        for(std::uint16_t i = 0; i < loadBigEndian<std::uint16_t>(msg, dns::qdCountOffset); ++i) {
            if(!r.question()) { return; }
        }
        std::uint32_t const records
          = std::uint32_t{loadBigEndian<std::uint16_t>(msg, dns::anCountOffset)}
          + loadBigEndian<std::uint16_t>(msg, dns::nsCountOffset)
          + loadBigEndian<std::uint16_t>(msg, dns::arCountOffset);
        std::uint16_t const type   = q.wantV6 ? mdns::typeAaaa : mdns::typeA;
        std::size_t const   length = q.wantV6 ? 16 : 4;
        bool                denied = false;
        for(std::uint32_t i = 0; i < records; ++i) {
            auto const record = r.record();
            if(!record) { return; }
            // Section 10.2's cache-flush bit is not ours to read here (a legacy response "MUST NOT" set it, 6.7),
            // and a responder that sets it all the same still answers.
            if(!(record->owner == q.name) || (record->klass & ~mdns::cacheFlush) != mdns::classIn
               || record->ttl == Seconds32{0})
            {
                continue;
            }
            auto const data = msg.subspan(record->rdataPos, record->rdlength);
            if(record->type == type && data.size() == length) {
                q.address = q.wantV6 ? IpAddr{Ipv6Address{data.first<16>()}}
                                     : IpAddr{Ipv4Address{data.first<4>()}};
                q.status  = DnsStatus::resolved;
                return;
            }
            denied = denied || (record->type == mdns::typeNsec && !nsecHas(msg, *record, type));
        }
        if(denied) { q.status = DnsStatus::noData; }
    }

    // Does an NSEC record's type bitmap name `type`? RFC 4034 section 4.1: the Next Domain Name, then blocks of
    // "Window Block # | Bitmap Length | Bitmap" - "a single octet window number (from 0 to 255), a single octet
    // bitmap length (from 1 to 32)"; each bitmap "encodes the low-order 8 bits of RR types within the window block,
    // in network bit order. The first bit is bit 0", and "Trailing zero octets not specified MUST be interpreted as
    // zero octets". A record that cannot be read says nothing, and nothing is taken from it.
    [[nodiscard]] static bool nsecHas(std::span<std::byte const> msg,
                                      DnsRecord const&           nsec,
                                      std::uint16_t              type) {
        DnsReader         reader{msg, nsec.rdataPos};
        DnsName           next{};
        std::size_t const end = nsec.rdataPos + nsec.rdlength;
        if(!reader.name(next) || reader.pos > end) { return true; }
        for(std::size_t at = reader.pos; at + 2 <= end;) {
            auto const block  = std::to_integer<std::size_t>(msg[at]);
            auto const octets = std::to_integer<std::size_t>(msg[at + 1]);
            if(octets == 0 || octets > 32 || at + 2 + octets > end) { return true; }
            if(block == std::size_t{type} >> 8U) {
                std::size_t const octet = (type & 0xffU) / 8;
                return octet < octets
                    && (std::to_integer<unsigned>(msg[at + 2 + octet]) & (0x80U >> (type % 8U)))
                         != 0;
            }
            at += 2 + octets;
        }
        return false;
    }
};

}   // namespace Kvasir::Net

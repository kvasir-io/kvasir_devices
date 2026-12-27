#pragma once
// NeighborCheck: how long may a station send to a hardware address an ARP packet named?
//
// ARP has no checksum (RFC 826): a reply whose sender hardware address a bit flip changed is believed like any
// other when it answers our question - by this stack and by Linux (net/ipv4/arp.c, arp_process) alike - and the
// cache sends to an address nobody holds. No host can refuse that answer; what a host can do is stop using it. RFC
// 4861 section 7.3.3 (for ARP RFC 1122 section 2.3.2.1's unicast poll) bounds it: the answer makes the entry
// REACHABLE for ReachableTime; the first frame after that arms DELAY_FIRST_PROBE_TIME, then MAX_UNICAST_SOLICIT
// probes RetransTimer apart, and "If no response is received ... the entry SHOULD be deleted". Without that
// detection the entry lives its lifetime and no longer (RFC 1122 section 2.3.2.1: "Timeout ... on the order of a
// minute").
//
// So, from the wire alone and nothing of the stack: every ARP packet a station receives names a hardware address
// (its sender's); a frame the station sends to an address that is not a station's is judged against the time that
// address was last named. With the detection: within ReachableTime of it, or within DELAY_FIRST_PROBE_TIME +
// MAX_UNICAST_SOLICIT x RetransTimer of the first frame sent to it after that time; without: within the entry's
// lifetime. Each with `slack` for the stack's upkeep, which runs every few milliseconds, not on the instant.
//
// What it does not judge: an address that equals a station's (a flip that lands on another station is a poisoning
// it cannot see without the IP addresses), and NDP - a Neighbor Advertisement's options are covered by the ICMPv6
// checksum (RFC 4861 sections 7.1.1 and 7.1.2), and a flipped one is dropped, not learned.

#include "WireCheck.hpp"

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace WireCheck {

class NeighborCheck {
public:
    // RFC 4861 section 10's names; `lifetime` is the entry's without the detection (arpEntryTtl).
    struct Bounds {
        bool                      detection{};
        std::chrono::milliseconds reachableTime{};
        std::chrono::milliseconds delayFirstProbe{};
        std::uint8_t              maxUnicastSolicit{};
        std::chrono::milliseconds retransTimer{};
        std::chrono::milliseconds lifetime{};
        std::chrono::milliseconds slack{std::chrono::seconds{1}};
    };

    explicit NeighborCheck(Bounds const& bounds) : bounds_{bounds} {}

    // A station's own hardware address: never judged.
    void station(Mac const& mac) { stations_.push_back(mac); }

    // A frame the station received, at `now` (time since any fixed epoch).
    void received(std::span<std::byte const> frame,
                  std::chrono::milliseconds  now) {
        Detail::Bytes const bytes{frame};
        // RFC 826 over Ethernet and IPv4: EtherType 0x0806, hardware type 1, protocol 0x0800, lengths 6 and 4.
        if(bytes.size() < ethernet + arpBytes || bytes.u16(12) != 0x0806 || bytes.u16(ethernet) != 1
           || bytes.u16(ethernet + 2) != 0x0800 || bytes.u8(ethernet + 4) != 6
           || bytes.u8(ethernet + 5) != 4)
        {
            return;
        }
        Mac sender{};
        for(std::size_t i = 0; i < sender.size(); ++i) { sender[i] = bytes.u8(ethernet + 8 + i); }
        if(isStation(sender)) { return; }
        auto const known = std::ranges::find(named_, sender, &Named::mac);
        if(known != named_.end()) {
            known->at = now;
            known->firstStale.reset();
            return;
        }
        named_.push_back({.mac = sender, .at = now, .firstStale = std::nullopt});
    }

    // A frame the station sends, at `now`: the rule it breaks, or nothing.
    [[nodiscard]] std::optional<std::string> sent(std::span<std::byte const> frame,
                                                  std::chrono::milliseconds  now) {
        Detail::Bytes const bytes{frame};
        Mac                 to{};
        for(std::size_t i = 0; i < to.size(); ++i) { to[i] = bytes.u8(i); }
        auto const known = std::ranges::find(named_, to, &Named::mac);
        if(known == named_.end()) { return std::nullopt; }
        auto const since = now - known->at;
        if(!bounds_.detection) {
            if(since <= bounds_.lifetime + bounds_.slack) { return std::nullopt; }
            return "a frame to a hardware address an ARP packet named "
                 + std::to_string(since.count())
                 + " ms before: past the entry's lifetime (RFC 1122 section 2.3.2.1)";
        }
        if(since < bounds_.reachableTime) { return std::nullopt; }
        if(!known->firstStale) { known->firstStale = now; }
        auto const probing
          = bounds_.delayFirstProbe + bounds_.retransTimer * bounds_.maxUnicastSolicit;
        if(now - *known->firstStale <= probing + bounds_.slack) { return std::nullopt; }
        return "a frame to a hardware address an ARP packet named " + std::to_string(since.count())
             + " ms before: past ReachableTime and the probes (RFC 4861 section 7.3.3)";
    }

private:
    static constexpr std::size_t ethernet = 14;
    static constexpr std::size_t arpBytes = 28;

    // An address named, when last, and the first frame sent to it past ReachableTime after that.
    struct Named {
        Mac                                      mac;
        std::chrono::milliseconds                at;
        std::optional<std::chrono::milliseconds> firstStale;
    };

    [[nodiscard]] bool isStation(Mac const& mac) const {
        return std::ranges::contains(stations_, mac);
    }

    Bounds             bounds_;
    std::vector<Mac>   stations_{};
    std::vector<Named> named_{};
};

}   // namespace WireCheck

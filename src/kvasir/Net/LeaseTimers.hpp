#pragma once
// Where a DHCP client puts a T2 of its own after T1: the one rule of DhcpClient (RFC 2131) and Dhcpv6Client (RFC 8415).
//
// Between T1 and T2 the client renews with the server that has its lease; from T2 on it asks any server until the
// lease ends. A T2 the server sent, and that is sane, is not touched by this. One the client takes itself - none was
// sent, or none it can use - lies the margin after T1: 1/16 of the lease, and no less than `firstWait`, the longest
// wait before the first retransmission of a renewal. A renewal shorter than that is one copy: lost, the client
// turns to every server although its own was there. T1 is the server's where it sent one, up to the lease's last
// second, so the usual T2 (0.875 and 0.8 of the lease) can be nearer than the margin, or before T1.
//
// Counts are compared, in plain ifs: a duration's `<` is a call of operator<=> at -Os, and std::max is another - 250
// bytes over the two clients.

//
// And when one first asks on a link that came up: `firstQuestion`, the same for both and for the test of the
// link-local address (Slaac.hpp).

#include <chrono>
#include <cstdint>

namespace Kvasir::Net {

// No question on a link that came up before this has passed: the station at the other end of the wire sees its link up
// some 50 ms after us, and a question it misses is asked again only after a second (DHCPv6), or after three to five
// (DHCP).
inline constexpr std::chrono::milliseconds farEndUp{200};

// The wait before the first DISCOVER or Solicit on a link that came up, `draw` a random number: 200 ms to 1 s, evenly.
// Clients that start together, after a power failure, are not to ask together: RFC 8415 section 18.2.1 has the first
// Solicit "delayed by a random amount of time between 0 and SOL_MAX_DELAY" (1 s), RFC 2131 section 4.4.1 the first
// DISCOVER by one to ten seconds - to an address nobody waits that long for. No less than farEndUp.
[[nodiscard]] constexpr std::chrono::milliseconds firstQuestion(std::uint64_t draw) {
    constexpr std::chrono::milliseconds most{1000};
    return farEndUp
         + std::chrono::milliseconds{static_cast<std::int64_t>(
           draw % static_cast<std::uint64_t>((most - farEndUp).count() + 1))};
}

[[nodiscard]] constexpr std::chrono::milliseconds
renewalMargin(std::chrono::milliseconds lease,
              std::chrono::milliseconds firstWait) {
    std::chrono::milliseconds const share = lease / 16;
    if(share.count() < firstWait.count()) { return firstWait; }
    return share;
}

// T2 where the usual one is not the margin after T1: three quarters of the way from T1 to the lease's end (0.875
// is that from 0.5), or the margin where that is more - from a T1 past 11/12 of the lease on. Never before the usual
// one, as three quarters of the way from an early T1 would be in a lease too short for the margin.
//
// What the margin takes is the rebinding's. 1/16 of a lease of a day is 90 minutes, and a T1 that long before the
// end would leave the rebinding nothing: the 1/16 yields to `firstWait` unless a `firstWait` is left behind it.
// And that yields to the three quarters unless a second is left behind it, for a request to any server and its
// answer. So T1 < T2 < the end, always: what is left is a second of a server's T1 at least, or half of the lease.
[[nodiscard]] constexpr std::chrono::milliseconds
lateRebinding(std::chrono::milliseconds lease,
              std::chrono::milliseconds t1,
              std::chrono::milliseconds usual,
              std::chrono::milliseconds firstWait) {
    constexpr std::chrono::milliseconds rebindingLeast{1000};
    std::chrono::milliseconds const     left = lease - t1;
    std::chrono::milliseconds           t2   = lease - left / 4;
    if(t2.count() < usual.count()) { t2 = usual; }
    std::chrono::milliseconds margin = renewalMargin(lease, firstWait);
    if(left.count() < (margin + firstWait).count()) { margin = firstWait; }
    std::chrono::milliseconds const after = t1 + margin;
    if(t2.count() < after.count() && (after + rebindingLeast).count() <= lease.count()) {
        t2 = after;
    }
    return t2;
}

}   // namespace Kvasir::Net

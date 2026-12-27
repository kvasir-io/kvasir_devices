#pragma once
// TcpPeerShift: the same TCP tests, with the peer's sequence numbers somewhere else in the 32-bit space.

#include "kvasir/Net/TcpTypes.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>

namespace KvasirTcpTest {

// WHERE THE PEER'S SEQUENCE NUMBERS LIE.
//
// A test writes the peer's sequence numbers as small literals - an initial 1000, the next segment at 1001 - and
// so the stack was only ever shown a peer in the lowest corner of the 32-bit space. Two faults lived exactly in
// the rest of it (a window edge placed as if the peer started at zero was wrong for every peer above 2^31, and
// no test had one). `peerShift` moves the peer without touching a test: it is added to the sequence number of
// every segment built here and taken off the acknowledgement number of every segment read back
// (lastTcpSegment), so the literals stay what they are while the stack sees them in another quarter of the space
// or across the wrap. What a test reads from the stack's own state - RCV.NXT, the peer's initial number - is in
// the shifted space: asPeerCounts() takes the shift off before it goes into a segment or beside a literal.
//
// forEachPeerShift() runs a suite once for each of the places below; `keySalt` moves the stack's own initial
// sequence numbers with it (they are a function of the key).
inline std::uint32_t peerShift = 0;
inline std::uint64_t keySalt   = 0;

// WHICH FAMILY THE PEER SPEAKS. A suite written against the helpers of TcpTestHelpers.hpp names its addresses
// through inFamily() and its neighbour through meet(); with this set, the same tests run over IPv6 - the same
// segments, another pseudo-header, another source selection, another maximum segment size.
inline bool peerOverIpv6 = false;

[[nodiscard]] inline std::uint32_t asPeerCounts(std::uint32_t inTheStack) {
    return inTheStack - peerShift;
}

[[nodiscard]] inline std::uint32_t asPeerCounts(Kvasir::Net::Seq inTheStack) {
    return inTheStack.value() - peerShift;
}

// The start of the space, the last numbers below its middle, its middle, three quarters, and so close to the end
// that a few kilobytes of data cross it.
inline constexpr std::array<std::uint32_t, 5> peerShifts{0U,
                                                         0x7fff'f000U,
                                                         0x8000'0000U,
                                                         0xc000'0000U,
                                                         0xffff'f000U};

template<typename Suite>
void forEachPeerShift(Suite&& suite) {
    for(std::size_t i = 0; i < peerShifts.size(); ++i) {
        peerShift = peerShifts[i];
        keySalt   = i;
        std::printf("\n== the peer's sequence numbers start 0x%08x further on ==\n",
                    static_cast<unsigned>(peerShift));
        suite();
    }
    peerShift = 0;
    keySalt   = 0;
}

// The same, and then again over IPv6: at the start of the space, at its middle and across the wrap.
template<typename Suite>
void forEachPeerShiftAndFamily(Suite&& suite) {
    forEachPeerShift(suite);
    peerOverIpv6 = true;
    for(std::size_t const i : {0UZ, 2UZ, 4UZ}) {
        peerShift = peerShifts[i];
        keySalt   = 5 + i;
        std::printf("\n== the peer's sequence numbers start 0x%08x further on, over IPv6 ==\n",
                    static_cast<unsigned>(peerShift));
        suite();
    }
    peerOverIpv6 = false;
    peerShift    = 0;
    keySalt      = 0;
}

}   // namespace KvasirTcpTest

// The receive window against a link chip's receive ring, and what a trait set's holders may take of the packet pool.
//
// W5500Raw and Ch390Raw assert that the window their traits offer fits the chip's ring (NetTraits.hpp
// tcpWindowFrames, ringFrames): what the peers may have under way waits in the chip until the driver reads it, and
// what does not fit the chip drops without a word. This checks the two counts at their edges, and prints both tables
// for the shipped trait sets (the Profiles, the defaults, the board shapes the simulation and the fuzzers build):
// frames under way against each ring, and the pool slots every holder may take at once against the pool.

#include "HostEnvironment.hpp"
#include "SimChips.hpp"
#include "kvasir/Net/NetTraits.hpp"
#include "kvasir/Net/drivers/Ch390/Ch390Registers.hpp"
#include "kvasir/Net/drivers/W5500Registers.hpp"

#include <cstddef>
#include <cstdio>
#include <string>

namespace {

using namespace Kvasir::Net;

int failures = 0;
int checks   = 0;

void checkEqual(std::size_t        got,
                std::size_t        want,
                std::string const& what) {
    ++checks;
    std::printf("  %-78s %s\n", what.c_str(), got == want ? "ok" : "FAILED");
    if(got != want) {
        std::printf("    got %zu, want %zu\n", got, want);
        ++failures;
    }
}

// Rings as the drivers name them: the W5500's socket 0 in MACRAW (16 KiB, a 2-octet length before each frame), the
// CH390's receive ring (13 KiB, 4 octets of header and 4 of check sequence).
constexpr std::size_t w5500Ring   = Kvasir::Wiznet::socket0BufferBytes;
constexpr std::size_t w5500Record = Kvasir::Wiznet::macRawLengthBytes;
constexpr std::size_t ch390Ring   = Kvasir::Ch390::receiveRingBytes;
constexpr std::size_t ch390Record
  = Kvasir::Ch390::receiveHeaderBytes + Kvasir::Ch390::frameCheckBytes;

// One TCP sizing, the rest the defaults: a window of `Rx` per connection, `Shared` of it all together.
template<std::size_t Rx, std::size_t Shared, bool Timestamps = true>
struct Window : BaseNetTraits {
    static constexpr TcpSizing   tcp{.rxBytes = Rx, .linkRxBytes = Shared};
    static constexpr TcpFeatures features{.timestamps = Timestamps};
};

template<typename Sizing>
constexpr std::size_t framesOf = tcpWindowFrames<ResolvedTraits<Sizing>>();

// The smallest full segment: an Ethernet frame's 1500 octets of IPv6, its 40 and TCP's 20 octets of header and the
// 12 of the timestamp option off.
constexpr std::size_t segment = 1428;

void testTheEdges() {
    std::printf("the window's frames and the rings' frames at their edges\n");
    checkEqual(ringFrames<DefaultNetTraits>(w5500Ring, w5500Record),
               10,
               "a W5500 ring keeps 10 full frames");
    checkEqual(ringFrames<DefaultNetTraits>(ch390Ring, ch390Record),
               8,
               "a CH390 ring keeps 8 full frames");
    // A connection's own window: its last segment a part one.
    checkEqual(framesOf<Window<10 * segment, 0>>,
               10,
               "a window of 10 smallest segments is 10 frames");
    checkEqual(framesOf<Window<(10 * segment) + 1, 0>>, 11, "  ... one octet more is an 11th");
    checkEqual(framesOf<Window<10 * 1440, 0, false>>, 10, "without timestamps a segment is 1440");
    checkEqual(framesOf<Window<(10 * 1440) + 1, 0, false>>,
               11,
               "  ... and one octet more is an 11th");
    // Shared: parts of whole segments, one at least.
    checkEqual(framesOf<Window<16384, 10 * 1448>>,
               10,
               "a ring of 10 IPv4 segments shared is 10 IPv6 ones");
    checkEqual(framesOf<Window<16384, (11 * segment) - 1>>,
               10,
               "a share just short of 11 segments is 10");
    checkEqual(framesOf<Window<16384, 2 * 536>>, 1, "a share below one segment is one");
    // ... rounded up to the window field's unit: 4 octets at a window of 2^17 (scale 2), 8 at 2^18 (scale 3).
    checkEqual(framesOf<Window<std::size_t{1} << 17U, 9 * segment>>,
               9,
               "a part of whole units is not rounded");
    checkEqual(framesOf<Window<std::size_t{1} << 18U, 9 * segment>>,
               10,
               "a part rounded up to the next unit (8 octets) reaches a 10th frame");
}

// What the window lets the peers have under way, against each ring.
template<typename Sizing>
void windowRow(char const* name) {
    using T                       = ResolvedTraits<Sizing>;
    constexpr std::size_t frames  = tcpWindowFrames<T>();
    constexpr std::size_t inW5500 = ringFrames<T>(w5500Ring, w5500Record);
    constexpr std::size_t inCh390 = ringFrames<T>(ch390Ring, ch390Record);
    std::printf("  %-28s %7zu %7zu %7zu %7zu %5s %7zu %5s\n",
                name,
                T::tcpRxBytes,
                T::tcpLinkRxBytes,
                frames,
                inW5500,
                frames <= inW5500 ? "fits" : "NO",
                inCh390,
                frames <= inCh390 ? "fits" : "NO");
}

// The pool slots each holder may take at once, all at their worst: a datagram per place in every UDP queue, the kept
// segments of every connection (rxChunks less the slot kept for the copy path, HybridRxQueue), the out-of-order
// blocks, a parked frame per neighbour place, the driver's transmit staging. Each holder leaves the pool a reserve
// (PacketPool::receiveReserve, TCP's oooPoolReserve, the neighbour cache's mayPark): an overcommitted pool runs, its
// holders take turns - the table says by how much.
template<typename Sizing>
void poolRow(char const* name) {
    using T = ResolvedTraits<Sizing>;
    constexpr std::size_t udp
      = (T::udpSockets * T::udpRxDatagrams) + (T::udpServiceSockets * T::udpServiceDatagrams);
    constexpr std::size_t kept = T::tcpRxChunks > 1 ? T::tcpConnections * (T::tcpRxChunks - 1) : 0;
    constexpr std::size_t parked = T::arpPending + T::ndpPending;
    constexpr std::size_t demand = udp + kept + T::tcpOooBlocks + parked + T::txStagingFrames;
    constexpr std::size_t pool   = T::packetPoolSize;
    std::printf("  %-28s %5zu %5zu %5zu %5zu %5zu %7zu %5zu  x%.1f\n",
                name,
                udp,
                kept,
                T::tcpOooBlocks,
                parked,
                T::txStagingFrames,
                demand,
                pool,
                static_cast<double>(demand) / static_cast<double>(pool));
}

void printTables() {
    std::printf("\nthe window against the rings: frames under way, frames each ring keeps\n");
    std::printf("  %-28s %7s %7s %7s %7s %5s %7s %5s\n",
                "trait set",
                "rx",
                "linkRx",
                "frames",
                "W5500",
                "",
                "CH390",
                "");
    windowRow<BaseNetTraits>("defaults");
    windowRow<Profile::Minimal>("Profile::Minimal");
    windowRow<Profile::Sensor>("Profile::Sensor");
    windowRow<Profile::Server>("Profile::Server");
    windowRow<Profile::Streaming>("Profile::Streaming");
    windowRow<NetFuzz::FuzzBoardSizing>("board shape (fuzz_tcp_board)");
    windowRow<NetSim::ChipSizing<w5500Ring, w5500Record, true>>("W5500 board shape (sim)");
    windowRow<NetSim::ChipSizing<ch390Ring, ch390Record, true>>("CH390 board shape (sim)");

    std::printf("\nworst-case pool demand: slots each holder may take at once, against the pool\n");
    std::printf("  %-28s %5s %5s %5s %5s %5s %7s %5s\n",
                "trait set",
                "udp",
                "kept",
                "ooo",
                "park",
                "stage",
                "demand",
                "pool");
    poolRow<BaseNetTraits>("defaults");
    poolRow<Profile::Minimal>("Profile::Minimal");
    poolRow<Profile::Sensor>("Profile::Sensor");
    poolRow<Profile::Server>("Profile::Server");
    poolRow<Profile::Streaming>("Profile::Streaming");
    poolRow<NetFuzz::FuzzBoardSizing>("board shape (fuzz_tcp_board)");
    poolRow<NetSim::ChipSizing<w5500Ring, w5500Record, true>>("W5500 board shape (sim)");
    poolRow<NetSim::ChipSizing<ch390Ring, ch390Record, true>>("CH390 board shape (sim)");
}

}   // namespace

int main() {
    std::printf("TCP receive window and link rings; pool demand\n");
    testTheEdges();
    printTables();
    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

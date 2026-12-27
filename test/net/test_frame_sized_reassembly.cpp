// A stack sized for a part that never takes a datagram longer than a frame: one reassembly context per family of a
// frame's size (PacketSizing::reassemblyContexts = 1, reassemblyBytes = frameBytes) and no large pool slot
// (largeSlots = 0) - validateTraits() allows that pair, and it is ~22 KiB less than the defaults on a stack of 32
// slots. What it still does and what it gives up:
//
//   - a datagram that came in fragments and fits one frame is put together and answered, out of a small slot;
//   - a longer one is dropped: its fragment past the buffer counted in fragmentsDropped, no answer, no slot kept;
//   - the context the dropped datagram's first fragment holds does not lock the next one out (the oldest is taken).

#include "HostEnvironment.hpp"

#include <chrono>
#include <cstdio>
#include <span>
#include <string>
#include <utility>
#include <vector>

using namespace Kvasir::Net;
using NetFuzz::FuzzClock;

namespace {

int failures = 0;
int checks   = 0;

void check(bool               ok,
           std::string const& what) {
    ++checks;
    std::printf("  %-74s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

struct FrameSizedSizing : BaseNetTraits {
    static constexpr PacketSizing packets{.count              = 32,
                                          .largeSlots         = 0,
                                          .reassemblyBytes    = 1536,
                                          .reassemblyContexts = 1};
};

using FrameSizedTraits = ResolvedTraits<FrameSizedSizing>;

struct FrameSizedConfig {
    using Traits = FrameSizedTraits;

    static constexpr MacAddress mac = "02:00:00:00:00:01"_mac;

    static constexpr std::string_view hostname = "frame-sized";

    static constexpr StaticIpConfig ipConfig{"192.0.2.50"_ip,
                                             "192.0.2.1"_gateway,
                                             "255.255.255.0"_subnet_mask};
};

static_assert(validateTraits<FrameSizedTraits>());
static_assert(PacketPool<FrameSizedTraits>::largeSlots == 0);
static_assert(PacketPool<FrameSizedTraits>::slotSize == PacketPool<FrameSizedTraits>::smallSlotSize,
              "the largest payload the pool hands out is a frame's");
static_assert(footprint<FrameSizedTraits>().reassembly == 2 * 1536);

Ipv4Address const peerIp{"192.0.2.60"};
MacAddress const  peerMac{"02:00:00:00:00:02"};

constexpr std::uint16_t echoId  = 0xbeef;
constexpr std::uint16_t echoSeq = 0x0007;

std::vector<std::byte> echoRequest(std::size_t payloadBytes) {
    std::vector<std::byte> icmp(8 + payloadBytes, std::byte{0});
    icmp[0] = std::byte{8};   // Echo Request
    storeBigEndian<std::uint16_t>(icmp, 4, echoId);
    storeBigEndian<std::uint16_t>(icmp, 6, echoSeq);
    for(std::size_t i = 0; i < payloadBytes; ++i) {
        icmp[8 + i] = static_cast<std::byte>('a' + (i % 26));
    }
    storeBigEndian<std::uint16_t>(icmp, 2, ipChecksum(std::span<std::byte const>{icmp}));
    return icmp;
}

// One fragment of an IPv4 datagram to the stack: `offsetUnits` in 8-byte units, as the wire field is.
std::vector<std::byte> fragment(std::span<std::byte const> payload,
                                std::uint16_t              identification,
                                std::uint16_t              offsetUnits,
                                bool                       moreFragments) {
    std::vector<std::byte> frame(14 + 20 + payload.size(), std::byte{0});
    std::ranges::copy(FrameSizedConfig::mac.octets, frame.begin());
    std::ranges::copy(peerMac.octets, frame.begin() + 6);
    storeBigEndian<std::uint16_t>(frame, 12, 0x0800);
    frame[14] = std::byte{0x45};
    storeBigEndian<std::uint16_t>(frame, 14 + 2, static_cast<std::uint16_t>(20 + payload.size()));
    storeBigEndian<std::uint16_t>(frame, 14 + 4, identification);
    storeBigEndian<std::uint16_t>(
      frame,
      14 + 6,
      static_cast<std::uint16_t>((moreFragments ? 0x2000U : 0U) | (offsetUnits & 0x1fffU)));
    frame[14 + 8] = std::byte{64};
    frame[14 + 9] = static_cast<std::byte>(std::to_underlying(IpProto::icmp));
    std::ranges::copy(peerIp.octets, frame.begin() + 14 + 12);
    std::ranges::copy(FrameSizedConfig::ipConfig.ownIp.octets, frame.begin() + 14 + 16);
    storeBigEndian<std::uint16_t>(frame,
                                  14 + 10,
                                  ipChecksum(std::span<std::byte const>{frame}.subspan(14, 20)));
    std::ranges::copy(payload, frame.begin() + 14 + 20);
    return frame;
}

// The stack on a link that keeps what it is handed to send.
struct Board {
    NetStack<FuzzClock, FrameSizedConfig> stack{NetFuzz::testKey()};
    std::size_t                           transmitted{};
    std::vector<std::byte>                lastFrame;

    Board() {
        FuzzClock::reset();
        stack.host.packetSink    = PacketSink<FrameSizedTraits>::template bind<&Board::sink>(*this);
        stack.host.ip            = FrameSizedConfig::ipConfig.ownIp;
        stack.host.gateway       = FrameSizedConfig::ipConfig.gateway;
        stack.host.subnet        = FrameSizedConfig::ipConfig.subnetMask;
        stack.host.mac           = FrameSizedConfig::mac;
        stack.host.v6LinkLocal   = linkLocalFromMac(stack.host.mac);
        stack.dhcpClient.enabled = false;
        stack.dhcpv6.enabled     = false;
        stack.arp.insert(peerIp, peerMac, FuzzClock::now());
    }

    Board(Board const&)            = delete;
    Board& operator=(Board const&) = delete;

    bool sink(Packet<FrameSizedTraits>&& frame) {
        auto const d = frame.data();
        lastFrame.assign(d.begin(), d.end());
        ++transmitted;
        return true;
    }

    void receive(std::vector<std::byte> frame) {
        stack.onFrame(std::span<std::byte>{frame}, FuzzClock::now());
        FuzzClock::advance(std::chrono::milliseconds{1});
    }

    // A ping of `payloadBytes` in two fragments, the first `firstBytes` of the ICMP message long (a multiple of 8).
    void pingInTwo(std::size_t   payloadBytes,
                   std::size_t   firstBytes,
                   std::uint16_t identification) {
        auto const                       message = echoRequest(payloadBytes);
        std::span<std::byte const> const whole{message};
        receive(fragment(whole.first(firstBytes), identification, 0, true));
        receive(fragment(whole.subspan(firstBytes),
                         identification,
                         static_cast<std::uint16_t>(firstBytes / 8),
                         false));
    }

    [[nodiscard]] std::size_t poolFree() const { return stack.host.pool->available(); }

    [[nodiscard]] std::size_t lastIcmpBytes() const {
        if(lastFrame.size() < 14 + 20 + 8) { return 0; }
        if(lastFrame[14 + 9] != static_cast<std::byte>(std::to_underlying(IpProto::icmp))) {
            return 0;
        }
        return loadBigEndian<std::uint16_t>(std::span<std::byte const>{lastFrame}, 14 + 2) - 20U;
    }
};

void testADatagramOfAFrameInFragmentsIsAnswered() {
    Board      board;
    auto const free = board.poolFree();
    // 8 + 1464 B of ICMP: 1492 B of IP, a frame's
    board.pingInTwo(1464, 1000, 0x1111);
    check(board.transmitted == 1, "a ping of a frame's length in two fragments is answered");
    check(board.lastIcmpBytes() == 8 + 1464, "with the whole payload");
    check(board.stack.host.stats.fragmentsReassembled == 1, "counted as reassembled");
    check(board.poolFree() == free, "and every slot is back in the pool");
}

void testALongerDatagramIsDroppedAndCounted() {
    Board      board;
    auto const free    = board.poolFree();
    auto const dropped = board.stack.host.stats.fragmentsDropped;
    // 8 + 1992 B of ICMP: longer than the reassembly buffer of 1536 B
    board.pingInTwo(1992, 1000, 0x2222);
    check(board.transmitted == 0, "a ping longer than a frame, in two fragments, is not answered");
    check(board.stack.host.stats.fragmentsDropped == dropped + 1,
          "its fragment past the buffer is counted, once");
    check(board.stack.host.stats.fragmentsReassembled == 0, "nothing was put together");
    check(board.poolFree() == free, "no slot is kept for it");

    // the context its first fragment still holds is taken for the next datagram
    board.pingInTwo(64, 40, 0x3333);
    check(board.transmitted == 1, "the next ping in fragments is answered all the same");
    check(board.lastIcmpBytes() == 8 + 64, "with its own payload");
    check(board.poolFree() == free, "and the pool is whole again");
}

}   // namespace

int main() {
    std::printf("reassembly sized to a frame, no large slots\n");
    testADatagramOfAFrameInFragmentsIsAnswered();
    testALongerDatagramIsDroppedAndCounted();

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

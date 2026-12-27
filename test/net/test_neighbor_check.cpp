// NeighborCheck: the check of how long a station sends to a hardware address an ARP packet named.
//
// The frames are built here, octet by octet from RFC 826's packet over Ethernet - nothing of the stack and nothing
// of the check is asked what an ARP packet looks like. The bounds are RFC 4861 section 10's: REACHABLE_TIME 30 s,
// DELAY_FIRST_PROBE_TIME 5 s, MAX_UNICAST_SOLICIT 3, RETRANS_TIMER 1 s; without the detection an entry lives 60 s
// (RFC 1122 section 2.3.2.1: "on the order of a minute"). One second of slack each.

#include "NeighborCheck.hpp"

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <string>
#include <vector>

using namespace std::chrono_literals;
using WireCheck::Mac;
using WireCheck::NeighborCheck;

namespace {

int failures = 0;
int checks   = 0;

void check(bool               ok,
           std::string const& what) {
    ++checks;
    std::printf("  %-100s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

using Bytes = std::vector<std::byte>;

constexpr Mac station{0x02, 0x00, 0x00, 0x00, 0x00, 0x01};
constexpr Mac host{0x02, 0x00, 0x00, 0x00, 0x00, 0x10};
constexpr Mac flipped{0x02, 0x00, 0x00, 0x08, 0x00, 0x10};   // `host` with one bit flipped
constexpr Mac other{0x02, 0x00, 0x00, 0x00, 0x00, 0x77};

constexpr NeighborCheck::Bounds detection{.detection         = true,
                                          .reachableTime     = 30s,
                                          .delayFirstProbe   = 5s,
                                          .maxUnicastSolicit = 3,
                                          .retransTimer      = 1s,
                                          .lifetime          = 60s};

constexpr NeighborCheck::Bounds lifetimeOnly{.detection         = false,
                                             .reachableTime     = 30s,
                                             .delayFirstProbe   = 5s,
                                             .maxUnicastSolicit = 3,
                                             .retransTimer      = 1s,
                                             .lifetime          = 60s};

void put(Bytes&      frame,
         std::size_t at,
         Mac const&  mac) {
    for(std::size_t i = 0; i < mac.size(); ++i) { frame[at + i] = std::byte{mac[i]}; }
}

void put16(Bytes&        frame,
           std::size_t   at,
           std::uint16_t value) {
    frame[at]     = std::byte{static_cast<std::uint8_t>(value >> 8)};
    frame[at + 1] = std::byte{static_cast<std::uint8_t>(value & 0xff)};
}

// What one octet or field of the ARP packet is changed to, to see that the check reads it.
struct Field {
    std::size_t   at;
    std::uint16_t value;
    bool          wide;
};

// An ARP reply (RFC 826: hardware type 1, protocol 0x0800, lengths 6 and 4, operation 2) over Ethernet, sent by
// `sender` (the Ethernet source too) to the station: "192.0.2.102 is at `sender`".
[[nodiscard]] Bytes arpReply(Mac const&                  sender,
                             std::optional<Field> const& changed = std::nullopt) {
    Bytes frame(14 + 28);
    put(frame, 0, station);
    put(frame, 6, host);
    put16(frame, 12, 0x0806);
    put16(frame, 14, 1);
    put16(frame, 16, 0x0800);
    frame[18] = std::byte{6};
    frame[19] = std::byte{4};
    put16(frame, 20, 2);
    put(frame, 22, sender);
    frame[28] = std::byte{192};
    frame[30] = std::byte{2};
    frame[31] = std::byte{102};
    put(frame, 32, station);
    frame[38] = std::byte{192};
    frame[40] = std::byte{2};
    frame[41] = std::byte{1};
    if(changed) {
        if(changed->wide) {
            put16(frame, changed->at, changed->value);
        } else {
            frame[changed->at] = std::byte{static_cast<std::uint8_t>(changed->value)};
        }
    }
    return frame;
}

// A frame the station sends to `to` (what it carries is not judged).
[[nodiscard]] Bytes frameTo(Mac const& to) {
    Bytes frame(60);
    put(frame, 0, to);
    put(frame, 6, station);
    put16(frame, 12, 0x0800);
    return frame;
}

[[nodiscard]] bool fine(NeighborCheck&            neighbors,
                        Mac const&                to,
                        std::chrono::milliseconds at) {
    return !neighbors.sent(frameTo(to), at).has_value();
}

[[nodiscard]] NeighborCheck watching(NeighborCheck::Bounds const& bounds) {
    NeighborCheck neighbors{bounds};
    neighbors.station(station);
    neighbors.station(host);
    return neighbors;
}

void testNothingNamedNothingJudged() {
    std::printf("an address no ARP packet named\n");
    auto neighbors = watching(detection);
    neighbors.received(arpReply(flipped), 0ms);
    check(fine(neighbors, other, 500s), "frames to it are not judged, however late");
}

// RFC 4861 section 7.3.3, for ARP too: REACHABLE for ReachableTime after the answer; the first frame after that
// arms DELAY_FIRST_PROBE_TIME; then MAX_UNICAST_SOLICIT probes RetransTimer apart; then the entry is deleted.
void testWithTheDetection() {
    std::printf("with unreachability detection\n");
    {
        auto neighbors = watching(detection);
        neighbors.received(arpReply(flipped), 0ms);
        check(fine(neighbors, flipped, 0ms) && fine(neighbors, flipped, 29999ms),
              "frames to the address an answer named, for ReachableTime after it");
        check(fine(neighbors, flipped, 30s),
              "the first one at ReachableTime starts the probing: DELAY, three probes and a "
              "second's slack");
        check(fine(neighbors, flipped, 35s) && fine(neighbors, flipped, 39s),
              "frames go on meanwhile, up to 5 + 3 x 1 + 1 s after it, that one included");
        auto const late = neighbors.sent(frameTo(flipped), 39001ms);
        check(late.has_value() && late->contains("RFC 4861 section 7.3.3"),
              "a millisecond later the frame is a finding, and says by which rule");
    }
    {
        auto neighbors = watching(detection);
        neighbors.received(arpReply(flipped), 0ms);
        check(fine(neighbors, flipped, 45s) && fine(neighbors, flipped, 53s)
                && fine(neighbors, flipped, 54s),
              "an address unused for a while: the probing counts from the first frame after "
              "ReachableTime");
        check(!fine(neighbors, flipped, 54001ms),
              "not from the next one, nor from ReachableTime itself");
    }
    {
        auto neighbors = watching(detection);
        neighbors.received(arpReply(flipped), 0ms);
        check(fine(neighbors, flipped, 31s), "precondition: the probing started at 31 s");
        neighbors.received(arpReply(flipped), 35s);
        check(fine(neighbors, flipped, 64s) && fine(neighbors, flipped, 70s)
                && fine(neighbors, flipped, 74s),
              "named again at 35 s: reachable until 65 s, and the probing starts anew with the "
              "frame at 70 s");
        check(!fine(neighbors, flipped, 79001ms), "and ends 9 s after that frame");
    }
}

// RFC 1122 section 2.3.2.1: without the detection the entry ends with its lifetime, whatever is sent.
void testWithoutTheDetection() {
    std::printf("without unreachability detection\n");
    auto neighbors = watching(lifetimeOnly);
    neighbors.received(arpReply(flipped), 0ms);
    check(fine(neighbors, flipped, 31s) && fine(neighbors, flipped, 45s)
            && fine(neighbors, flipped, 61s),
          "frames to the address an answer named, for the entry's lifetime and a second's slack");
    auto const late = neighbors.sent(frameTo(flipped), 61001ms);
    check(late.has_value() && late->contains("RFC 1122 section 2.3.2.1"),
          "a millisecond later the frame is a finding, and says by which rule");
    neighbors.received(arpReply(flipped), 70s);
    check(fine(neighbors, flipped, 131s), "named again: the lifetime counts from then");
}

void testAStationsAddressIsNotJudged() {
    std::printf("a station's own address\n");
    auto neighbors = watching(lifetimeOnly);
    neighbors.received(arpReply(host), 0ms);
    check(fine(neighbors, host, 500s),
          "an ARP packet naming a station: frames to it are never judged");
}

// RFC 826: only an Ethernet frame of type 0x0806 that carries hardware type 1 (Ethernet), protocol type 0x0800,
// address lengths 6 and 4 has its sender hardware address at octet 8 of the packet. Each field alone.
void testWhatIsAnArpPacket() {
    std::printf("what is read as an ARP packet\n");

    struct Case {
        char const*          what;
        std::optional<Field> changed;
    };

    std::array const cases{
      Case{         "an EtherType other than ARP's", Field{.at = 12, .value = 0x0800, .wide = true}},
      Case{   "a hardware type other than Ethernet",      Field{.at = 14, .value = 6, .wide = true}},
      Case{            "a protocol other than IPv4", Field{.at = 16, .value = 0x86dd, .wide = true}},
      Case{"a hardware address length other than 6",     Field{.at = 18, .value = 8, .wide = false}},
      Case{"a protocol address length other than 4",    Field{.at = 19, .value = 16, .wide = false}},
    };
    for(auto const& one : cases) {
        auto neighbors = watching(lifetimeOnly);
        neighbors.received(arpReply(flipped, one.changed), 0ms);
        check(fine(neighbors, flipped, 500s), std::string{one.what} + ": names nothing");
    }
    auto  neighbors = watching(lifetimeOnly);
    Bytes cut       = arpReply(flipped);
    cut.pop_back();
    neighbors.received(cut, 0ms);
    check(fine(neighbors, flipped, 500s), "a packet an octet short of 28: names nothing");
    neighbors.received(arpReply(flipped), 0ms);
    check(!fine(neighbors, flipped, 500s), "the control: the whole packet names its sender");
}

}   // namespace

int main() {
    std::printf("NeighborCheck\n");
    testNothingNamedNothingJudged();
    testWithTheDetection();
    testWithoutTheDetection();
    testAStationsAddressIsNotJudged();
    testWhatIsAnArpPacket();

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

// What net_bridge (test/net_live) is made of, without a network and without the real clock: the text of a bad wire's
// settings (ImpairmentText.hpp), and the simulation's wire between two descriptors that are somebody else's
// (SimWire.hpp, adoptPort); the kinds of frame a wire may keep its impairment to (FrameKind.hpp, SimWire::select),
// the capture of every frame offered with its fate (SimWire::captureOffered, PcapNgFile.hpp), and the faults of a
// broken station (NodeFault.hpp).
//
// The expected values of the text are what its words mean - one in a hundred is 10 000 in a million, ten megabits
// a second is 800 ns a byte - not what the parser's code computes. The frames are built here from the header layouts
// of RFC 791 section 3.1 and RFC 9293 section 3.1, and the capture is read back from draft-ietf-opsawg-pcapng-05
// (sections 3.1, 3.5, 4.1-4.3), not from the writer's code.

#include "FrameKind.hpp"
#include "ImpairmentText.hpp"
#include "NodeFault.hpp"
#include "SimWire.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <initializer_list>
#include <iterator>
#include <optional>
#include <ranges>
#include <span>
#include <string>
#include <string_view>
#include <sys/socket.h>
#include <unistd.h>
#include <vector>

using namespace NetSim;
using namespace std::chrono_literals;

namespace {

int failures = 0;
int checks   = 0;

void check(bool               ok,
           std::string const& what) {
    ++checks;
    std::printf("  %-100s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

// ---- the text ------------------------------------------------------------------------------------------------------

void testEverySettingHasItsWord() {
    std::printf("the text of a wire's settings\n");
    {
        auto const spec = parseImpairment("");
        check(spec && spec->loss == Chance::never() && spec->delay == 0us && spec->byteTime == 0ns
                && spec->queueFrames == 0 && spec->largestFrame == 0,
              "no text: a wire that changes nothing");
    }
    {
        auto const spec = parseImpairment("loss=1%,corrupt=0.5%,dup=2%,reorder=10%");
        check(spec && spec->loss.millionths == 10'000, "loss=1%: one frame in a hundred");
        check(spec && spec->corrupt.millionths == 5'000, "corrupt=0.5%: one in two hundred");
        check(spec && spec->duplicate.millionths == 20'000, "dup=2%: two in a hundred");
        check(spec && spec->reorder.millionths == 100'000, "reorder=10%: one in ten");
    }
    {
        auto const spec = parseImpairment("loss=0.25%");
        check(spec && spec->loss.millionths == 2'500,
              "loss=0.25%: two places are hundredths of a percent");
        auto const whole = parseImpairment("loss=100%");
        check(whole && whole->loss == Chance::always(), "loss=100%: every frame");
    }
    {
        auto const spec = parseImpairment("hold=3ms,delay=20ms,jitter=500us");
        check(spec && spec->reorderHold == 3ms, "hold=3ms: what a reordered frame is held back by");
        check(spec && spec->delay == 20ms, "delay=20ms: every frame");
        check(spec && spec->jitter == 500us, "jitter=500us: microseconds are microseconds");
    }
    {
        auto const spec = parseImpairment("rate=10mbit,queue=32,largest=1294");
        check(spec && spec->byteTime == 800ns, "rate=10mbit: a byte takes 800 ns");
        check(spec && spec->queueFrames == 32, "queue=32: frames that may wait");
        check(spec && spec->largestFrame == 1294, "largest=1294: octets of the longest frame");
    }
    {
        // The order is nobody's business, and one setting leaves the others alone.
        auto const one   = parseImpairment("delay=20ms,loss=1%");
        auto const other = parseImpairment("loss=1%,delay=20ms");
        check(one && other && one->loss == other->loss && one->delay == other->delay
                && one->corrupt == Chance::never() && one->jitter == 0us,
              "any order; what is not named stays off");
    }
}

void testATextThatSaysAnythingElseIsRefused() {
    std::printf("a text that is not a wire\n");
    for(std::string_view const text :
        {"loss",              // no value
         "loss=",             // an empty one
         "loss=1",            // a chance without its unit
         "loss=1.234%",       // three places
         "loss=1.%",          // a point and nothing behind it
         "loss=x%",           // no number
         "delay=20",          // a time without its unit
         "delay=20s",         // a unit that is not one of the two
         "delay=20ms5",       // something behind the unit
         "rate=0mbit",        // a wire that carries nothing is asked for with loss
         "rate=10",           // a rate without its unit
         "queue=32frames",    // a count with one
         "speed=3",           // a word that is none
         "loss=1%,,dup=1%",   // nothing between two commas
         "loss=1% "})         // a blank
    {
        check(!parseImpairment(text), "'" + std::string{text} + "' is refused");
    }
}

// ---- the wire between two descriptors ------------------------------------------------------------------------------

// A clock of the test's own: the wire takes its time from the caller.
struct WireClock {
    using duration   = std::chrono::microseconds;
    using time_point = std::chrono::time_point<WireClock, duration>;
};

[[nodiscard]] WireClock::time_point at(std::chrono::microseconds since) {
    return WireClock::time_point{since};
}

// A device, as far as the wire can tell: a pair of descriptors that keep frame boundaries. The wire gets `ours`
// to adopt; the test is the station at `theirs`.
struct Device {
    std::array<int, 2> ends{-1, -1};

    Device() {
        (void)::socketpair(AF_UNIX, SOCK_SEQPACKET | SOCK_NONBLOCK | SOCK_CLOEXEC, 0, ends.data());
    }

    Device(Device const&)            = delete;
    Device& operator=(Device const&) = delete;

    ~Device() {
        for(int const end : ends) {
            if(end >= 0) { (void)::close(end); }
        }
    }

    [[nodiscard]] int ours() const { return ends[0]; }

    [[nodiscard]] bool send(std::vector<std::byte> const& frame) const {
        return ::write(ends[1], frame.data(), frame.size()) == static_cast<ssize_t>(frame.size());
    }

    // Every frame that has arrived, in order.
    [[nodiscard]] std::vector<std::vector<std::byte>> arrived() const {
        std::vector<std::vector<std::byte>> frames;
        std::array<std::byte, 2048>         buffer{};
        for(;;) {
            auto const count = ::read(ends[1], buffer.data(), buffer.size());
            if(count <= 0) { break; }
            frames.emplace_back(buffer.begin(), buffer.begin() + count);
        }
        return frames;
    }
};

[[nodiscard]] std::vector<std::byte> frameOf(std::size_t  size,
                                             std::uint8_t fill) {
    return std::vector<std::byte>(size, std::byte{fill});
}

void testTwoDevicesAreJoined() {
    std::printf("a wire between two descriptors that are somebody else's\n");
    Device a;
    Device b;
    {
        Wire<WireClock> wire{1};
        auto const      portA = wire.adoptPort(a.ours());
        auto const      portB = wire.adoptPort(b.ours());

        auto const first  = frameOf(60, 0x11);
        auto const second = frameOf(1514, 0x22);
        check(a.send(first) && a.send(second), "precondition: a sends two frames");
        wire.pass(at(0us));
        auto const atB = b.arrived();
        check(atB.size() == 2 && atB[0] == first && atB[1] == second,
              "what a sends arrives at b: whole, unchanged, in order");
        check(a.arrived().empty(), "and does not come back to a");

        auto const back = frameOf(100, 0x33);
        check(b.send(back), "precondition: b sends one");
        wire.pass(at(1us));
        auto const atA = a.arrived();
        check(atA.size() == 1 && atA[0] == back && b.arrived().empty(),
              "what b sends arrives at a, and only there");
        check(wire.tally(portA).sent == 2 && wire.tally(portB).received == 2
                && wire.tally(portB).sent == 1 && wire.tally(portA).received == 1,
              "each end's frames are counted");

        // Each direction has its own wire: what is asked of a's frames leaves b's alone.
        wire.impair(portA, ImpairmentSpec{.loss = Chance::always()});
        check(a.send(first) && b.send(back), "precondition: one frame each way");
        wire.pass(at(2us));
        check(b.arrived().empty() && wire.impairment(portA).lost == 1,
              "a's wire loses everything: nothing at b, one lost");
        check(a.arrived().size() == 1 && wire.impairment(portB).lost == 0,
              "b's frame arrives as before");

        // And time is the caller's: a frame that takes 20 ms is not there before.
        wire.impair(portA, ImpairmentSpec{.delay = 20ms});
        check(a.send(first), "precondition: a sends one more");
        wire.pass(at(1000us));
        check(b.arrived().empty() && !wire.quiet(), "20 ms of delay: under way, not there yet");
        wire.pass(at(1000us + 19'999us));
        check(b.arrived().empty(), "nor a microsecond before its time");
        wire.pass(at(1000us + 20ms));
        check(b.arrived().size() == 1 && wire.quiet(),
              "there when the 20 ms are over, and the wire is quiet again");
    }
    // The descriptors were lent, not given: they outlive the wire.
    auto const after = frameOf(64, 0x44);
    check(::write(a.ours(), after.data(), after.size()) == static_cast<ssize_t>(after.size())
            && ::write(b.ours(), after.data(), after.size()) == static_cast<ssize_t>(after.size()),
          "the wire is gone and both descriptors are still open");
}

// What the wire did not hand on as it was sent, it tells (Wire::onSpoiled): each frame once, as the station sent it.
void testTheWireTellsWhatItSpoiled() {
    std::printf("the frames a wire spoils, told\n");
    Device                 a;
    Device                 b;
    Wire<WireClock>        wire{1};
    auto const             portA = wire.adoptPort(a.ours());
    std::vector<std::byte> told;
    std::size_t            lost    = 0;
    std::size_t            damaged = 0;
    wire.onSpoiled([&](std::span<std::byte const> frame, bool flipped) {
        told.assign(frame.begin(), frame.end());
        ++(flipped ? damaged : lost);
    });
    (void)wire.adoptPort(b.ours());
    auto const frame = frameOf(60, 0x55);

    check(a.send(frame), "precondition: a sends one");
    wire.pass(at(0us));
    check(b.arrived().size() == 1 && lost + damaged == 0,
          "a frame handed on as it was sent: nothing told");

    wire.impair(portA, ImpairmentSpec{.duplicate = Chance::always(), .reorder = Chance::always()});
    check(a.send(frame), "precondition: and another");
    wire.pass(at(10us));
    wire.pass(at(10ms));
    check(b.arrived().size() == 2 && lost + damaged == 0, "nor one handed on twice, and late");

    wire.impair(portA, ImpairmentSpec{.loss = Chance::always()});
    check(a.send(frame), "precondition: and another");
    wire.pass(at(20ms));
    check(b.arrived().empty() && lost == 1 && damaged == 0 && told == frame,
          "a lost frame: told, as it was sent");

    wire.impair(portA, ImpairmentSpec{.corrupt = Chance::always()});
    check(a.send(frame), "precondition: and another");
    wire.pass(at(30ms));
    auto const flipped = b.arrived();
    check(flipped.size() == 1 && flipped[0] != frame && lost == 1 && damaged == 1 && told == frame,
          "a damaged one: told as damaged, with the bytes it was sent with");

    wire.impair(portA, ImpairmentSpec{.largestFrame = 59});
    check(a.send(frame), "precondition: and another");
    wire.pass(at(40ms));
    check(b.arrived().empty() && lost == 2 && damaged == 1, "one too large for the wire: told");

    told.clear();
    wire.impair(portA, ImpairmentSpec{.byteTime = 1us, .queueFrames = 1});
    auto const second = frameOf(60, 0x66);
    check(a.send(frame) && a.send(second), "precondition: two at once");
    wire.pass(at(50ms));
    wire.pass(at(60ms));
    check(b.arrived().size() == 1 && lost == 3 && damaged == 1 && told == second,
          "one dropped from a full queue: told, the one that did not fit");
}

// ---- the kinds of frame --------------------------------------------------------------------------------------------

// An Ethernet frame with an IPv4 header (RFC 791 section 3.1: version 4, IHL 5, total length, TTL, protocol 6) and a
// TCP header of 20 octets (RFC 9293 section 3.1: ports, sequence and acknowledgement number, data offset 5, the flags
// in octet 13 - FIN 0x01, SYN 0x02, RST 0x04, ACK 0x10 - and the window in octets 14-15), with `data` octets. The
// checksums are left at zero: what is classified is the header, not whether a stack would take it.
struct Segment {
    std::uint16_t sourcePort{40000};
    std::uint16_t destinationPort{8081};
    std::uint32_t seq{1000};
    std::uint32_t ack{5000};
    std::uint8_t  flags{0x10};
    std::uint16_t window{4096};
    std::size_t   data{0};
};

[[nodiscard]] std::vector<std::byte> tcpFrame(Segment const& segment) {
    std::size_t const      total = 20 + 20 + segment.data;
    std::vector<std::byte> frame(14 + total, std::byte{0});
    auto const             put8
      = [&](std::size_t at, unsigned value) { frame[at] = static_cast<std::byte>(value & 0xffU); };
    auto const put16 = [&](std::size_t at, unsigned value) {
        put8(at, value >> 8U);
        put8(at + 1, value);
    };
    auto const put32 = [&](std::size_t at, std::uint32_t value) {
        put16(at, value >> 16U);
        put16(at + 2, value & 0xffffU);
    };
    put16(12, 0x0800);   // EtherType IPv4
    put8(14, 0x45);      // version 4, IHL 5
    put16(14 + 2, static_cast<unsigned>(total));
    put8(14 + 8, 64);             // TTL
    put8(14 + 9, 6);              // TCP
    put32(14 + 12, 0xc0000201);   // 192.0.2.1
    put32(14 + 16, 0xc0000202);   // 192.0.2.2
    std::size_t const tcp = 14 + 20;
    put16(tcp, segment.sourcePort);
    put16(tcp + 2, segment.destinationPort);
    put32(tcp + 4, segment.seq);
    put32(tcp + 8, segment.ack);
    put8(tcp + 12, 5U << 4U);
    put8(tcp + 13, segment.flags);
    put16(tcp + 14, segment.window);
    return frame;
}

// An ARP request (RFC 826): EtherType 0x0806, no TCP in it.
[[nodiscard]] std::vector<std::byte> arpFrame() {
    std::vector<std::byte> frame(60, std::byte{0});
    frame[12] = std::byte{0x08};
    frame[13] = std::byte{0x06};
    return frame;
}

void testTheKindsAreNamed() {
    std::printf("the names of the kinds of frame\n");
    auto const kinds = parseFrameKinds("window-update,ack");
    check(kinds && kinds->has(FrameKind::windowUpdate) && kinds->has(FrameKind::ack)
            && !kinds->has(FrameKind::data) && !kinds->has(FrameKind::dupAck),
          "'window-update,ack': those two, no other");
    FrameKinds update{};
    update.add(FrameKind::windowUpdate);
    check(kinds && update.meets(*kinds),
          "a frame of one of the kinds selected meets the selection: any of them, not all");
    auto const all = parseFrameKinds("syn,fin,rst,data,ack,dup-ack,window-update,tcp,other");
    check(all && all->bits == 0x1ff, "every one of the nine words is a kind of its own");
    for(std::string_view const text :
        {"", "window", "ack,", ",ack", "ack,,data", "ACK", "ack data"})
    {
        check(!parseFrameKinds(text), "'" + std::string{text} + "' is refused");
    }
}

void testEachFrameIsOfItsKinds() {
    std::printf("what kind a frame is\n");
    FrameClassifier sender;
    auto const      kindsOf = [&](Segment const& segment) { return sender.of(tcpFrame(segment)); };
    auto const      is      = [](FrameKinds kinds, std::initializer_list<FrameKind> expected) {
        FrameKinds wanted{};
        for(auto const kind : expected) { wanted.add(kind); }
        return kinds == wanted;
    };

    check(is(sender.of(arpFrame()), {FrameKind::other}), "an ARP request: other, and no TCP kind");
    check(is(kindsOf({.flags = 0x02, .data = 0}), {FrameKind::tcp, FrameKind::syn}),
          "a SYN: tcp, syn");
    check(is(kindsOf({.flags = 0x18, .data = 100}), {FrameKind::tcp, FrameKind::data}),
          "a segment with 100 octets (ACK, PSH): tcp, data - no acknowledgement alone");
    check(is(kindsOf({.ack = 5000, .window = 4096}),
             {FrameKind::tcp, FrameKind::ack, FrameKind::dupAck}),
          "a pure ACK with the number and the window of the segment before: a duplicate (RFC 5681 "
          "section 2)");
    check(is(kindsOf({.ack = 5000, .window = 0}),
             {FrameKind::tcp, FrameKind::ack, FrameKind::windowUpdate}),
          "the same number, another window: a window update (its window shut)");
    check(is(kindsOf({.ack = 5000, .window = 8192}),
             {FrameKind::tcp, FrameKind::ack, FrameKind::windowUpdate}),
          "and again: the update that reopens it");
    check(is(kindsOf({.ack = 6000, .window = 8192}), {FrameKind::tcp, FrameKind::ack}),
          "a pure ACK that acknowledges more: an acknowledgement, neither duplicate nor update");
    check(
      is(kindsOf({.ack = 6000, .flags = 0x11, .window = 1024}), {FrameKind::tcp, FrameKind::fin}),
      "a FIN with the same number and another window: a FIN, no pure acknowledgement");
    check(
      is(kindsOf({.ack = 6000, .flags = 0x14, .window = 1024}), {FrameKind::tcp, FrameKind::rst}),
      "a RST with the ACK flag: a RST");
    check(is(kindsOf({.sourcePort = 40001, .ack = 6000, .window = 1024}),
             {FrameKind::tcp, FrameKind::ack}),
          "another connection's first pure ACK: nothing of this one's carried over");
}

// ---- the impairment for some kinds only ----------------------------------------------------------------------------

void testOnlyTheSelectedKindIsSpoiled() {
    std::printf("a wire that loses only the window updates of one direction\n");
    Device          a;
    Device          b;
    Wire<WireClock> wire{7};
    auto const      portA = wire.adoptPort(a.ours());
    auto const      portB = wire.adoptPort(b.ours());
    wire.impair(portA, ImpairmentSpec{.loss = Chance::always()});
    wire.impair(portB, ImpairmentSpec{.loss = Chance::always()});
    auto const updates = parseFrameKinds("window-update");
    check(updates.has_value(), "precondition: 'window-update' is a kind");
    wire.select(portA, updates.value_or(FrameKinds{}));

    std::vector<std::vector<std::byte>> const sent{
      tcpFrame({.ack = 5000, .window = 0}),   // the first of its connection: an ack
      tcpFrame({.flags = 0x18, .data = 200}),
      tcpFrame(
        {.ack = 5000, .window = 4096}),   // a duplicate of the data segment's acknowledgement
      tcpFrame({.ack = 5000, .window = 8192}),   // the update
      arpFrame(),
      tcpFrame({.ack = 5200, .window = 8192})};
    for(auto const& frame : sent) { check(a.send(frame), "precondition: a sends a frame"); }
    wire.pass(at(0us));
    auto const atB = b.arrived();
    check(atB.size() == 5 && wire.impairment(portA).lost == 1,
          "a loses every frame it is told to - of the six, only the window update; five arrive");
    check(atB.size() == 5 && atB[0] == sent[0] && atB[1] == sent[1] && atB[2] == sent[2]
            && atB[3] == sent[4] && atB[4] == sent[5],
          "the five are the others, whole and in order");

    check(b.send(tcpFrame({.ack = 5000, .window = 4096})), "precondition: b sends a frame");
    wire.pass(at(1us));
    check(a.arrived().empty() && wire.impairment(portB).lost == 1,
          "b's wire has no selection: it loses everything");

    // Nothing selected again: every frame is a's to lose.
    wire.select(portA, FrameKinds{});
    check(a.send(sent[1]), "precondition: a sends data");
    wire.pass(at(2us));
    check(b.arrived().empty() && wire.impairment(portA).lost == 2,
          "the selection taken off: data is lost too");
}

// Six values are drawn for every frame, selected or not (Impairment::offer): leaving frames out changes their fate
// and no other frame's.
void testASelectionDrawsWhatTheWireDraws() {
    std::printf("a selection changes the fate of what it leaves out, and of nothing else\n");
    std::vector<std::vector<std::byte>> frames;
    for(std::uint32_t i = 0; i < 64; ++i) {
        // Data and a window update by turns: the updates are the selected kind.
        frames.push_back(tcpFrame({.seq = 1000 + i * 100, .flags = 0x18, .data = 100}));
        frames.push_back(
          tcpFrame({.ack = 5000, .window = static_cast<std::uint16_t>(100 + (i % 2))}));
    }
    auto const run = [&](std::optional<FrameKinds> kinds) {
        Device          a;
        Device          b;
        Wire<WireClock> wire{11};
        auto const      portA = wire.adoptPort(a.ours());
        (void)wire.adoptPort(b.ours());
        wire.impair(portA,
                    ImpairmentSpec{.loss = Chance::percent(50), .corrupt = Chance::percent(20)});
        if(kinds) { wire.select(portA, *kinds); }
        std::string fates;
        for(auto const& frame : frames) {
            auto const before = wire.impairment(portA);
            (void)a.send(frame);
            wire.pass(at(0us));
            auto const& after = wire.impairment(portA);
            fates += after.lost != before.lost           ? 'x'
                   : after.corrupted != before.corrupted ? 'c'
                                                         : '.';
        }
        return fates;
    };
    auto const plain   = run(std::nullopt);
    auto const updates = run(parseFrameKinds("window-update"));
    auto const every   = run(parseFrameKinds("tcp"));
    check(plain == every,
          "a selection of every kind: the same fate for every frame as no selection");
    bool othersClean = true;
    bool sameUpdates = true;
    for(std::size_t i = 0; i < frames.size(); ++i) {
        if(i % 2 == 0) {
            othersClean = othersClean && updates[i] == '.';
        } else {
            sameUpdates = sameUpdates && updates[i] == plain[i];
        }
    }
    check(plain.contains('x') && plain.contains('c'),
          "precondition: the wire loses and damages some of the 128");
    check(othersClean, "only the updates selected: every data frame passes unharmed");
    check(sameUpdates,
          "and every update meets the fate it met without the selection - the same draws for each");
}

// ---- every frame offered, with its fate ----------------------------------------------------------------------------

// A pcapng file read back by the draft's layout: the blocks of a section in this machine's byte order.
struct Read {
    std::uint32_t                       byteOrderMagic{};
    std::uint16_t                       major{};
    std::vector<std::string>            interfaceNames;
    std::vector<std::uint16_t>          linkTypes;
    std::vector<std::uint32_t>          packetInterfaces;
    std::vector<std::vector<std::byte>> packets;
    std::vector<std::string>            comments;
    std::vector<std::uint64_t>          stamps;
    bool                                whole{true};
};

[[nodiscard]] Read readPcapNg(std::string const& path) {
    std::ifstream          in{path, std::ios::binary};
    std::vector<std::byte> file;
    for(auto it = std::istreambuf_iterator<char>{in}; it != std::istreambuf_iterator<char>{}; ++it)
    {
        file.push_back(static_cast<std::byte>(*it));
    }
    Read       read;
    auto const u16 = [&](std::size_t at) {
        std::uint16_t value{};
        std::memcpy(&value, file.data() + at, sizeof(value));
        return value;
    };
    auto const u32 = [&](std::size_t at) {
        std::uint32_t value{};
        std::memcpy(&value, file.data() + at, sizeof(value));
        return value;
    };
    // Section 3.5: type, length, the value padded to 32 bits, until opt_endofopt.
    auto const optionText
      = [&](std::size_t at, std::size_t end, std::uint16_t wanted) -> std::string {
        while(at + 4 <= end) {
            auto const type   = u16(at);
            auto const length = u16(at + 2);
            if(type == 0) { break; }
            if(type == wanted) {
                std::string text;
                for(std::size_t i = 0; i < length; ++i) {
                    text += static_cast<char>(std::to_integer<unsigned char>(file[at + 4 + i]));
                }
                return text;
            }
            at += 4 + ((length + 3U) & ~3U);
        }
        return {};
    };
    std::size_t at = 0;
    while(at + 12 <= file.size()) {
        auto const type  = u32(at);
        auto const total = u32(at + 4);
        if(total < 12 || total % 4 != 0 || at + total > file.size() || u32(at + total - 4) != total)
        {
            read.whole = false;
            break;
        }
        std::size_t const end = at + total - 4;
        if(type == 0x0A0D0D0A) {   // 4.1
            read.byteOrderMagic = u32(at + 8);
            read.major          = u16(at + 12);
        } else if(type == 1) {   // 4.2: link type, reserved, snap length, options
            read.linkTypes.push_back(u16(at + 8));
            read.interfaceNames.push_back(optionText(at + 16, end, 2));
        } else if(type == 6) {   // 4.3
            read.packetInterfaces.push_back(u32(at + 8));
            read.stamps.push_back((std::uint64_t{u32(at + 12)} << 32U) | u32(at + 16));
            auto const captured = u32(at + 20);
            read.packets.emplace_back(file.begin() + static_cast<std::ptrdiff_t>(at + 28),
                                      file.begin()
                                        + static_cast<std::ptrdiff_t>(at + 28 + captured));
            read.comments.push_back(optionText(at + 28 + ((captured + 3U) & ~3U), end, 1));
        }
        at += total;
    }
    read.whole = read.whole && at == file.size();
    return read;
}

void testEveryOfferedFrameIsCaptured() {
    std::printf("a capture of every frame offered, with its fate\n");
    // A segment to 02:00:00:00:00:0b, an address no port sends from and an ARP packet named (a bit flipped in an ARP
    // answer's), and one to 02:00:00:00:00:0c, which nothing named.
    auto toNobody   = tcpFrame({.flags = 0x18, .data = 10});
    toNobody[0]     = std::byte{0x02};
    toNobody[5]     = std::byte{0x0b};
    auto toUnnamed  = toNobody;
    toUnnamed[5]    = std::byte{0x0c};
    auto toEveryone = tcpFrame({.flags = 0x18, .data = 10});
    std::fill_n(toEveryone.begin(), 6, std::byte{0xff});
    // As an ARP reply (RFC 826 over Ethernet and IPv4) whose sender hardware address is 02:00:00:00:00:0b.
    std::ranges::copy(std::array{std::byte{0x08},
                                 std::byte{0x06},
                                 std::byte{0x00},
                                 std::byte{0x01},
                                 std::byte{0x08},
                                 std::byte{0x00},
                                 std::byte{0x06},
                                 std::byte{0x04},
                                 std::byte{0x00},
                                 std::byte{0x02},
                                 std::byte{0x02},
                                 std::byte{0x00},
                                 std::byte{0x00},
                                 std::byte{0x00},
                                 std::byte{0x00},
                                 std::byte{0x0b}},
                      toEveryone.begin() + 12);
    std::string path
      = (std::filesystem::temp_directory_path() / "test_wire_bridge_offered_XXXXXX").string();
    int const descriptor = ::mkstemp(path.data());
    check(descriptor >= 0, "precondition: a file to write to");
    (void)::close(descriptor);
    Device a;
    Device b;
    {
        Wire<WireClock>                       wire{3};
        auto const                            portA = wire.adoptPort(a.ours());
        auto const                            portB = wire.adoptPort(b.ours());
        std::array<std::string_view, 2> const names{"a", "b"};
        check(wire.captureOffered(path.c_str(), names), "precondition: the capture is open");

        auto const data = tcpFrame({.flags = 0x18, .data = 10});
        // b's first frame, to every station: from now on its address (the source of a frame it sent, here
        // 00:00:00:00:00:00, as a's) is somebody's, and a's frames to it reach a port; and 02:00:00:00:00:0b is
        // an address ARP named.
        (void)b.send(toEveryone);
        wire.pass(at(0us));
        (void)a.send(data);   // passes
        wire.pass(at(1us));
        wire.impair(portA, ImpairmentSpec{.loss = Chance::always()});
        (void)a.send(data);   // lost
        wire.pass(at(2us));
        wire.impair(portA,
                    ImpairmentSpec{.corrupt = Chance::always(), .duplicate = Chance::always()});
        (void)a.send(data);   // damaged and doubled
        wire.pass(at(3us));
        wire.impair(portA, ImpairmentSpec{.reorder = Chance::always(), .reorderHold = 1ms});
        (void)a.send(data);   // held back
        wire.pass(at(4us));
        wire.impair(portA, ImpairmentSpec{.loss = Chance::always()});
        wire.select(portA, parseFrameKinds("window-update").value_or(FrameKinds{}));
        (void)a.send(data);   // not of the kind: passes
        wire.pass(at(5us));
        wire.impair(portB, ImpairmentSpec{.largestFrame = 40});
        (void)b.send(data);   // too long for b's wire
        wire.pass(at(6us));
        wire.impair(portA, ImpairmentSpec{});
        wire.select(portA, FrameKinds{});
        (void)a.send(
          toNobody);   // to an address ARP named and no other port sent from: taken by none
        wire.pass(at(7us));
        (void)a.send(toUnnamed);   // to one nothing named: a's own doing, nothing the wire did
        wire.pass(at(8us));
        wire.pass(at(2ms));
        wire.flush();
    }
    auto const read = readPcapNg(path);
    (void)std::remove(path.c_str());
    check(read.whole && read.byteOrderMagic == 0x1A2B3C4D && read.major == 1,
          "the file is a section of whole blocks: byte-order magic 0x1A2B3C4D, version 1");
    check(read.interfaceNames == std::vector<std::string>{"a", "b"}
            && read.linkTypes == std::vector<std::uint16_t>{1, 1},
          "one interface per port, named as given, link type 1 (Ethernet)");
    check(read.packets.size() == 9,
          "nine frames offered, nine in the capture - the lost and the too long among them");
    check(read.packetInterfaces == std::vector<std::uint32_t>{1, 0, 0, 0, 0, 0, 1, 0, 0},
          "each under the port that sent it");
    auto const data = tcpFrame({.flags = 0x18, .data = 10});
    check(read.packets.size() == 9 && read.packets.front() == toEveryone
            && std::ranges::all_of(read.packets | std::views::drop(1) | std::views::take(6),
                                   [&](auto const& packet) { return packet == data; })
            && read.packets[7] == toNobody && read.packets.back() == toUnnamed,
          "each as it was sent - the damaged one too, before its bit was flipped");
    check(read.comments
            == std::vector<std::string>{"passed",
                                        "passed",
                                        "dropped",
                                        "corrupted,duplicated",
                                        "delayed",
                                        "passed, unselected",
                                        "too-long",
                                        "misaddressed",
                                        "passed"},
          "each with its fate as its comment: passed, dropped, corrupted and duplicated, delayed, "
          "left out, too long, to nobody's address ARP named; passed to one nothing named");
    check(read.stamps == std::vector<std::uint64_t>{0, 1, 2, 3, 4, 5, 6, 7, 8},
          "at the time it was offered, in microseconds");
}

// ---- a broken station ----------------------------------------------------------------------------------------------

// What a station sends through a fault, and what comes out of it. Its data segments carry 1000 octets and a timestamps
// option (RFC 7323 section 3.2) whose clock stands at 5000000; each acknowledges the segment of 1000 its peer sent
// before it.
struct Broken {
    static constexpr std::uint32_t stamp = 5'000'000;
    static constexpr std::uint32_t echo  = 7'000'000;

    NodeFault     fault;
    std::uint32_t seq{100'000};
    std::uint32_t ack{900'000};

    explicit Broken(std::string_view name) : fault{named(name)} {}

    [[nodiscard]] static NodeFault named(std::string_view name) {
        auto known = NodeFault::named(name);
        if(!known) {
            std::printf("no fault is named %.*s\n", static_cast<int>(name.size()), name.data());
            std::exit(1);
        }
        return std::move(*known);
    }

    // How far back a segment's timestamp lies behind another's; nothing if one has none.
    [[nodiscard]] static std::uint32_t ticksBehind(auto const& late,
                                                   auto const& own) {
        return late.tsVal && own.tsVal ? *own.tsVal - *late.tsVal : 0;
    }

    [[nodiscard]] static std::vector<std::byte> frame(Segment const& segment) {
        Segment more = segment;
        more.data += 12;
        auto bytes = tcpFrame(more);
        // the first twelve octets behind the header become options: NOP NOP, kind 8, length 10, TSval, TSecr
        std::size_t const tcp = 14 + 20;
        bytes[tcp + 12]       = std::byte{8U << 4U};
        std::size_t at        = tcp + 20;
        for(unsigned const octet : {1U, 1U, 8U, 10U}) {
            bytes[at++] = static_cast<std::byte>(octet);
        }
        for(std::uint32_t const value : {stamp, echo}) {
            for(unsigned const shift : {24U, 16U, 8U, 0U}) {
                bytes[at++] = static_cast<std::byte>((value >> shift) & 0xffU);
            }
        }
        (void)FrameRepair::repair(bytes);
        return bytes;
    }

    // The same frame with another TSecr, the last four octets of its options.
    [[nodiscard]] static std::vector<std::byte> echoing(std::vector<std::byte> bytes,
                                                        std::uint32_t          value) {
        std::size_t at = 14 + 20 + 28;
        for(unsigned const shift : {24U, 16U, 8U, 0U}) {
            bytes[at++] = static_cast<std::byte>((value >> shift) & 0xffU);
        }
        (void)FrameRepair::repair(bytes);
        return bytes;
    }

    [[nodiscard]] std::vector<std::vector<std::byte>> out(std::chrono::microseconds now) {
        std::vector<std::vector<std::byte>> frames;
        std::vector<std::byte>              one;
        while(fault.next(now, one)) { frames.push_back(one); }
        return frames;
    }

    [[nodiscard]] std::vector<std::vector<std::byte>> put(std::vector<std::byte> const& bytes,
                                                          std::chrono::microseconds     now = 0us) {
        fault.sends(bytes, now);
        return out(now);
    }

    // The next data segment of the transfer, its peer's segment of 1000 heard before it.
    [[nodiscard]] std::vector<std::byte> next(std::uint8_t flags = 0x18) {
        auto heard = frame({.sourcePort      = 8081,
                            .destinationPort = 40000,
                            .seq             = ack,
                            .ack             = seq,
                            .flags           = 0x18,
                            .data            = 1000});
        // (the peer's end: the addresses the other way round)
        std::swap_ranges(heard.begin() + 26, heard.begin() + 30, heard.begin() + 30);
        fault.hears(heard);
        ack += 1000;
        auto const bytes = frame({.seq = seq, .ack = ack, .flags = flags, .data = 1000});
        seq += 1000;
        return bytes;
    }

    // Segments up to the one the deed falls on: the 66th, with which more than 64 KiB are sent.
    [[nodiscard]] bool halfWay() {
        bool same = true;
        for(int i = 0; i < 65; ++i) {
            auto const bytes = next();
            auto const went  = put(bytes);
            same             = same && went.size() == 1 && went[0] == bytes;
        }
        return same;
    }
};

using WireCheck::FlowCheck;

[[nodiscard]] FlowCheck::Segment read(std::vector<std::byte> const& frame) {
    return FlowCheck::read(frame).value_or(FlowCheck::Segment{});
}

[[nodiscard]] bool allIntact(std::vector<std::vector<std::byte>> const& frames) {
    return std::ranges::all_of(frames, [](auto const& frame) { return FlowCheck::intact(frame); });
}

// What a station that is left alone puts on the wire for one frame: that frame.
[[nodiscard]] std::vector<std::vector<std::byte>> only(std::vector<std::byte> const& frame) {
    std::vector<std::vector<std::byte>> frames;
    frames.push_back(frame);
    return frames;
}

void testTheFaultsHaveNames() {
    std::printf("the faults of a broken station\n");
    std::string const names = NodeFault::names();
    for(auto const word : std::views::split(names, ' ')) {
        std::string const name{std::string_view{word}};
        Broken            station{name};
        bool const        early = station.halfWay();
        auto const        arp   = station.put(arpFrame());
        check(early && arp.size() == 1 && arp[0] == arpFrame() && station.out(1h).empty(),
              name
                + ": the first 65000 octets of a transfer, and an ARP request, as they were sent");
    }
    check(!NodeFault::named("") && !NodeFault::named("reneg") && !NodeFault::named("renege "),
          "a name that is none is refused");
}

// One frame wrong in one place: everything else in it as it was sent.
void testAFrameIsDamagedInOnePlace() {
    std::printf("a broken station's bad checksums and headers\n");
    auto const differing = [](std::vector<std::byte> const& a, std::vector<std::byte> const& b) {
        std::vector<std::size_t> places;
        for(std::size_t i = 0; i < std::min(a.size(), b.size()); ++i) {
            if(a[i] != b[i]) { places.push_back(i); }
        }
        return a.size() == b.size() ? places : std::vector<std::size_t>{9999};
    };

    struct Case {
        std::string_view name;
        std::size_t
          at;   // in the frame: RFC 791 section 3.1 (octets 10-11), RFC 9293 section 3.1 (16-17)
    };

    for(auto const& [name, at] :
        {
          Case{  "ip4-header",      14 + 10},
          Case{"tcp-checksum", 14 + 20 + 16}
    })
    {
        Broken     station{name};
        bool const early = station.halfWay();
        auto const bytes = station.next();
        auto const went  = station.put(bytes);
        check(early && went.size() == 1
                && differing(went[0], bytes) == std::vector<std::size_t>{at},
              std::string{name} + ": that checksum wrong, and nothing else");
        auto const later = station.next();
        check(station.put(later) == only(later) && station.fault.done() == 1,
              std::string{name} + ": once a connection");
    }
    // A datagram of each kind over IPv4 (RFC 768; RFC 792: type 0, an echo reply) and IPv6 (RFC 4443: type 129).
    auto const datagram = [](unsigned protocol, unsigned type, bool v6) {
        std::vector<std::byte> bytes(14 + (v6 ? 40U : 20U) + 20, std::byte{0});
        bytes[12]             = v6 ? std::byte{0x86} : std::byte{0x08};
        bytes[13]             = v6 ? std::byte{0xdd} : std::byte{0x00};
        bytes[14]             = v6 ? std::byte{0x60} : std::byte{0x45};
        bytes[v6 ? 20U : 23U] = static_cast<std::byte>(protocol);
        std::size_t const at  = v6 ? 54 : 34;
        bytes[at]             = static_cast<std::byte>(type);
        if(protocol == 17) { bytes[at + 7] = std::byte{1}; }   // not "no checksum"
        (void)FrameRepair::repair(bytes);
        return bytes;
    };
    for(bool const v6 : {false, true}) {
        std::string const family = v6 ? " (IPv6)" : " (IPv4)";
        std::size_t const at     = v6 ? 54 : 34;
        Broken            udp{"udp-checksum"};
        auto const        one   = datagram(17, 9, v6);
        auto const        wrong = udp.put(one);
        check(wrong.size() == 1 && differing(wrong[0], one) == std::vector<std::size_t>{at + 7}
                && udp.put(one) == only(one),
              "udp-checksum: the first datagram's, not the second's" + family);
        Broken     icmp{"icmp-checksum"};
        auto const reply  = datagram(v6 ? 58 : 1, v6 ? 129 : 0, v6);
        auto const other  = datagram(v6 ? 58 : 1, v6 ? 136 : 3, v6);
        bool const first  = icmp.put(reply) == only(reply) && icmp.put(other) == only(other);
        auto const second = icmp.put(reply);
        check(first && second.size() == 1
                && differing(second[0], reply) == std::vector<std::size_t>{at + 2},
              "icmp-checksum: the second echo reply's, no other message's" + family);
    }
}

// Segments that do not belong into the connection, beside the ones that do.
void testStraySegments() {
    std::printf("a broken station's stray segments\n");
    auto const strays = [](std::string_view name, auto&& is) {
        Broken     station{name};
        bool const early = station.halfWay();
        auto const bytes = station.next();
        auto const went  = station.put(bytes);
        return early && went.size() == 3 && allIntact(went) && went[2] == bytes
            && is(read(went[0]), read(bytes), 0U) && is(read(went[1]), read(bytes), 1U);
    };
    check(strays("syn-again",
                 [](auto const& stray, auto const& own, std::uint32_t) {
                     return stray.syn && !stray.ackFlag && stray.length == 0 && stray.seq == own.seq
                         && stray.sourcePort == own.sourcePort;
                 }),
          "syn-again: a SYN on the open connection, twice (RFC 5961 section 4)");
    check(
      strays("stray-ack",
             [](auto const& stray, auto const& own, std::uint32_t which) {
                 return stray.ackFlag && !stray.syn && stray.length == 0
                     && own.seq - stray.seq == (1U << 20U) + which && stray.tsVal == own.tsVal;
             }),
      "stray-ack: a sequence number a megabyte old, twice and not the same, its timestamp today's");
    check(strays("old-stamp",
                 [](auto const& stray, auto const& own, std::uint32_t which) {
                     return stray.length == 0 && stray.seq == own.seq && stray.ack == own.ack
                         && Broken::ticksBehind(stray, own) == (1U << 20U) + which;
                 }),
          "old-stamp: a timestamp 2^20 ticks old, twice and not the same (RFC 7323 section 5)");
    {
        Broken     station{"old-stamp-at-end"};
        auto const bytes = station.next(0x11);
        auto const went  = station.put(bytes);
        check(went.size() == 2 && went[0] == bytes && allIntact(went) && read(went[1]).fin
                && Broken::ticksBehind(read(went[1]), read(went[0])) == 1U << 20U,
              "old-stamp-at-end: the FIN, and again with an old timestamp");
        check(station.out(19ms).empty() && station.out(20ms) == only(went[1]),
              "old-stamp-at-end: and once more when the peer has closed");
    }
    {
        Broken     station{"wrong-echo"};
        auto const bytes = station.next(0x12);
        auto const went  = station.put(bytes);
        // TSecr: octets 8-11 of the option list behind two NOPs, kind, length and TSval
        check(went.size() == 1 && allIntact(went) && went[0][14 + 40 + 8] != bytes[14 + 40 + 8]
                && read(went[0]).tsVal == read(bytes).tsVal && station.put(bytes) == only(bytes),
              "wrong-echo: a SYN-ACK that echoes another timestamp, the first one only");
    }
    {
        Broken     station{"reset"};
        bool const early = station.halfWay();
        auto const bytes = station.next();
        auto const went  = station.put(bytes);
        check(early && went.size() == 1 && allIntact(went) && read(went[0]).rst
                && read(went[0]).seq == read(bytes).seq && read(went[0]).length == 0,
              "reset: a RST where the data was due");
    }
    {
        Broken     station{"refuse"};
        auto const first  = station.put(station.next(0x12));
        auto const again  = station.put(station.next(0x12));
        auto const second = Broken::frame({.sourcePort = 40001, .flags = 0x12});
        check(first.size() == 1 && allIntact(first) && read(first[0]).rst && !read(first[0]).syn
                && read(first[0]).ack == 901'000 && again.size() == 1 && read(again[0]).rst
                && station.put(second) == only(second),
              "refuse: a RST that acknowledges the SYN, for the first connection and no other");
    }
    {
        Broken     station{"one-more"};
        bool const early = station.halfWay() && station.put(station.next()).size() == 1;
        auto const bytes = station.next(0x11);
        bool const held  = station.put(bytes, 1ms).empty() && station.out(200ms).empty();
        auto const went  = station.out(201ms);
        check(early && held && went.size() == 1 && allIntact(went) && read(went[0]).fin
                && read(went[0]).length == 1001,
              "one-more: an octet behind the last one, on the FIN, 200 ms late");
    }
}

void testDataTwice() {
    std::printf("a broken station's data sent twice\n");
    {
        Broken     station{"data-twice"};
        bool const early = station.halfWay();
        auto const bytes = station.next();
        check(early && station.put(bytes) == std::vector<std::vector<std::byte>>{bytes, bytes},
              "data-twice: one segment, twice");
        auto const later = station.next();
        check(station.put(later) == only(later), "data-twice: and the next one once");
    }
    {
        Broken     station{"data-twice-ahead"};
        bool const early  = station.halfWay();
        auto const first  = station.next();
        auto const second = station.next();
        bool const kept   = station.put(first).empty();
        check(early && kept
                && station.put(second)
                     == std::vector<std::vector<std::byte>>{second, second, first},
              "data-twice-ahead: the second twice, then the first");
    }
}

void testFalseAcknowledgements() {
    std::printf("what a broken station says of the data it was sent\n");
    {
        Broken     station{"sack-beyond"};
        bool const early = station.halfWay();
        auto const bytes = station.next();
        auto const went  = station.put(bytes);
        check(early && went.size() == 2 && allIntact(went) && went[1] == bytes
                && read(went[0]).blockCount == 1
                && read(went[0]).blocks[0].left - read(bytes).ack == 1U << 28U,
              "sack-beyond: a block 2^28 octets ahead (RFC 2018 section 4)");
    }
    {
        Broken     station{"false-dsack"};
        bool const early = station.halfWay();
        auto const bytes = station.next();
        auto const went  = station.put(bytes);
        check(early && went.size() == 2 && allIntact(went) && went[1] == bytes
                && read(went[0]).blockCount == 1
                && read(went[0]).blocks[0].right == read(went[0]).ack
                && read(went[0]).ack == read(bytes).ack,
              "false-dsack: a block below the acknowledgement (RFC 2883 section 4)");
    }
    // Its acknowledgements stand still until the peer's next six segments of 1000 are there; then the last five are
    // acknowledged selectively.
    for(std::string_view const name : {"old-dsack", "late-dsack", "renege"}) {
        Broken              station{name};
        bool                still = station.halfWay();
        std::uint32_t const held  = station.ack;
        for(int i = 0; i < 5; ++i) {
            auto const bytes = station.next();
            auto const went  = station.put(bytes);
            still = still && went.size() == 1 && allIntact(went) && read(went[0]).ack == held
                 && read(went[0]).seq == read(bytes).seq && read(went[0]).length == 1000;
        }
        check(still, std::string{name} + ": the acknowledgement stands still, the data goes on");
        auto const bytes = station.next();
        auto const went  = station.put(bytes);
        bool const five  = went.size() == (name == "late-dsack" ? 2 : 3) && allIntact(went)
                        && read(went[0]).ack == held && read(went[0]).blockCount == 1
                        && read(went[0]).blocks[0].left == held + 1000
                        && read(went[0]).blocks[0].right == held + 6000;
        check(five, std::string{name} + ": five of six segments acknowledged selectively");
        if(name == "old-dsack") {
            check(five && went[2] == bytes && read(went[1]).blockCount == 2
                    && read(went[1]).blocks[0].left == held - 2000
                    && read(went[1]).blocks[0].right == held - 1000,
                  "old-dsack: then a D-SACK for data from before the hole, and the truth again");
        } else if(name == "late-dsack") {
            bool quiet = went.back() == Broken::echoing(bytes, Broken::echo - 10);
            // 71 segments of 1000 are sent; 128 KiB are passed with the 132nd
            for(int i = 71; i < 131; ++i) {
                auto const own = station.next();
                quiet          = quiet && station.put(own) == only(own);
            }
            auto const own  = station.next();
            auto const late = station.put(own);
            check(five && quiet && late.size() == 2 && allIntact(late) && late[1] == own
                    && read(late[0]).blockCount == 1 && read(late[0]).ack == read(own).ack
                    && read(late[0]).blocks[0].right == read(own).ack,
                  "late-dsack: then the truth with an older echo, and at 128 KiB a D-SACK for data "
                  "that came once");
            auto const later = station.next();
            check(station.put(later) == only(later), "late-dsack: and that once");
        } else {
            check(five && read(went[1]).ack == held + 1000 && read(went[1]).blockCount == 0
                    && read(went[2]).ack == held + 1000 && read(went[2]).length == 1000,
                  "renege: the hole filled, and not a word of the five");
            auto const later = station.next();
            auto const lying = station.put(later, 99ms);
            auto const after = station.next();
            check(lying.size() == 1 && read(lying[0]).ack == held + 1000
                    && station.put(after, 101ms) == only(after),
                  "renege: for a tenth of a second, then the truth again");
        }
    }
}

void testWindows() {
    std::printf("a broken station's windows\n");
    {
        Broken     station{"window-shut"};
        bool const early = station.halfWay();
        auto const shut  = station.put(station.next(), 1s);
        auto const still = station.put(station.next(), 1999ms);
        auto const bytes = station.next();
        check(early && shut.size() == 1 && allIntact(shut) && read(shut[0]).window == 0
                && read(shut[0]).length == 1000 && still.size() == 1 && read(still[0]).window == 0
                && station.put(bytes, 2s) == only(bytes),
              "window-shut: a window of nothing for a second, then its own");
    }
    {
        Broken station{"window-ignored"};
        auto   heard = Broken::frame({.window = 0, .data = 10});
        station.fault.hears(heard);
        auto       handshake = Broken::frame({.flags = 0x12, .window = 100});
        auto const syn       = handshake;
        station.fault.hears(handshake);
        check(FlowCheck::intact(heard) && read(heard).window == 0xffff && read(heard).length == 10
                && handshake == syn,
              "window-ignored: the peer's shut window reaches it as a full one, but for the "
              "handshake's");
    }
}

}   // namespace

int main() {
    std::printf("the pieces of net_bridge\n");
    testEverySettingHasItsWord();
    testATextThatSaysAnythingElseIsRefused();
    testTwoDevicesAreJoined();
    testTheWireTellsWhatItSpoiled();
    testTheKindsAreNamed();
    testEachFrameIsOfItsKinds();
    testOnlyTheSelectedKindIsSpoiled();
    testASelectionDrawsWhatTheWireDraws();
    testEveryOfferedFrameIsCaptured();
    testTheFaultsHaveNames();
    testAFrameIsDamagedInOnePlace();
    testStraySegments();
    testDataTwice();
    testFalseAcknowledgements();
    testWindows();

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

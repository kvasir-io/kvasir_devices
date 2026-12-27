// net_bridge: the simulation's bad wire between two devices of this machine.
//
// What it shows
//   Two descriptors that carry whole Ethernet frames - a TAP device, a macvtap device, a packet socket on an
//   interface, one handed over by number - and between them the wire of the simulation (test/net/SimWire.hpp), each
//   direction through an impairment of its own (test/net/Impairment.hpp): loss, damage, duplicates, reordering,
//   delay, a slow queue, all from one seed. It is what host_node puts between its stack and its device with
//   --impair-in and --impair-out, without the node: the station at either end is whatever is there - the kernel's
//   stack on a TAP device, a board on a cable. The cells of the kernel matrix (live_matrix.py) then run against
//   hardware on the same wires, from the same seeds.
//
// --pcap-offered FILE writes every frame either end offered, as it was sent, with what the wire did to it as the
// frame's comment (pcapng: interface "a" or "b", `frame.comment` "passed", "dropped", "corrupted,duplicated" ...):
// the lost window update a --pcap of arrivals cannot show. --a-to-b-only KINDS keeps a's impairment to those kinds of
// frame (test/net/FrameKind.hpp: window-update, ack, data, ...), the others pass through its queue and delay
// untouched - `--a-to-b loss=100% --a-to-b-only window-update` loses every window update of a and nothing else.
//
// --b-fault NAME makes b a broken station: one fault of a TCP/IP stack (test/net/NodeFault.hpp: data-twice, renege,
// tcp-checksum ...) in what b sends, or in what it is told, before the wire. What the kernel at a then counts is what
// live_matrix.py's kernel rules have to see.
//
// Expected output (stderr), when it is stopped (SIGINT, SIGTERM, --run-for):
//   net_bridge: a to b: 1432 frames, 71 lost, 0 doubled, 0 damaged, 0 held back, 0 dropped by the queue, 0 too
//   long, 0 the far end did not take
//   net_bridge: b to a: 1375 frames, 68 lost, ...
// docs/Net/HostNode.md says how the ends are made.
//
// Every switch is a command-line option. The process needs no privilege of its own: whoever created a device gives
// it to this user, or hands the descriptor over.

#include "FrameKind.hpp"
#include "ImpairmentText.hpp"
#include "NodeFault.hpp"
#include "SimWire.hpp"
#include "kvasir/Net/drivers/Linux/Open.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <csignal>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <poll.h>
#include <span>
#include <string_view>
#include <system_error>
#include <utility>

namespace {

using Clock = std::chrono::steady_clock;

// One end: what kind of descriptor, and its name or number.
struct End {
    enum class Kind : std::uint8_t { none, tap, macvtap, packet, descriptor };
    Kind             kind{Kind::none};
    std::string_view name{};
    int              descriptor{-1};
};

struct Options {
    End                              a{};
    End                              b{};
    NetSim::ImpairmentSpec           aToB{};
    NetSim::ImpairmentSpec           bToA{};
    NetSim::FrameKinds               aToBOnly{};   // none: every frame
    NetSim::FrameKinds               bToAOnly{};
    std::uint64_t                    seed{1};
    std::optional<NetSim::NodeFault> fault{};
    char const*                      capture{nullptr};
    char const*                      captureOffered{nullptr};
    std::chrono::seconds             runFor{0};
};

template<typename Number>
[[nodiscard]] bool number(std::string_view text,
                          Number&          into) {
    auto const result = std::from_chars(text.data(), text.data() + text.size(), into);
    return result.ec == std::errc{} && result.ptr == text.data() + text.size();
}

// "tap:NAME", "macvtap:NAME", "packet:INTERFACE", "fd:N".
[[nodiscard]] std::optional<End> parseEnd(std::string_view text) {
    auto const colon = text.find(':');
    if(colon == std::string_view::npos || colon + 1 == text.size()) { return std::nullopt; }
    auto const kind = text.substr(0, colon);
    End        end{.name = text.substr(colon + 1)};
    if(kind == "tap") {
        end.kind = End::Kind::tap;
    } else if(kind == "macvtap") {
        end.kind = End::Kind::macvtap;
    } else if(kind == "packet") {
        end.kind = End::Kind::packet;
    } else if(kind == "fd") {
        end.kind = End::Kind::descriptor;
        if(!number(end.name, end.descriptor) || end.descriptor < 0) { return std::nullopt; }
    } else {
        return std::nullopt;
    }
    return end;
}

void usage() {
    std::fputs(
      "usage: net_bridge --a END --b END [--a-to-b SPEC] [--b-to-a SPEC] [--a-to-b-only KINDS]\n"
      "                  [--b-to-a-only KINDS] [--b-fault NAME] [--seed N] [--pcap FILE]\n"
      "                  [--pcap-offered FILE] [--run-for SECONDS]\n"
      "  END                  tap:NAME | macvtap:NAME | packet:INTERFACE | fd:N - a descriptor "
      "that carries\n"
      "                       whole Ethernet frames\n"
      "  --a-to-b SPEC        a bad wire for what a sends, --b-to-a for what b sends:\n"
      "                       loss=1%,corrupt=0.5%,dup=2%,reorder=10%,hold=3ms,delay=20ms,"
      "jitter=5ms,\n"
      "                       rate=10mbit,queue=32,largest=1294 (any of them)\n"
      "  --a-to-b-only KINDS  a's chances for these kinds of frame only, --b-to-a-only for b's:\n"
      "                       syn,fin,rst,data,ack,dup-ack,window-update,tcp,other (any of them)\n"
      "  --b-fault NAME       b is a broken station, one of:\n"
      "                       ip4-header ip6-header tcp-checksum udp-checksum icmp-checksum\n"
      "                       syn-again stray-ack old-stamp old-stamp-at-end wrong-echo reset\n"
      "                       refuse one-more data-twice data-twice-ahead sack-beyond\n"
      "                       false-dsack old-dsack late-dsack renege window-shut\n"
      "                       window-ignored\n"
      "  --seed N             the wire's seed (default 1): the same seed, the same decisions\n"
      "  --pcap FILE          every frame as it arrives at the far end\n"
      "  --pcap-offered FILE  every frame as an end offered it, its fate the frame's comment "
      "(pcapng)\n"
      "  --run-for SECONDS    stop by itself\n",
      stderr);
}

[[nodiscard]] bool parse(int      argc,
                         char**   argv,
                         Options& options) {
    for(int index = 1; index < argc; index += 2) {
        std::string_view const option{argv[index]};
        if(index + 1 >= argc) { return false; }
        std::string_view const value{argv[index + 1]};
        if(option == "--a" || option == "--b") {
            auto const end = parseEnd(value);
            if(!end) { return false; }
            (option == "--a" ? options.a : options.b) = *end;
        } else if(option == "--a-to-b" || option == "--b-to-a") {
            auto const spec = NetSim::parseImpairment(value);
            if(!spec) { return false; }
            (option == "--a-to-b" ? options.aToB : options.bToA) = *spec;
        } else if(option == "--a-to-b-only" || option == "--b-to-a-only") {
            auto const kinds = NetSim::parseFrameKinds(value);
            if(!kinds) { return false; }
            (option == "--a-to-b-only" ? options.aToBOnly : options.bToAOnly) = *kinds;
        } else if(option == "--b-fault") {
            options.fault = NetSim::NodeFault::named(value);
            if(!options.fault) { return false; }
        } else if(option == "--seed") {
            if(!number(value, options.seed)) { return false; }
        } else if(option == "--pcap") {
            options.capture = argv[index + 1];
        } else if(option == "--pcap-offered") {
            options.captureOffered = argv[index + 1];
        } else if(option == "--run-for") {
            std::uint32_t seconds = 0;
            if(!number(value, seconds)) { return false; }
            options.runFor = std::chrono::seconds{seconds};
        } else {
            return false;
        }
    }
    return options.a.kind != End::Kind::none && options.b.kind != End::Kind::none;
}

[[nodiscard]] Kvasir::Linux::Opened open(End const& end) {
    switch(end.kind) {
    case End::Kind::tap:        return Kvasir::Linux::openTap(end.name);
    case End::Kind::macvtap:    return Kvasir::Linux::openMacvtap(end.name);
    case End::Kind::packet:     return Kvasir::Linux::openPacket(end.name);
    case End::Kind::descriptor: return Kvasir::Linux::adopt(end.descriptor);
    case End::Kind::none:       break;
    }
    return std::unexpected{
      Kvasir::Linux::OpenError{"no end", EINVAL}
    };
}

[[nodiscard]] std::chrono::microseconds now() {
    return std::chrono::duration_cast<std::chrono::microseconds>(Clock::now().time_since_epoch());
}

// The descriptors as the wire reads them, with b's fault (--b-fault) between b's and the wire: the wire asks until
// nothing is left, so every frame the fault puts beside b's own is taken in the same pass.
struct FaultyIo : NetSim::SocketIo {
    static inline std::optional<NetSim::NodeFault> fault{};
    static inline int                              station{-1};   // b's descriptor

    static ssize_t read(int                  descriptor,
                        std::span<std::byte> into) {
        if(!fault) { return NetSim::SocketIo::read(descriptor, into); }
        if(descriptor != station) {
            auto const count = NetSim::SocketIo::read(descriptor, into);
            if(count > 0) { fault->hears(into.first(static_cast<std::size_t>(count))); }
            return count;
        }
        NetSim::NodeFault::Frame frame;
        while(!fault->next(now(), frame)) {
            auto const count = NetSim::SocketIo::read(descriptor, into);
            if(count <= 0) { return count; }
            fault->sends(into.first(static_cast<std::size_t>(count)), now());
        }
        std::ranges::copy(frame, into.begin());
        return static_cast<ssize_t>(frame.size());
    }
};

// Set by SIGINT and SIGTERM: the loop ends, the capture is closed, the counts are printed.
std::sig_atomic_t volatile stopRequested = 0;

extern "C" void requestStop(int signal);

extern "C" void requestStop(int /* signal */) { stopRequested = 1; }

template<typename Wire>
void report(char const* direction,
            Wire const& wire,
            std::size_t from,
            std::size_t to) {
    auto const& fate = wire.impairment(from);
    std::fprintf(stderr,
                 "net_bridge: %s: %u frames, %u lost, %u doubled, %u damaged, %u held back, %u "
                 "dropped by the queue, %u too long, %u the far end did not take\n",
                 direction,
                 fate.offered,
                 fate.lost,
                 fate.duplicated,
                 fate.corrupted,
                 fate.reordered,
                 fate.queueDrops,
                 fate.oversize,
                 wire.tally(to).refused);
}

}   // namespace

int main(int   argc,
         char* argv[]) {
    Options options;
    if(!parse(argc, argv, options)) {
        usage();
        return 2;
    }

    auto a = open(options.a);
    auto b = open(options.b);
    for(auto const* end : {&a, &b}) {
        if(!*end) {
            std::fprintf(stderr,
                         "net_bridge: --%s: %.*s: %s\n",
                         end == &a ? "a" : "b",
                         static_cast<int>(end->error().step.size()),
                         end->error().step.data(),
                         std::generic_category().message(end->error().error).c_str());
            return 1;
        }
    }

    FaultyIo::fault   = std::move(options.fault);
    FaultyIo::station = b->get();
    NetSim::Wire<Clock, FaultyIo> wire{options.seed};
    auto const                    portA = wire.adoptPort(a->get());
    auto const                    portB = wire.adoptPort(b->get());
    wire.impair(portA, options.aToB);
    wire.impair(portB, options.bToA);
    wire.select(portA, options.aToBOnly);
    wire.select(portB, options.bToAOnly);
    auto const refused = [](char const* path) {
        std::fprintf(stderr,
                     "net_bridge: %s: %s\n",
                     path,
                     std::generic_category().message(errno).c_str());
        return 1;
    };
    if(options.capture != nullptr && !wire.capture(options.capture)) {
        return refused(options.capture);
    }
    std::array<std::string_view, 2> const names{"a", "b"};
    if(options.captureOffered != nullptr && !wire.captureOffered(options.captureOffered, names)) {
        return refused(options.captureOffered);
    }

    (void)std::signal(SIGINT, requestStop);
    (void)std::signal(SIGTERM, requestStop);

    auto const started = Clock::now();
    auto       flushAt = started + std::chrono::seconds{1};
    while(stopRequested == 0) {
        auto const now = Clock::now();
        wire.pass(now);
        if(now >= flushAt) {
            flushAt = now + std::chrono::seconds{1};
            wire.flush();
        }
        if(options.runFor.count() != 0 && now - started >= options.runFor) { break; }

        // Until a frame can be read; while frames are under way no longer than a quarter of a millisecond, which
        // is then how exactly a delay is kept. Never a loop that spins.
        std::array<pollfd, 2> waitFor{
          pollfd{.fd = a->get(), .events = POLLIN, .revents = 0},
          pollfd{.fd = b->get(), .events = POLLIN, .revents = 0}
        };
        timespec const patience{.tv_sec = 0, .tv_nsec = wire.quiet() ? 100'000'000L : 250'000L};
        (void)::ppoll(waitFor.data(), waitFor.size(), &patience, nullptr);
    }
    wire.flush();

    report("a to b", wire, portA, portB);
    report("b to a", wire, portB, portA);
    if(FaultyIo::fault) {
        std::fprintf(stderr, "net_bridge: b's fault: done %u times\n", FaultyIo::fault->done());
    }
    return 0;
}

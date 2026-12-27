// net_replay: a capture through a stack that only listens.
//
//     net_replay --mac 02:00:00:00:00:02 --ip4 192.0.2.2 capture.pcap
//     dumpcap -i <interface> -P -w - -a duration:60 | net_replay --mac <its address> --ip4 <its address> -
//
// Every frame of the capture that is not from `--mac` is handed to a NetStack that has that hardware address and
// IPv4 address, as if the stack sat on the wire in that host's place. Nothing is sent anywhere: what the stack would
// answer goes to a sink that only judges it. So a capture taken on any network - or the live traffic of the machine
// this runs on, piped in from dumpcap - becomes a test of the receive side with real frames, without the stack being
// on that network at all.
//
// The stack's clock is the capture's: it is set to each frame's time stamp before the frame goes in, and the timers
// are serviced in between. A replay is therefore the same on every run.
//
// What is judged, on every frame:
//   * one frame in, one outcome (Counters.hpp, outcomes()) - a frame that moves no outcome counter, or two;
//   * every frame the stack would have sent, by WireCheck;
//   * and the sanitizers and the standard library's checks the program is built with.
// At the end, with the link taken away: nothing held (no packet out of the pool, no connection, no handshake).
//
// What a replay cannot do is hold a conversation: the stack's answers reach nobody, so a TCP handshake in the
// capture does not continue with this stack's sequence numbers. It tests what arrives, one frame at a time, and
// the first answer to each.
//
// The capture is classic pcap (either byte order, micro- or nanoseconds), Ethernet; `-` reads it from the standard
// input. Options only; no environment variable is read. Exit status: 0 nothing to object to, 1 a finding, 2 the
// capture or the command line could not be read.

#include "HostEnvironment.hpp"
#include "PcapReader.hpp"
#include "WireCheck.hpp"
#include "kvasir/Net/AddressText.hpp"
#include "kvasir/Net/NetStack.hpp"

#include <array>
#include <charconv>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <map>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

namespace {

using namespace Kvasir::Net;
using Clock = NetFuzz::FuzzClock;

// Room for whatever a capture holds: a replay is not a test of small pools.
struct Sizing : BaseNetTraits {
    static constexpr TcpSizing     tcp{.connections = 16,
                                       .listeners   = 8,
                                       .rxBytes     = 16384,
                                       .txBytes     = 16384,
                                       .oooBlocks   = 16};
    static constexpr PacketSizing  packets{.count = 128, .largeSlots = 4, .reassemblyBytes = 9216};
    static constexpr UdpSizing     udp{.sockets = 8, .rxDatagrams = 32};
    static constexpr ServiceSizing services{.txStagingFrames = 16};
};

struct Config {
    using Traits = ResolvedTraits<Sizing>;

    // Placeholders: the identity is the command line's (--mac, --ip4).
    static constexpr MacAddress       mac      = "02:00:00:00:00:02"_mac;
    static constexpr std::string_view hostname = "replay";
    static constexpr StaticIpConfig   ipConfig{"192.0.2.2"_ip,
                                               "192.0.2.1"_gateway,
                                               "255.255.255.0"_subnet_mask};
};

using Stack = NetStack<Clock, Config>;

// The stack and the sink its frames end in.
struct Listener {
    Stack         stack{NetFuzz::testKey(0x5ee)};
    std::uint64_t wouldSend{0};
    std::uint64_t refused{0};
    std::string   firstRefusal{};

    Listener() {
        stack.host.packetSink = PacketSink<Config::Traits>::template bind<&Listener::sink>(*this);
        stack.dhcpv6.enabled  = false;
    }

    Listener(Listener const&)            = delete;
    Listener& operator=(Listener const&) = delete;

    bool sink(Packet<Config::Traits>&& frame) {
        ++wouldSend;
        WireCheck::Mac ours{};
        for(std::size_t i = 0; i < ours.size(); ++i) {
            ours[i] = std::to_integer<std::uint8_t>(stack.host.mac.octets[i]);
        }
        if(auto const rule = WireCheck::broken(frame.data(), ours)) {
            if(refused++ == 0) { firstRefusal = std::string{*rule}; }
        }
        return true;   // taken, and gone: nothing leaves this program
    }
};

// ----- the command line ----------------------------------------------------------------------------------------------

struct Options {
    char const*                capture{nullptr};
    std::optional<MacAddress>  mac{};
    std::optional<Ipv4Address> ip4{};
    Ipv4Address                netmask{"255.255.255.0"};
    std::uint64_t              frames{0};   // 0: all
    char const*                outcomes{nullptr};
};

void usage() {
    std::fputs(
      "usage: net_replay --mac ADDRESS --ip4 ADDRESS [--netmask MASK] [--frames N] [--outcomes "
      "FILE]\n"
      "                  CAPTURE | -\n"
      "\n"
      "  --mac ADDRESS    the hardware address the stack takes; frames FROM it are left out\n"
      "  --ip4 ADDRESS    the IPv4 address the stack takes\n"
      "  --netmask MASK   its subnet mask (default 255.255.255.0)\n"
      "  --frames N       stop after N frames of the capture\n"
      "  --outcomes FILE  write one line per frame handed in: its number in the capture and its "
      "outcome\n"
      "  CAPTURE          a pcap file, or - for the standard input\n",
      stderr);
}

[[nodiscard]] bool parse(int               count,
                         char const* const values[],
                         Options&          options) {
    std::span<char const* const> const arguments{values, static_cast<std::size_t>(count)};
    for(std::size_t i = 1; i < arguments.size(); ++i) {
        std::string_view const option{arguments[i]};
        if(!option.starts_with("--")) {
            if(options.capture != nullptr) { return false; }
            options.capture = arguments[i];
            continue;
        }
        if(i + 1 >= arguments.size()) { return false; }
        std::string_view const value{arguments[++i]};
        if(option == "--mac") {
            options.mac = MacAddress::fromText(value);
            if(!options.mac) { return false; }
        } else if(option == "--ip4") {
            options.ip4 = Ipv4Address::fromText(value);
            if(!options.ip4) { return false; }
        } else if(option == "--netmask") {
            auto const mask = Ipv4Address::fromText(value);
            if(!mask) { return false; }
            options.netmask = *mask;
        } else if(option == "--frames") {
            auto const result
              = std::from_chars(value.data(), value.data() + value.size(), options.frames);
            if(result.ec != std::errc{} || result.ptr != value.data() + value.size()) {
                return false;
            }
        } else if(option == "--outcomes") {
            options.outcomes = arguments[i];
        } else {
            return false;
        }
    }
    return options.capture != nullptr && options.mac && options.ip4;
}

// The name of the one outcome counter that moved between two snapshots; "(none)" or "(several)" otherwise.
template<typename Counters>
[[nodiscard]] std::string outcomeBetween(Counters const& before,
                                         Counters const& after) {
    std::string   name{"(none)"};
    std::uint64_t moved = 0;
    for(auto const member : Counters::outcomes()) {
        std::uint32_t const delta = after.*member - before.*member;
        if(delta == 0) { continue; }
        moved += delta;
        forEachCounter(after, [&](auto const& field, std::uint32_t) {
            if(field.value == member) { name = std::string{field.name}; }
        });
    }
    return moved == 1 ? name : moved == 0 ? std::string{"(none)"} : std::string{"(several)"};
}

}   // namespace

int main(int   argc,
         char* argv[]) {
    Options options;
    if(!parse(argc, argv, options) || !options.mac || !options.ip4) {
        usage();
        return 2;
    }
    NetSim::PcapReader capture;
    if(!capture.open(options.capture)) {
        std::fprintf(stderr,
                     "net_replay: %s: not a pcap capture of Ethernet frames\n",
                     options.capture);
        return 2;
    }
    using File = std::unique_ptr<std::FILE, int (*)(std::FILE*)>;   // a C stream that closes itself
    File outcomes{nullptr, &std::fclose};
    if(options.outcomes != nullptr) {
        outcomes = File{std::fopen(options.outcomes, "w"), &std::fclose};
        if(outcomes == nullptr) {
            std::fprintf(stderr,
                         "net_replay: %s: %s\n",
                         options.outcomes,
                         std::generic_category().message(errno).c_str());
            return 2;
        }
    }

    Clock::reset();
    static Listener listener;
    auto&           stack  = listener.stack;
    stack.host.mac         = *options.mac;
    stack.host.ip          = *options.ip4;
    stack.host.subnet      = SubnetMask{options.netmask};
    stack.host.gateway     = Gateway{};
    stack.host.v6LinkLocal = linkLocalFromMac(stack.host.mac);

    // What an ordinary host has open, so that what arrives for it is delivered and not only refused: the mDNS port
    // with its groups, and a few listeners a stray SYN may find.
    auto mdns = stack.openUdp(5353);
    (void)stack.joinMulticast(IpAddr{Ipv4Address{"224.0.0.251"}});
    (void)stack.joinMulticast(IpAddr{Ipv6Address{"ff02::fb"}});
    for(std::uint16_t const port : {std::uint16_t{22}, std::uint16_t{80}, std::uint16_t{443}}) {
        (void)stack.tcpListen(port);
    }

    std::map<std::string, std::uint64_t>     byOutcome;
    std::uint64_t                            inCapture   = 0;
    std::uint64_t                            handedIn    = 0;
    std::uint64_t                            unaccounted = 0;
    std::optional<std::chrono::microseconds> first{};
    auto const                               service = [&] {
        stack.serviceFast(Clock::now());
        stack.serviceSlow(Clock::now());
    };

    while((options.frames == 0 || inCapture < options.frames) && capture.next()) {
        ++inCapture;
        auto const frame = capture.frame();
        auto const when  = capture.when();
        if(!first) { first = when; }
        // The stack's clock follows the capture's, never backwards; the timers get their passes on the way, every
        // 4 ms across a short gap and in coarser steps across a long one.
        auto const target
          = Clock::time_point{std::chrono::duration_cast<Clock::duration>(when - *first)};
        while(Clock::now() < target) {
            auto const gap  = target - Clock::now();
            auto const step = gap > std::chrono::seconds{1} ? std::chrono::milliseconds{250}
                                                            : std::chrono::milliseconds{4};
            Clock::advance(std::min<Clock::duration>(gap, step));
            service();
        }

        // Too short to have a source, or sent by the host whose place the stack takes: not something it receives.
        if(frame.size() >= 12
           && std::equal(frame.begin() + 6, frame.begin() + 12, stack.host.mac.octets.begin()))
        {
            continue;
        }
        ++handedIn;
        auto const before = stack.host.stats;
        stack.onFrame(frame, Clock::now());
        auto const& after   = stack.host.stats;
        auto const  outcome = outcomeBetween(before, after);
        if(after.framesReceived - before.framesReceived != 1 || outcome.starts_with('(')) {
            if(unaccounted++ == 0) {
                std::fprintf(stderr,
                             "net_replay: frame %llu of the capture: outcome %s\n",
                             static_cast<unsigned long long>(inCapture),
                             outcome.c_str());
            }
        }
        ++byOutcome[outcome];
        if(outcomes != nullptr) {
            std::fprintf(outcomes.get(),
                         "%llu %s\n",
                         static_cast<unsigned long long>(inCapture),
                         outcome.c_str());
        }
        while(auto datagram = mdns.receive()) { (void)datagram->data.size(); }
        service();
    }

    // Let what is still running run out, then take the link away: nothing may stay held.
    for(int second = 0; second < 30; ++second) {
        Clock::advance(std::chrono::seconds{1});
        service();
    }
    while(auto datagram = mdns.receive()) { (void)datagram->data.size(); }
    NetFuzz::requireNothingHeld(stack, Clock::now());

    std::printf("%llu frames in the capture, %llu handed to the stack, %llu it would have sent\n",
                static_cast<unsigned long long>(inCapture),
                static_cast<unsigned long long>(handedIn),
                static_cast<unsigned long long>(listener.wouldSend));
    for(auto const& [outcome, count] : byOutcome) {
        std::printf("  %10llu  %s\n", static_cast<unsigned long long>(count), outcome.c_str());
    }
    bool const clean = unaccounted == 0 && listener.refused == 0;
    if(unaccounted != 0) {
        std::printf("%llu frame(s) without exactly one outcome\n",
                    static_cast<unsigned long long>(unaccounted));
    }
    if(listener.refused != 0) {
        std::printf(
          "%llu frame(s) the stack would have sent are refused by WireCheck, the first: %s\n",
          static_cast<unsigned long long>(listener.refused),
          listener.firstRefusal.c_str());
    }
    if(clean) {
        std::printf(
          "every frame has one outcome; WireCheck accepts everything the stack would have sent\n");
    }
    return clean ? 0 : 1;
}

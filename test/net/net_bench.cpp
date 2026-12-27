// net_bench: what a frame costs the stack, counted.
//
// What it shows
//   Four fixed runs of one stack with a scripted peer - a UDP datagram echoed (64 and 1472 octets), a megabyte-size
//   stream received, one sent - and for each the number of instructions the processor executed in the stack for one
//   frame of it. Instructions are counted, not timed: the number does not depend on what else the machine does, on
//   where the linker put the code or on the temperature of a cache, so two builds can be compared without a sweep.
//   It is a number of THIS machine's instruction set and of this build's compiler and flags; what it is good for is
//   the difference between two builds of the same tree.
//
//   The test tree builds it four times: `net_bench` as every test (the standard library's bounds checks on, a
//   sanitizer build with clang) - run by ctest, where only "every run completed" counts - and, without those
//   checks, `net_bench_plain`, `net_bench_loss_probe` (features.lossProbe) and `net_bench_no_reachability`
//   (neighborReachability off): what `just net-bench` runs from the optimised tree, the stack as it is by default
//   beside what the optional loss probe costs a frame and what the default unreachability detection does.
//
//   What is counted: the frame's way in (onFrame: Ethernet, IPv4, the checksums, UDP or TCP), what the application
//   does with it (echo, read, write), one fast service pass, and its share of the slow pass - what a driver's poll
//   does for a frame. Not counted: building the peer's frames, which are made before the count starts.
//
// Expected output (just net-bench):
//   net_bench: 20000 frames a run, 200 before the count starts
//   udp echo, 64 octets         20000 frames   <n> instructions a frame
//   udp echo, 1472 octets       20000 frames   <n> instructions a frame
//   tcp in, 1460 octets         20000 frames   <n> instructions a frame
//   tcp out, 1460 octets        20000 frames   <n> instructions a frame
// Where the kernel does not let a process count its own instructions (perf_event_open refused), the runs are still
// made and checked - every datagram echoed, every octet received, every segment sent - and the last column says so.

#include "HostEnvironment.hpp"
#include "TestKey.hpp"
#include "kvasir/Net/NetStack.hpp"

#include <algorithm>
#include <array>
#include <cerrno>
#include <charconv>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <linux/perf_event.h>
#include <optional>
#include <span>
#include <string_view>
#include <sys/ioctl.h>
#include <sys/syscall.h>
#include <system_error>
#include <unistd.h>
#include <vector>

namespace {

using namespace Kvasir::Net;
using NetFuzz::FuzzClock;

// ---- the stack under the count -------------------------------------------------------------------------------------

struct Sizing : BaseNetTraits {
    static constexpr TcpSizing     tcp{.connections = 2,
                                       .listeners   = 2,
                                       .rxBytes     = 8192,
                                       .txBytes     = 8192,
                                       .oooBlocks   = 4};
    static constexpr PacketSizing  packets{.count = 16};
    static constexpr UdpSizing     udp{.sockets = 2, .rxDatagrams = 4};
    static constexpr ServiceSizing services{.txStagingFrames = 4};
#ifdef NET_BENCH_LOSS_PROBE
    // RFC 8985: the tail loss probe and loss detection by time (off by default).
    static constexpr TcpFeatures features{.lossProbe = true};
#endif
#ifdef NET_BENCH_NO_REACHABILITY
    // RFC 4861 section 7.3 switched off: neighbours are neither confirmed nor probed (on by default).
    static constexpr bool neighborReachability = false;
#endif
};

struct Config {
    using Traits = ResolvedTraits<Sizing>;

    static constexpr MacAddress mac = "02:00:00:00:00:01"_mac;

    static constexpr std::string_view hostname = "bench";

    static constexpr StaticIpConfig ipConfig{"192.0.2.50"_ip,
                                             "192.0.2.1"_gateway,
                                             "255.255.255.0"_subnet_mask};
};

constexpr MacAddress    peerMac = "02:00:00:00:00:02"_mac;
constexpr Ipv4Address   peerIp{"192.0.2.60"};
constexpr std::uint16_t peerPort = 40000;
constexpr std::uint16_t echoPort = 9000;
constexpr std::uint16_t tcpPort  = 8080;
constexpr std::size_t   segment  = 1460;   // an Ethernet MTU less 20 octets of IPv4 and 20 of TCP
// The stack's clock counts milliseconds; twenty frames to one of them is 20 000 frames a second.
constexpr unsigned framesToAMillisecond = 20;

// A link that takes every frame and keeps the start of the last one: where the peer reads our sequence numbers.
class Link {
public:
    using Traits = Config::Traits;
    using Stack  = NetStack<FuzzClock, Config>;

    Link() : stack{NetFuzz::testKey()} {
        stack.host.packetSink    = PacketSink<Traits>::template bind<&Link::sink>(*this);
        stack.host.ip            = Config::ipConfig.ownIp;
        stack.host.gateway       = Config::ipConfig.gateway;
        stack.host.subnet        = Config::ipConfig.subnetMask;
        stack.host.mac           = Config::mac;
        stack.host.v6LinkLocal   = linkLocalFromMac(stack.host.mac);
        stack.dhcpClient.enabled = false;
        stack.dhcpv6.enabled     = false;
        stack.arp.insert(peerIp, peerMac, FuzzClock::now());
    }

    Link(Link const&)            = delete;
    Link& operator=(Link const&) = delete;

    bool sink(Packet<Traits>&& frame) {
        auto const bytes = frame.data();
        lastSize         = bytes.size();
        std::copy_n(bytes.begin(), std::min(bytes.size(), lastHead.size()), lastHead.begin());
        if(bytes.size() >= 14 + 20 + 20 + segment) { ++fullSegments; }
        // A datagram to the peer's port: an echo. (The stack also talks by itself on a new link - reports of its
        // multicast groups, a router solicitation - and those are no part of a run.)
        if(bytes.size() >= 14 + 20 + 8 && bytes[14 + 9] == std::byte{17}
           && bytes[14 + 20 + 2] == static_cast<std::byte>(peerPort >> 8U)
           && bytes[14 + 20 + 3] == static_cast<std::byte>(peerPort & 0xffU))
        {
            ++echoes;
            lastEcho = bytes.size();
        }
        return true;
    }

    // A frame from the wire. The stack may write into what it is given (an echo answers in place), so it gets a
    // copy - which is what a driver's read from its chip is.
    void receive(std::span<std::byte const> frame) {
        std::ranges::copy(frame, buffer_.begin());
        stack.onFrame(std::span<std::byte>{buffer_}.first(frame.size()), FuzzClock::now());
    }

    // What a driver's poll does around a frame.
    void serviced() {
        if(++sinceTick_ == framesToAMillisecond) {
            sinceTick_ = 0;
            FuzzClock::advance(std::chrono::milliseconds{1});
            if(++sinceSlow_ == 4) {   // the slow pass every 4 ms, as the drivers have it
                sinceSlow_ = 0;
                stack.serviceSlow(FuzzClock::now());
            }
        }
        stack.serviceFast(FuzzClock::now());
    }

    Stack                     stack;
    std::size_t               fullSegments{0};
    std::size_t               echoes{0};
    std::size_t               lastEcho{0};
    std::size_t               lastSize{0};
    std::array<std::byte, 64> lastHead{};

private:
    std::array<std::byte, 1536> buffer_{};
    unsigned                    sinceTick_{0};
    unsigned                    sinceSlow_{0};
};

// ---- the peer's frames, from the RFCs' layouts ---------------------------------------------------------------------

// RFC 1071: the 16-bit one's complement sum.
[[nodiscard]] std::uint32_t sumOf(std::span<std::byte const> bytes,
                                  std::uint32_t              sum = 0) {
    std::size_t index = 0;
    for(; index + 1 < bytes.size(); index += 2) {
        sum += (std::to_integer<std::uint32_t>(bytes[index]) << 8U)
             | std::to_integer<std::uint32_t>(bytes[index + 1]);
    }
    if(index < bytes.size()) { sum += std::to_integer<std::uint32_t>(bytes[index]) << 8U; }
    return sum;
}

[[nodiscard]] std::uint16_t folded(std::uint32_t sum) {
    while((sum >> 16U) != 0) { sum = (sum & 0xffffU) + (sum >> 16U); }
    return static_cast<std::uint16_t>(~sum);
}

void put16(std::span<std::byte> into,
           std::size_t          at,
           std::uint16_t        value) {
    into[at]     = static_cast<std::byte>(value >> 8U);
    into[at + 1] = static_cast<std::byte>(value & 0xffU);
}

void put32(std::span<std::byte> into,
           std::size_t          at,
           std::uint32_t        value) {
    put16(into, at, static_cast<std::uint16_t>(value >> 16U));
    put16(into, at + 2, static_cast<std::uint16_t>(value & 0xffffU));
}

[[nodiscard]] std::uint32_t get32(std::span<std::byte const> from,
                                  std::size_t                at) {
    return (std::to_integer<std::uint32_t>(from[at]) << 24U)
         | (std::to_integer<std::uint32_t>(from[at + 1]) << 16U)
         | (std::to_integer<std::uint32_t>(from[at + 2]) << 8U)
         | std::to_integer<std::uint32_t>(from[at + 3]);
}

// The checksum of a UDP datagram or a TCP segment from the peer to us: RFC 768 and RFC 9293 section 3.1 - over a
// pseudo header of both addresses, a zero octet, the protocol and the length, then the header and the data.
[[nodiscard]] std::uint16_t transportChecksum(std::uint8_t               protocol,
                                              std::span<std::byte const> transport) {
    std::uint32_t sum = sumOf(peerIp.octets);
    sum               = sumOf(Config::ipConfig.ownIp.octets, sum);
    sum += protocol;
    sum += static_cast<std::uint32_t>(transport.size());
    return folded(sumOf(transport, sum));
}

// RFC 894 and RFC 791 section 3.1: an Ethernet header, an IPv4 header without options, then `transport`.
[[nodiscard]] std::vector<std::byte> frameOf(std::uint8_t               protocol,
                                             std::span<std::byte const> transport) {
    std::vector<std::byte> frame(14 + 20 + transport.size());
    std::span<std::byte>   all{frame};
    std::ranges::copy(Config::mac.octets, frame.begin());
    std::ranges::copy(peerMac.octets, frame.begin() + 6);
    put16(all, 12, 0x0800);
    auto const ip = all.subspan(14, 20);
    ip[0]         = std::byte{0x45};   // version 4, five words of header
    put16(ip, 2, static_cast<std::uint16_t>(20 + transport.size()));
    put16(ip, 6, 0x4000);   // do not fragment
    ip[8] = std::byte{64};
    ip[9] = static_cast<std::byte>(protocol);
    std::ranges::copy(peerIp.octets, ip.begin() + 12);
    std::ranges::copy(Config::ipConfig.ownIp.octets, ip.begin() + 16);
    put16(ip, 10, folded(sumOf(ip)));
    std::ranges::copy(transport, frame.begin() + 34);
    return frame;
}

// RFC 768.
[[nodiscard]] std::vector<std::byte> datagram(std::size_t size) {
    std::vector<std::byte> udp(8 + size, std::byte{0x5a});
    std::span<std::byte>   all{udp};
    put16(all, 0, peerPort);
    put16(all, 2, echoPort);
    put16(all, 4, static_cast<std::uint16_t>(udp.size()));
    put16(all, 6, 0);
    auto const checksum = transportChecksum(17, udp);
    put16(all, 6, checksum == 0 ? std::uint16_t{0xffff} : checksum);
    return frameOf(17, udp);
}

constexpr std::uint8_t flagSyn = 0x02;
constexpr std::uint8_t flagAck = 0x10;

// RFC 9293 section 3.1. With `mss`, the one option a SYN needs here (kind 2, length 4).
[[nodiscard]] std::vector<std::byte> tcpSegment(std::uint32_t                sequence,
                                                std::uint32_t                acknowledged,
                                                std::uint8_t                 flags,
                                                std::size_t                  dataSize,
                                                std::optional<std::uint16_t> mss = std::nullopt) {
    std::size_t const      header = mss ? 24 : 20;
    std::vector<std::byte> tcp(header + dataSize, std::byte{0xa5});
    std::span<std::byte>   all{tcp};
    put16(all, 0, peerPort);
    put16(all, 2, tcpPort);
    put32(all, 4, sequence);
    put32(all, 8, acknowledged);
    all[12] = static_cast<std::byte>((header / 4) << 4U);
    all[13] = static_cast<std::byte>(flags);
    put16(all, 14, 65535);
    put16(all, 16, 0);
    put16(all, 18, 0);
    if(mss) {
        all[20] = std::byte{2};
        all[21] = std::byte{4};
        put16(all, 22, *mss);
    }
    put16(all, 16, transportChecksum(6, tcp));
    return frameOf(6, tcp);
}

// ---- the count -----------------------------------------------------------------------------------------------------

// The instructions this process executes in user mode between start() and stop(): perf_event_open(2).
class Instructions {
public:
    Instructions() {
        perf_event_attr attributes{};
        attributes.type           = PERF_TYPE_HARDWARE;
        attributes.size           = sizeof(attributes);
        attributes.config         = PERF_COUNT_HW_INSTRUCTIONS;
        attributes.disabled       = 1;
        attributes.exclude_kernel = 1;
        attributes.exclude_hv     = 1;
        descriptor_ = static_cast<int>(::syscall(SYS_perf_event_open, &attributes, 0, -1, -1, 0));
        if(descriptor_ < 0) { refusal_ = errno; }
    }

    Instructions(Instructions const&)            = delete;
    Instructions& operator=(Instructions const&) = delete;

    ~Instructions() {
        if(descriptor_ >= 0) { (void)::close(descriptor_); }
    }

    [[nodiscard]] int refusal() const { return refusal_; }

    void start() const {
        if(descriptor_ < 0) { return; }
        (void)::ioctl(descriptor_, PERF_EVENT_IOC_RESET, 0);
        (void)::ioctl(descriptor_, PERF_EVENT_IOC_ENABLE, 0);
    }

    [[nodiscard]] std::optional<std::uint64_t> stop() const {
        if(descriptor_ < 0) { return std::nullopt; }
        (void)::ioctl(descriptor_, PERF_EVENT_IOC_DISABLE, 0);
        std::uint64_t count = 0;
        if(::read(descriptor_, &count, sizeof(count)) != static_cast<ssize_t>(sizeof(count))) {
            return std::nullopt;
        }
        return count;
    }

private:
    int descriptor_{-1};
    int refusal_{0};
};

struct Run {
    bool                         complete{false};
    std::optional<std::uint64_t> instructions{};
};

constexpr std::size_t warmUp = 200;

// ---- the runs ------------------------------------------------------------------------------------------------------

[[nodiscard]] Run udpEcho(Instructions const& counter,
                          std::size_t         size,
                          std::size_t         frames) {
    FuzzClock::reset();
    Link       link;
    auto       socket  = link.stack.openUdp(echoPort, PortClass::service);
    auto const request = datagram(size);

    auto const pass = [&](std::size_t count) {
        for(std::size_t index = 0; index < count; ++index) {
            link.receive(request);
            // The reply goes out in the packet the datagram arrived in, as an echo service on a board does it.
            if(auto arrived = socket.receive()) {
                (void)socket.reply(*arrived, std::move(arrived->pkt));
            }
            link.serviced();
        }
    };
    pass(warmUp);
    auto const before = link.echoes;
    counter.start();
    pass(frames);
    Run run{.instructions = counter.stop()};
    run.complete = link.echoes - before == frames && link.lastEcho == request.size();
    return run;
}

// The handshake; our initial sequence number. The peer's is 1000.
[[nodiscard]] std::optional<std::uint32_t> opened(Link& link) {
    if(!link.stack.tcpListen(tcpPort)) { return std::nullopt; }
    link.receive(tcpSegment(1000, 0, flagSyn, 0, static_cast<std::uint16_t>(segment)));
    link.serviced();
    if(link.lastSize < 14 + 20 + 20) { return std::nullopt; }
    auto const ours = get32(link.lastHead, 14 + 20 + 4);
    link.receive(tcpSegment(1001, ours + 1, flagAck, 0));
    link.serviced();
    return ours;
}

template<typename Stack>
[[nodiscard]] auto* connectionOf(Stack& stack) {
    for(auto& connection : stack.tcp.conns) {
        if(connection.state == TcpState::established) { return &connection; }
    }
    return static_cast<decltype(&stack.tcp.conns[0])>(nullptr);
}

[[nodiscard]] Run tcpIn(Instructions const& counter,
                        std::size_t         frames) {
    FuzzClock::reset();
    Link       link;
    auto const ours = opened(link);
    if(!ours) { return {}; }
    auto* connection = connectionOf(link.stack);
    if(connection == nullptr) { return {}; }

    std::vector<std::vector<std::byte>> segments;
    segments.reserve(warmUp + frames);
    for(std::size_t index = 0; index < warmUp + frames; ++index) {
        segments.push_back(tcpSegment(static_cast<std::uint32_t>(1001 + index * segment),
                                      *ours + 1,
                                      flagAck,
                                      segment));
    }
    std::array<std::byte, 4096> taken{};
    std::size_t                 received = 0;
    auto const                  pass     = [&](std::size_t from, std::size_t count) {
        for(std::size_t index = from; index < from + count; ++index) {
            link.receive(segments[index]);
            received += connection->receive(std::span<std::byte>{taken}).size();
            link.serviced();
        }
    };
    pass(0, warmUp);
    received = 0;
    counter.start();
    pass(warmUp, frames);
    Run run{.instructions = counter.stop()};
    run.complete = received == frames * segment;
    return run;
}

[[nodiscard]] Run tcpOut(Instructions const& counter,
                         std::size_t         frames) {
    FuzzClock::reset();
    Link       link;
    auto const ours = opened(link);
    if(!ours) { return {}; }
    auto* connection = connectionOf(link.stack);
    if(connection == nullptr) { return {}; }

    // An acknowledgement for every second segment, as RFC 9293 section 3.8.6.3 has a receiver send them.
    std::vector<std::vector<std::byte>> acknowledgements;
    acknowledgements.reserve((warmUp + frames) / 2);
    for(std::size_t pair = 1; pair <= (warmUp + frames) / 2; ++pair) {
        acknowledgements.push_back(
          tcpSegment(1001, static_cast<std::uint32_t>(*ours + 1 + pair * 2 * segment), flagAck, 0));
    }
    std::vector<std::byte> const data(segment, std::byte{0x3c});
    std::size_t                  accepted = 0;
    auto const                   pass     = [&](std::size_t from, std::size_t count) {
        for(std::size_t index = from; index < from + count; ++index) {
            accepted += connection->send(std::span<std::byte const>{data});
            link.serviced();
            if(index % 2 == 1) { link.receive(acknowledgements[index / 2]); }
        }
    };
    pass(0, warmUp);
    accepted          = 0;
    auto const before = link.fullSegments;
    counter.start();
    pass(warmUp, frames);
    Run run{.instructions = counter.stop()};
    run.complete = accepted == frames * segment && link.fullSegments - before == frames;
    return run;
}

void report(char const* name,
            std::size_t frames,
            Run const&  run,
            int         refusal,
            bool&       allComplete) {
    if(!run.complete) {
        allComplete = false;
        std::printf("%-26s  DID NOT COMPLETE\n", name);
        return;
    }
    if(run.instructions) {
        std::printf("%-26s %7zu frames %8llu instructions a frame\n",
                    name,
                    frames,
                    static_cast<unsigned long long>(*run.instructions / frames));
    } else {
        std::printf("%-26s %7zu frames   not counted (perf_event_open: %s)\n",
                    name,
                    frames,
                    std::generic_category().message(refusal).c_str());
    }
}

}   // namespace

int main(int   argc,
         char* argv[]) {
    std::size_t frames = 2000;
    for(int index = 1; index < argc; index += 2) {
        std::string_view const option{argv[index]};
        std::string_view const value{index + 1 < argc ? argv[index + 1] : ""};
        auto const result = std::from_chars(value.data(), value.data() + value.size(), frames);
        if(option != "--frames" || result.ec != std::errc{}
           || result.ptr != value.data() + value.size() || frames == 0 || frames % 2 != 0)
        {
            std::fputs("usage: net_bench [--frames N]   (an even number; default 2000)\n", stderr);
            return 2;
        }
    }

    Instructions const counter;
    bool               allComplete = true;
    std::printf("net_bench: %zu frames a run, %zu before the count starts\n", frames, warmUp);
    report("udp echo, 64 octets",
           frames,
           udpEcho(counter, 64, frames),
           counter.refusal(),
           allComplete);
    report("udp echo, 1472 octets",
           frames,
           udpEcho(counter, 1472, frames),
           counter.refusal(),
           allComplete);
    report("tcp in, 1460 octets", frames, tcpIn(counter, frames), counter.refusal(), allComplete);
    report("tcp out, 1460 octets", frames, tcpOut(counter, frames), counter.refusal(), allComplete);
    return allComplete ? 0 : 1;
}

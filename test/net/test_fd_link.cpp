// FdLink (drivers/Linux/FdLink.hpp): the link driver over a descriptor that carries whole Ethernet frames.
//
// The wire here is a socket pair that keeps message boundaries (AF_UNIX, SOCK_SEQPACKET): one end is the driver's
// descriptor, the other is the test's. It behaves like a TAP device where it matters - one frame per read and per
// write, "try again" when its queue is full - and unlike one it reports its end as a read of length zero, which is
// how the test takes the wire away. No network device, no privilege, and the clock is the manual FuzzClock: the
// driver's own behaviour does not depend on the real one.
//
// The frames are built here from the RFCs' layouts (RFC 826 for ARP, RFC 791 and 768 for the datagram, RFC 1071 for
// the checksum) and not with the stack's writers: a test that asks the code under test what a frame looks like cannot
// disagree with it.

#include "HostEnvironment.hpp"
#include "StationFlow.hpp"
#include "kvasir/Net/drivers/Linux/FdLink.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <span>
#include <string>
#include <sys/socket.h>
#include <unistd.h>
#include <vector>

using namespace Kvasir::Net;
using NetFuzz::FuzzClock;

namespace {

int failures = 0;
int checks   = 0;

void check(bool               ok,
           std::string const& what) {
    ++checks;
    std::printf("  %-78s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

struct LinkSizing : BaseNetTraits {
    static constexpr TcpSizing     tcp{.connections = 2,
                                       .listeners   = 1,
                                       .rxBytes     = 1024,
                                       .txBytes     = 1024,
                                       .oooBlocks   = 4};
    static constexpr PacketSizing  packets{.count = 8, .largeSlots = 1};
    static constexpr UdpSizing     udp{.sockets = 2, .rxDatagrams = 4};
    static constexpr ServiceSizing services{.txStagingFrames = 4};
    static constexpr bool          faultInjection = true;
};

using LinkTraits = ResolvedTraits<LinkSizing>;

struct LinkConfig {
    using Traits = LinkTraits;

    static constexpr MacAddress       mac      = "02:00:00:00:00:01"_mac;
    static constexpr std::string_view hostname = "fdlink";
    static constexpr StaticIpConfig   ipConfig{"192.0.2.50"_ip,
                                               "192.0.2.1"_gateway,
                                               "255.255.255.0"_subnet_mask};
};

using Link = Kvasir::Linux::FdLink<FuzzClock, LinkConfig>;
static_assert(LinkDriver<Link>,
              "FdLink has the members every link driver has (LinkDriver.hpp)");

// And the concept refuses what is not a whole driver: FdLink with one member hidden behind something else.
struct WithoutOpenUdp : Link {
    using Link::Link;
    void openUdp() = delete;
};

struct WithoutReady : Link {
    using Link::Link;
    void ready(int) = delete;
};

struct WithoutPoolSize : Link {
    using Link::Link;

    struct Nothing {};

    static constexpr Nothing tcpPoolSize{};
};

static_assert(!LinkDriver<WithoutOpenUdp> && !LinkDriver<WithoutReady>
                && !LinkDriver<WithoutPoolSize> && !LinkDriver<int>,
              "a type without one of a driver's members is no LinkDriver");
using Bytes = std::vector<std::byte>;

// The addresses, spelled as octets: what goes on the wire.
constexpr std::array<std::uint8_t, 6> ourMac{0x02, 0, 0, 0, 0, 0x01};
constexpr std::array<std::uint8_t, 6> otherMac{0x02, 0, 0, 0, 0, 0x77};
constexpr std::array<std::uint8_t, 6> peerMac{0x02, 0, 0, 0, 0, 0x02};
constexpr std::array<std::uint8_t, 4> ourIp{192, 0, 2, 50};
constexpr std::array<std::uint8_t, 4> peerIp{192, 0, 2, 60};

constexpr std::size_t fullFrameBytes = 1514;   // 14 header + 1500 payload, no frame check sequence

// A frame under construction. Member functions and not functions on a vector parameter: clang's lifetime analysis
// takes any change to a container parameter for an invalidation of it.
struct Build {
    Bytes bytes{};

    void octets(std::span<std::uint8_t const> values) {
        for(auto const value : values) { bytes.push_back(static_cast<std::byte>(value)); }
    }

    void byte(std::uint8_t value) { bytes.push_back(static_cast<std::byte>(value)); }

    void word(std::uint16_t value) {
        byte(static_cast<std::uint8_t>(value >> 8));
        byte(static_cast<std::uint8_t>(value & 0xff));
    }

    void append(std::span<std::byte const> more) {
        bytes.insert(bytes.end(), more.begin(), more.end());
    }
};

[[nodiscard]] std::uint16_t get16(std::span<std::byte const> from,
                                  std::size_t                offset) {
    return static_cast<std::uint16_t>((std::to_integer<unsigned>(from[offset]) << 8)
                                      | std::to_integer<unsigned>(from[offset + 1]));
}

// RFC 1071: the one's complement of the one's complement sum of the 16-bit words.
[[nodiscard]] std::uint16_t internetChecksum(std::span<std::byte const> data,
                                             std::uint32_t              sum = 0) {
    for(std::size_t i = 0; i + 1 < data.size(); i += 2) { sum += get16(data, i); }
    if(data.size() % 2 != 0) { sum += std::to_integer<unsigned>(data.back()) << 8; }
    while((sum >> 16) != 0) { sum = (sum & 0xffff) + (sum >> 16); }
    return static_cast<std::uint16_t>(~sum);
}

// RFC 4443 section 4.1: an echo request from fe80::2 to the link-local address of the station under test.
[[nodiscard]] Bytes echoRequestToTheLinkLocalAddress() {
    std::array<std::uint8_t, 6> const  to{0x02, 0x00, 0x00, 0x00, 0x00, 0x01};
    std::array<std::uint8_t, 6> const  from{0x02, 0x00, 0x00, 0x00, 0x00, 0x02};
    std::array<std::uint8_t, 16> const source{0xfe, 0x80, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 2};
    std::array<std::uint8_t, 16> const
          ours{0xfe, 0x80, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0xff, 0xfe, 0, 0, 1};
    Build pseudo;
    pseudo.octets(source);
    pseudo.octets(ours);
    pseudo.word(0);
    pseudo.word(8);
    pseudo.word(0);
    pseudo.word(58);
    for(auto const value : {0x8000, 0x0000, 0x1234, 0x0001}) {
        pseudo.word(static_cast<std::uint16_t>(value));
    }
    Build frame;
    frame.octets(to);
    frame.octets(from);
    frame.word(0x86dd);
    frame.word(0x6000);
    frame.word(0);
    frame.word(8);
    frame.byte(58);
    frame.byte(64);
    frame.octets(source);
    frame.octets(ours);
    frame.word(0x8000);
    frame.word(internetChecksum(pseudo.bytes));
    frame.word(0x1234);
    frame.word(0x0001);
    return frame.bytes;
}

[[nodiscard]] bool isEchoReply6(Bytes const& frame) {
    return frame.size() >= 58 && get16(frame, 12) == 0x86dd && frame[20] == std::byte{58}
        && frame[54] == std::byte{129};
}

// RFC 826: "who has `target`? tell `sender`", to everyone.
[[nodiscard]] Bytes arpRequest(std::span<std::uint8_t const> senderMac,
                               std::span<std::uint8_t const> senderIp,
                               std::span<std::uint8_t const> target) {
    std::array<std::uint8_t, 6> const everyone{0xff, 0xff, 0xff, 0xff, 0xff, 0xff};
    std::array<std::uint8_t, 6> const nobody{};
    Build                             frame;
    frame.octets(everyone);
    frame.octets(senderMac);
    frame.word(0x0806);
    frame.word(1);        // hardware: Ethernet
    frame.word(0x0800);   // protocol: IPv4
    frame.byte(6);
    frame.byte(4);
    frame.word(1);   // request
    frame.octets(senderMac);
    frame.octets(senderIp);
    frame.octets(nobody);
    frame.octets(target);
    return frame.bytes;
}

// RFC 791 + RFC 768: one datagram from the peer to us, checksums right.
[[nodiscard]] Bytes udpToUs(std::uint16_t              destinationPort,
                            std::span<std::byte const> payload,
                            std::size_t                padTo = 0) {
    Build udp;
    udp.word(9001);
    udp.word(destinationPort);
    udp.word(static_cast<std::uint16_t>(8 + payload.size()));
    udp.word(0);
    udp.append(payload);

    // Pseudo header: source, destination, zero, protocol, UDP length (RFC 768).
    Build pseudo;
    pseudo.octets(peerIp);
    pseudo.octets(ourIp);
    pseudo.word(17);
    pseudo.word(static_cast<std::uint16_t>(udp.bytes.size()));
    std::uint32_t sum = 0;
    for(std::size_t i = 0; i < pseudo.bytes.size(); i += 2) { sum += get16(pseudo.bytes, i); }
    auto const checksum = internetChecksum(udp.bytes, sum);
    udp.bytes[6]        = static_cast<std::byte>(checksum >> 8);
    udp.bytes[7]        = static_cast<std::byte>(checksum & 0xff);

    Build ip;
    ip.byte(0x45);
    ip.byte(0);
    ip.word(static_cast<std::uint16_t>(20 + udp.bytes.size()));
    ip.word(0x1234);
    ip.word(0);
    ip.byte(64);
    ip.byte(17);
    ip.word(0);
    ip.octets(peerIp);
    ip.octets(ourIp);
    auto const headerChecksum = internetChecksum(ip.bytes);
    ip.bytes[10]              = static_cast<std::byte>(headerChecksum >> 8);
    ip.bytes[11]              = static_cast<std::byte>(headerChecksum & 0xff);

    Build frame;
    frame.octets(ourMac);
    frame.octets(peerMac);
    frame.word(0x0800);
    frame.append(ip.bytes);
    frame.append(udp.bytes);
    if(frame.bytes.size() < padTo) { frame.bytes.resize(padTo, std::byte{0}); }
    return frame.bytes;
}

// RFC 793 + RFC 791: a segment of a connection between our port 50000 and the peer's port 80, checksums right.
struct Tcp {
    std::uint8_t  flags{0x10};   // ACK
    std::uint32_t seq{};
    std::uint32_t acknowledged{};
    std::size_t   length{0};
};

[[nodiscard]] Bytes tcpBetween(bool       fromUs,
                               Tcp const& segment) {
    Build tcp;
    tcp.word(fromUs ? 50000 : 80);
    tcp.word(fromUs ? 80 : 50000);
    for(auto const value : {segment.seq, segment.acknowledged}) {
        tcp.word(static_cast<std::uint16_t>(value >> 16));
        tcp.word(static_cast<std::uint16_t>(value & 0xffff));
    }
    tcp.byte(0x50);
    tcp.byte(segment.flags);
    tcp.word(4096);
    tcp.word(0);
    tcp.word(0);
    tcp.append(Bytes(segment.length, std::byte{0x61}));

    Build ip;
    ip.byte(0x45);
    ip.byte(0);
    ip.word(static_cast<std::uint16_t>(20 + tcp.bytes.size()));
    ip.word(0x1234);
    ip.word(0);
    ip.byte(64);
    ip.byte(6);
    ip.word(0);
    ip.octets(fromUs ? ourIp : peerIp);
    ip.octets(fromUs ? peerIp : ourIp);
    auto const headerChecksum = internetChecksum(ip.bytes);
    ip.bytes[10]              = static_cast<std::byte>(headerChecksum >> 8);
    ip.bytes[11]              = static_cast<std::byte>(headerChecksum & 0xff);

    std::uint32_t sum = 6 + static_cast<std::uint32_t>(tcp.bytes.size());
    for(std::size_t i = 12; i < 20; i += 2) { sum += get16(ip.bytes, i); }
    auto const checksum = internetChecksum(tcp.bytes, sum);
    tcp.bytes[16]       = static_cast<std::byte>(checksum >> 8);
    tcp.bytes[17]       = static_cast<std::byte>(checksum & 0xff);

    Build frame;
    frame.octets(fromUs ? peerMac : ourMac);
    frame.octets(fromUs ? ourMac : peerMac);
    frame.word(0x0800);
    frame.append(ip.bytes);
    frame.append(tcp.bytes);
    return frame.bytes;
}

// The wire: a socket pair, the driver's end and the test's.
struct Wire {
    int ours{-1};
    int peer{-1};

    Wire() {
        std::array<int, 2> ends{};
        if(::socketpair(AF_UNIX, SOCK_SEQPACKET | SOCK_NONBLOCK | SOCK_CLOEXEC, 0, ends.data())
           == 0)
        {
            ours = ends[0];
            peer = ends[1];
        }
    }

    Wire(Wire const&)            = delete;
    Wire& operator=(Wire const&) = delete;

    ~Wire() {
        if(ours >= 0) { ::close(ours); }
        closePeer();
    }

    void closePeer() {
        if(peer >= 0) { ::close(peer); }
        peer = -1;
    }

    // The driver's end takes about two frames before it says "try again".
    void makeOursNarrow() const {
        int const smallest = 1;   // the kernel raises it to its minimum
        (void)::setsockopt(ours, SOL_SOCKET, SO_SNDBUF, &smallest, sizeof(smallest));
    }

    [[nodiscard]] bool send(Bytes const& frame) const {
        return ::write(peer, frame.data(), frame.size()) == static_cast<ssize_t>(frame.size());
    }

    // Everything the driver has written since the last call, in order.
    [[nodiscard]] std::vector<Bytes> drain() const {
        std::vector<Bytes> frames;
        while(auto frame = take()) { frames.push_back(std::move(*frame)); }
        return frames;
    }

    [[nodiscard]] std::optional<Bytes> take() const {
        Bytes      frame(2048);
        auto const count = ::read(peer, frame.data(), frame.size());
        if(count <= 0) { return std::nullopt; }
        frame.resize(static_cast<std::size_t>(count));
        return frame;
    }
};

struct Fixture {
    Wire wire;
    Link link{NetFuzz::testKey()};

    Fixture() {
        FuzzClock::reset();
        link.faults().disarm();
    }

    [[nodiscard]] std::uint32_t counter(std::string_view name) const {
        std::uint32_t found = 0;
        forEachCounter(link.stack.host.stats, [&](std::string_view field, std::uint32_t value) {
            if(field == name) { found = value; }
        });
        return found;
    }

    // Attach, then let the stack say what it says on a new link by itself (multicast reports, the probe for its
    // link-local address, router solicitations) and take that off the wire: what a test sees afterwards is an
    // answer to what the test did.
    void up(std::optional<MacAddress> mac = std::nullopt) {
        link.attach(wire.ours, mac);
        for(int second = 0; second < 30; ++second) {
            FuzzClock::advance(std::chrono::seconds{1});
            link.poll();
            startUpFrames += wire.drain().size();
        }
    }

    std::size_t startUpFrames{0};

    // Our hardware address for the peer's, without an exchange: setup, not the behaviour under test.
    void knowThePeer() {
        link.stack.arp.insert(Ipv4Address{"192.0.2.60"}, "02:00:00:00:00:02"_mac, FuzzClock::now());
    }
};

[[nodiscard]] bool isArpReplyTo(Bytes const&                  frame,
                                std::span<std::uint8_t const> senderMac,
                                std::span<std::uint8_t const> askerMac) {
    // RFC 826: the reply swaps the pairs, puts the answer in the sender hardware field and goes to the asker.
    Build expected;
    expected.octets(askerMac);
    expected.octets(senderMac);
    expected.word(0x0806);
    expected.word(1);
    expected.word(0x0800);
    expected.byte(6);
    expected.byte(4);
    expected.word(2);   // reply
    expected.octets(senderMac);
    expected.octets(ourIp);
    expected.octets(askerMac);
    expected.octets(peerIp);
    return frame.size() >= expected.bytes.size()
        && std::equal(expected.bytes.begin(), expected.bytes.end(), frame.begin());
}

// RFC 5227 section 2.3: a request to everybody, sender and target address both ours.
[[nodiscard]] bool isAnnouncement(Bytes const& frame) {
    Build expected;
    for(int k = 0; k < 6; ++k) { expected.byte(0xff); }
    expected.octets(ourMac);
    expected.word(0x0806);
    expected.word(1);
    expected.word(0x0800);
    expected.byte(6);
    expected.byte(4);
    expected.word(1);   // request
    expected.octets(ourMac);
    expected.octets(ourIp);
    for(int k = 0; k < 6; ++k) { expected.byte(0); }
    expected.octets(ourIp);
    return frame.size() >= expected.bytes.size()
        && std::equal(expected.bytes.begin(), expected.bytes.end(), frame.begin());
}

// ---------------------------------------------------------------------------

// The ARP frames among `frames`: the stack also speaks for itself (neighbour discovery, multicast reports), and
// a test that counts frames counts those too.
[[nodiscard]] std::vector<Bytes> arpIn(std::vector<Bytes> const& frames) {
    std::vector<Bytes> found;
    for(auto const& frame : frames) {
        if(frame.size() >= 14 && get16(frame, 12) == 0x0806) { found.push_back(frame); }
    }
    return found;
}

void testWithoutADescriptorTheLinkIsDown() {
    Fixture f;
    check(!f.link.ready(), "a link without a descriptor is not ready");
    check(!f.link.openUdp(9000), "and opens no socket");
    check(!f.link.tcpListen(8080), "and listens on nothing");
    f.link.poll();
    check(f.counter("frames_received") == 0 && f.link.health().framesRead == 0,
          "and a pass does nothing");
    check(!f.link.wait(std::chrono::milliseconds{0}), "and waiting on it is only a sleep");
}

void testAttachBringsTheLinkUpWithItsAddresses() {
    Fixture f;
    f.link.attach(f.wire.ours);
    check(f.link.ready(), "attached, the link is ready");
    check(f.link.host.mac == "02:00:00:00:00:01"_mac, "with the configured hardware address");
    check(f.link.host.ip == Ipv4Address{"192.0.2.50"}, "the configured address");
    check(
      f.link.host.v6LinkLocal.isUnspecified(),
      "and no link-local address: nobody has been asked whether he has it (RFC 4862 section 5.4)");
    check(f.wire.drain().empty(), "attaching alone writes nothing: frames leave in a pass");
    std::chrono::milliseconds waited{0};
    // Somebody asks it all the time: a tentative address is answered on by nobody (RFC 4862 section 5.4).
    auto const answersToAnEcho = [&] {
        f.link.stack.ndp.insert(Ipv6Address{"fe80::2"}, "02:00:00:00:00:02"_mac, FuzzClock::now());
        check(f.wire.send(echoRequestToTheLinkLocalAddress()), "an echo request is on the wire");
        f.link.poll();
        return std::ranges::count_if(f.wire.drain(), isEchoReply6);
    };
    std::ptrdiff_t early = 0;
    while(f.link.host.v6LinkLocal.isUnspecified() && waited < std::chrono::seconds{3}) {
        FuzzClock::advance(std::chrono::milliseconds{10});
        waited += std::chrono::milliseconds{10};
        auto const answers = answersToAnEcho();
        if(f.link.host.v6LinkLocal.isUnspecified()) { early += answers; }
    }
    check(early == 0,
          "nothing answers on the link-local address before its test has ended, not "
            + std::to_string(early) + " times");
    FuzzClock::advance(std::chrono::milliseconds{10});
    check(answersToAnEcho() == 1, "and an echo request to it is answered from then on");
    check(f.link.host.v6LinkLocal == Ipv6Address{"fe80::ff:fe00:1"}
            && waited > std::chrono::seconds{1},
          "it has the one made from the hardware address (RFC 4291 appendix A) once its test has "
          "ended ("
            + std::to_string(waited.count()) + " ms)");

    Fixture g;
    g.up("02:00:00:00:00:77"_mac);
    check(g.link.host.mac == "02:00:00:00:00:77"_mac,
          "a hardware address given to attach replaces it");
    check(g.link.host.v6LinkLocal == Ipv6Address{"fe80::ff:fe00:77"},
          "in the link-local address too");
    check(g.startUpFrames > 0, "the stack announces itself on the new link");
    check(g.wire.send(arpRequest(peerMac, peerIp, ourIp)),
          "an ARP request for our address is on the wire");
    g.link.poll();
    auto const replies = arpIn(g.wire.drain());
    check(replies.size() == 1 && isArpReplyTo(replies[0], otherMac, peerMac),
          "and is answered from the replaced address");
}

void testAFrameInIsAnsweredOut() {
    Fixture f;
    f.up();
    auto const readBefore    = f.link.health().framesRead;
    auto const writtenBefore = f.link.health().framesWritten;
    check(writtenBefore == f.startUpFrames,
          "every frame the wire carried so far is one counted write");

    check(f.wire.send(arpRequest(peerMac, peerIp, ourIp)),
          "an ARP request for our address is on the wire");
    check(f.link.wait(std::chrono::milliseconds{0}), "waiting says the descriptor has something");
    f.link.poll();
    check(f.counter("frames_received") == 1, "one pass hands it to the stack");
    auto const frames = f.wire.drain();
    check(frames.size() == 1, "and the answer, nothing else, leaves in the same pass");
    check(!frames.empty() && frames[0].size() == 42,
          "as an ARP frame of 42 bytes: the driver pads nothing");
    check(!frames.empty() && isArpReplyTo(frames[0], ourMac, peerMac),
          "saying our hardware address to the asker");
    check(f.link.health().framesRead == readBefore + 1
            && f.link.health().framesWritten == writtenBefore + 1,
          "one frame read and one written are counted");
    check(!f.link.wait(std::chrono::milliseconds{0}),
          "after which waiting finds the descriptor idle");
}

void testADatagramReachesItsSocketAndOneGoesBack() {
    Fixture f;
    f.up();
    f.knowThePeer();
    auto socket = f.link.openUdp(9000);
    check(static_cast<bool>(socket), "a socket opens on the ready link");

    std::array<std::byte, 5> const hello{std::byte{'h'},
                                         std::byte{'e'},
                                         std::byte{'l'},
                                         std::byte{'l'},
                                         std::byte{'o'}};
    check(f.wire.send(udpToUs(9000, hello)), "a datagram for the socket is on the wire");
    f.link.poll();
    auto datagram = socket.receive();
    check(datagram.has_value(), "the socket has it after one pass");
    check(datagram && std::ranges::equal(datagram->pkt.data(), hello), "with its payload");
    check(f.link.health().rxCopied == 0, "and it was read into a pool packet, not copied");

    check(ok(socket.sendTo(UdpEndpoint{IpAddr{Ipv4Address{"192.0.2.60"}}, 9001},
                           std::span<std::byte const>{hello})),
          "a datagram to the peer is taken");
    f.link.poll();
    auto const frames = f.wire.drain();
    check(frames.size() == 1 && frames[0].size() == 14 + 20 + 8 + hello.size(),
          "and is on the wire after the pass");
    Bytes const sent      = frames.empty() ? Bytes(64) : frames[0];
    bool const  addressed = std::equal(peerMac.begin(),
                                       peerMac.end(),
                                       sent.begin(),
                                       [](std::uint8_t octet, std::byte on) {
                                          return static_cast<std::byte>(octet) == on;
                                       })
                         && get16(sent, 12) == 0x0800 && get16(sent, 34) == 9000
                         && get16(sent, 36) == 9001;
    check(addressed, "to the peer's hardware address, from port 9000 to port 9001");
    check(std::equal(hello.begin(), hello.end(), sent.begin() + 42), "carrying the payload");
}

void testFramesTheLinkCannotCarryAreDroppedAndCounted() {
    Fixture f;
    f.up();
    auto socket = f.link.openUdp(9000);

    // Ten bytes: not even an Ethernet header.
    check(f.wire.send(Bytes(10, std::byte{0xff})), "a ten-byte frame is on the wire");
    f.link.poll();
    check(f.link.health().rxRunts == 1, "it is counted as a runt");
    check(f.counter("frames_received") == 0, "and never reaches the stack");

    // The largest frame the link carries, and one byte more.
    std::array<std::byte, 1> const one{std::byte{0x5a}};
    auto const                     full = udpToUs(9000, one, fullFrameBytes);
    auto                           over = full;
    over.push_back(std::byte{0});
    check(full.size() == 1514 && over.size() == 1515, "a full-size frame and one a byte longer");

    check(f.wire.send(over), "the longer one is on the wire");
    f.link.poll();
    check(f.link.health().rxOversize == 1, "it is counted as oversize");
    check(f.counter("frames_received") == 0, "and not handed up cut to size");

    check(f.wire.send(full), "the full-size one is on the wire");
    f.link.poll();
    check(f.counter("frames_received") == 1, "it reaches the stack");
    check(f.link.health().rxOversize == 1 && f.link.health().rxRunts == 1,
          "and is counted as neither");
    check(f.link.healthy(), "none of this is a failure of the link");
}

void testAFrameCutShortIsNotCompletedFromTheBuffer() {
    // A datagram whose IP header promises 100 payload bytes, of which the wire carries 20. What the stack is handed
    // must end where the frame ended: the rest of the packet slot holds whatever an earlier frame left there.
    Fixture f;
    f.up();
    auto socket = f.link.openUdp(9000);

    // First a full-size frame of 0xEE through the same pool, so that the slots are not empty.
    std::array<std::byte, 1400> filler{};
    filler.fill(std::byte{0xee});
    check(f.wire.send(udpToUs(9000, filler)), "a large datagram is on the wire");
    f.link.poll();
    auto first = socket.receive();
    check(first && first->pkt.data().size() == filler.size(), "and arrives whole");
    first.reset();

    std::array<std::byte, 100> promised{};
    promised.fill(std::byte{0x11});
    auto cut = udpToUs(9000, promised);
    cut.resize(14 + 20 + 8 + 20);
    auto const malformedBefore = f.counter("frames_dropped_malformed");
    check(f.wire.send(cut), "a datagram cut short behind its headers is on the wire");
    f.link.poll();
    check(!socket.receive().has_value(), "no datagram comes out of it");
    check(f.counter("frames_dropped_malformed") == malformedBefore + 1,
          "it is dropped as malformed: its length says more than the frame holds");
}

void testAFullDescriptorHoldsFramesBackWithoutLosingOrReorderingThem() {
    Fixture f;
    f.wire.makeOursNarrow();
    f.up();
    f.knowThePeer();
    // A service port: a bulk port's datagrams stop before the ring is full (testASourceLeavesPartOfTheRing).
    auto       socket        = f.link.openUdp(9000, PortClass::service);
    auto const writtenBefore = f.link.health().framesWritten;
    auto const refusedBefore = f.link.health().txRefused;
    auto const dropsBefore   = f.link.health().stageDrops;

    // Datagrams numbered in their first two bytes, sent while nobody reads the other end.
    constexpr int              datagrams = 48;
    std::vector<std::uint16_t> taken;
    int                        refusedSends = 0;
    std::array<std::byte, 600> payload{};
    UdpEndpoint const          peer{IpAddr{Ipv4Address{"192.0.2.60"}}, 9001};
    for(int i = 0; i < datagrams; ++i) {
        payload[0] = static_cast<std::byte>(i >> 8);
        payload[1] = static_cast<std::byte>(i & 0xff);
        if(ok(socket.sendTo(peer, std::span<std::byte const>{payload}))) {
            taken.push_back(static_cast<std::uint16_t>(i));
        } else {
            ++refusedSends;
        }
        f.link.poll();
    }
    check(f.link.health().txRefused > refusedBefore,
          "the descriptor said \"try again\" at least once");
    check(f.link.txStage.full(), "the frames it did not take are staged, up to the ring's size");
    check(refusedSends > 0 && taken.size() + static_cast<std::size_t>(refusedSends) == datagrams,
          "and a send into the full ring is refused to the caller");
    check(f.link.health().stageDrops - dropsBefore == static_cast<std::uint32_t>(refusedSends),
          "each refusal counted as a staging drop");
    check(f.link.ready() && f.link.healthy(), "a full queue is not a failure: the link stays up");
    check(!f.link.wait(std::chrono::milliseconds{0}),
          "waiting finds nothing to do while the queue stays full");

    // Now the other end reads, and the driver gets its passes.
    std::vector<std::uint16_t> arrived;
    std::size_t                framesArrived = 0;
    for(auto const& frame : f.wire.drain()) {
        ++framesArrived;
        if(frame.size() == 14 + 20 + 8 + payload.size() && get16(frame, 12) == 0x0800) {
            arrived.push_back(get16(frame, 42));
        }
    }
    check(f.link.wait(std::chrono::milliseconds{0}),
          "once the other end has read, waiting says the descriptor can take a staged frame");
    for(int pass = 0; pass < 4 * datagrams; ++pass) {
        for(auto const& frame : f.wire.drain()) {
            ++framesArrived;
            if(frame.size() == 14 + 20 + 8 + payload.size() && get16(frame, 12) == 0x0800) {
                arrived.push_back(get16(frame, 42));
            }
        }
        f.link.poll();
    }
    check(arrived == taken,
          "every datagram that was taken arrives, once, in the order it was sent");
    check(f.link.txStage.empty(), "and the staging ring is empty again");
    check(f.link.health().framesWritten - writtenBefore == framesArrived,
          "with one write counted per frame that arrived");
}

// Behind a full descriptor what a bulk port sends of its own accord stops at its part of the staging ring
// (PacketPool::sourceFrames), and the rest is there for an answer.
void testASourceLeavesPartOfTheRing() {
    constexpr std::size_t part = PacketPool<LinkTraits>::sourceFrames;
    static_assert(part < LinkTraits::txStagingFrames);
    Fixture f;
    f.wire.makeOursNarrow();
    f.up();
    f.knowThePeer();
    auto              socket = f.link.openUdp(9000);
    UdpEndpoint const peer{IpAddr{Ipv4Address{"192.0.2.60"}}, 9001};
    auto const        dropsBefore   = f.link.health().stageDrops;
    auto const        refusedBefore = f.counter("udp_send_refused");

    std::array<std::byte, 600> payload{};
    std::uint32_t              refusedSends = 0;
    for(int i = 0; i < 48; ++i) {
        if(!ok(socket.sendTo(peer, std::span<std::byte const>{payload}))) { ++refusedSends; }
        f.link.poll();
    }
    check(f.link.txStage.size() == part,
          "a source behind a full descriptor stages its part of the ring");
    check(refusedSends > 0 && f.counter("udp_send_refused") - refusedBefore == refusedSends,
          "what is past it is refused to the caller, and counted");
    check(f.link.health().stageDrops == dropsBefore,
          "none of it reaches the ring to be dropped there");

    check(f.wire.send(udpToUs(9000, std::span<std::byte const>{payload}.first(20))),
          "a datagram for the same port is on the wire");
    f.link.poll();
    check(socket.receive().has_value()
            && ok(socket.sendTo(peer, std::span<std::byte const>{payload})),
          "one taken, one is sent past the source's part");
    check(f.link.txStage.size() == part + 1
            && !ok(socket.sendTo(peer, std::span<std::byte const>{payload})),
          "and one only");
}

void testALostWireTakesTheLinkDownAndANewOneBringsItBack() {
    Fixture f;
    f.up();
    f.knowThePeer();
    auto const generation = f.link.stack.linkGeneration();

    f.wire.closePeer();
    f.link.poll();
    check(!f.link.ready(), "the other end gone, the link is down after one pass");
    check(f.link.health().descriptorFailures == 1 && !f.link.healthy(),
          "counted as a descriptor failure");
    check(f.link.stack.linkGeneration() == generation + 1,
          "and the stack was told (its link generation moved)");
    check(!f.link.openUdp(9000), "no socket opens on the dead link");
    f.link.poll();
    check(f.link.health().descriptorFailures == 1, "and further passes leave it alone");
    check(f.link.detach() == f.wire.ours, "detach gives the descriptor back");

    Wire second;
    f.link.attach(second.ours);
    check(f.link.ready(), "a new descriptor brings the link up again");
    check(second.send(arpRequest(peerMac, peerIp, ourIp)), "an ARP request on the new wire");
    f.link.poll();
    auto const heard   = arpIn(second.drain());
    auto const replies = std::ranges::count_if(heard, [](Bytes const& frame) {
        return isArpReplyTo(frame, ourMac, peerMac);
    });
    check(replies == 1, "is answered");
    check(std::ranges::count_if(heard, isAnnouncement) == 1 && heard.size() == 2,
          "the address is announced there once so far, and nothing else said in ARP");
}

void testDetachDropsWhatWasStaged() {
    Fixture f;
    f.wire.makeOursNarrow();
    f.up();
    f.knowThePeer();
    auto                             socket = f.link.openUdp(9000);
    std::array<std::byte, 600> const payload{};
    UdpEndpoint const                peer{IpAddr{Ipv4Address{"192.0.2.60"}}, 9001};
    for(int i = 0; i < 16; ++i) {
        (void)socket.sendTo(peer, std::span<std::byte const>{payload});
        f.link.poll();
    }
    check(!f.link.txStage.empty(), "frames are staged behind a full descriptor");
    auto const generation = f.link.stack.linkGeneration();
    auto const staged     = f.link.txStage.size();
    auto const lost       = f.link.health().stageLost;
    check(f.link.detach() == f.wire.ours, "detach gives the descriptor back");
    check(!f.link.ready() && f.link.descriptor() == -1, "the link is down");
    check(f.link.txStage.empty(), "the staged frames went with it");
    check(f.link.health().stageLost - lost == staged, "each of them counted as lost (stage_lost)");
    check(f.link.stack.linkGeneration() == generation + 1, "and the stack was told");
    check(f.link.health().descriptorFailures == 0, "which is not a failure");
}

void testInjectedDropsAreCountedApart() {
    Fixture f;
    f.up();

    f.link.faults().arm(FaultKind::rxDrop, 1);
    check(f.wire.send(arpRequest(peerMac, peerIp, ourIp)),
          "an ARP request with a receive drop armed");
    f.link.poll();
    check(f.link.health().rxInjectedDrops == 1 && f.counter("frames_received") == 0,
          "is dropped before the stack and counted");
    check(f.wire.drain().empty(), "and not answered");

    f.link.faults().arm(FaultKind::txDrop, 1);
    check(f.wire.send(arpRequest(peerMac, peerIp, ourIp)),
          "the same request with a transmit drop armed");
    f.link.poll();
    check(f.counter("frames_received") == 1, "reaches the stack");
    check(f.link.health().injectedDrops == 1 && f.wire.drain().empty(),
          "and its answer is dropped and counted");

    check(f.wire.send(arpRequest(peerMac, peerIp, ourIp)), "with nothing armed");
    f.link.poll();
    check(arpIn(f.wire.drain()).size() == 1, "the request is answered again");
    f.link.faults().disarm();
}

// What an observer on the link was shown.
struct Seen {
    std::vector<Bytes> in;
    std::vector<Bytes> out;

    void frame(std::span<std::byte const> bytes,
               Kvasir::Linux::Direction   direction) {
        auto& list = direction == Kvasir::Linux::Direction::in ? in : out;
        list.emplace_back(bytes.begin(), bytes.end());
    }
};

void testTheObserverSeesEveryFrameAsTheWireCarriedIt() {
    Fixture f;
    Seen    seen;
    f.link.observer = decltype(f.link.observer)::bind<&Seen::frame>(seen);
    f.link.attach(f.wire.ours);

    // The stack's own frames on the new link: each one written is shown once, byte for byte.
    std::vector<Bytes> carried;
    for(int second = 0; second < 30; ++second) {
        FuzzClock::advance(std::chrono::seconds{1});
        f.link.poll();
        for(auto& frame : f.wire.drain()) { carried.push_back(std::move(frame)); }
    }
    check(!carried.empty() && seen.out == carried,
          "every frame written is shown, in order and unchanged");
    check(seen.in.empty(), "and nothing is shown as read while nothing arrived");

    auto const request = arpRequest(peerMac, peerIp, ourIp);
    auto const runt    = Bytes(10, std::byte{0xff});
    check(f.wire.send(request) && f.wire.send(runt), "an ARP request and a runt are on the wire");
    f.link.poll();
    check(seen.in.size() == 2 && seen.in[0] == request && seen.in[1] == runt,
          "both are shown as read - the runt too, although the stack never sees it");
    auto const replies = f.wire.drain();
    check(replies.size() == 1 && seen.out.size() == carried.size() + 1
            && seen.out.back() == replies[0],
          "and the answer is shown as written");

    // A frame fault injection drops was never on the wire: it is not shown.
    f.link.faults().arm(FaultKind::txDrop, 1);
    check(f.wire.send(request), "the request again, with a transmit drop armed");
    f.link.poll();
    check(seen.in.size() == 3 && seen.out.size() == carried.size() + 1,
          "the request is shown, the dropped answer is not");
    f.link.faults().disarm();
}

// The link watched from the stack to the wire (StationFlow.hpp).
struct Judged {
    Fixture                       f;
    std::vector<std::string_view> found;
    WireCheck::StationFlow<Link>  flow{
      f.link,
      {},
      [] {
          return std::chrono::duration_cast<WireCheck::FlowCheck::Time>(
            FuzzClock::now().time_since_epoch());
      },
      [this](std::string_view rule, std::span<std::byte const>) { found.push_back(rule); }};
    Link::UdpSocket socket{};

    void frame(std::span<std::byte const> bytes,
               Kvasir::Linux::Direction   direction) {
        flow.onWire(bytes, direction == Kvasir::Linux::Direction::out);
    }

    explicit Judged(bool narrow = true) {
        f.link.observer = decltype(f.link.observer)::bind<&Judged::frame>(*this);
        if(narrow) { f.wire.makeOursNarrow(); }
        f.up();
        f.knowThePeer();
        socket = f.link.openUdp(9000, PortClass::service);
    }

    // `count` datagrams, each with a number, and the driver's pass after each while `polled`.
    void send(int  count,
              bool polled = true) {
        for(int i = 0; i < count; ++i) {
            payload_[0] = static_cast<std::byte>(++sent_);
            (void)socket.sendTo(UdpEndpoint{IpAddr{Ipv4Address{"192.0.2.60"}}, 9001},
                                std::span<std::byte const>{payload_});
            if(polled) { pass(); }
        }
    }

    void pass() {
        f.link.poll();
        flow.passed();
    }

    // A frame as if the stack had made it, into the driver's ring; and one as if the descriptor had carried it here.
    void make(Bytes const& bytes) {
        auto packet = f.link.host.pool->allocate(bytes.size());
        std::ranges::copy(bytes, packet.data().begin());
        (void)f.link.stack.host.packetSink(std::move(packet));
    }

    void hears(Bytes const& bytes) { flow.onWire(bytes, false); }

    // The connection of tcpBetween() open, 200 octets sent: ours from 1001, the peer's next 5001.
    void openAndSend() {
        make(tcpBetween(true, {.flags = 0x02, .seq = 1000}));
        f.link.poll();
        hears(tcpBetween(false, {.flags = 0x12, .seq = 5000, .acknowledged = 1001}));
        make(tcpBetween(true, {.seq = 1001, .acknowledged = 5001}));
        make(tcpBetween(true, {.seq = 1001, .acknowledged = 5001, .length = 100}));
        make(tcpBetween(true, {.seq = 1101, .acknowledged = 5001, .length = 100}));
        f.link.poll();
    }

    [[nodiscard]] bool only(std::string_view rule) const {
        return !found.empty()
            && std::ranges::all_of(found, [&](auto const& each) { return each == rule; });
    }

private:
    std::array<std::byte, 600> payload_{};
    std::uint8_t               sent_{0};
};

void testWhatTheDriverTookIsFollowedToTheWire() {
    using WireCheck::MadeFrames;
    {
        Judged j;
        j.send(48);
        check(j.f.link.txStage.full() && j.flow.most() == LinkTraits::txStagingFrames,
              "behind a full descriptor the staging ring fills");
        for(int pass = 0; pass < 50; ++pass) { j.pass(); }
        check(j.found.empty(), "what waits there while the descriptor takes nothing is no finding");
        for(int pass = 0; pass < 50; ++pass) {
            (void)j.f.wire.drain();
            j.pass();
        }
        check(j.f.link.txStage.empty() && j.found.empty(), "nor is anything once it has left");
        j.f.link.faults().arm(FaultKind::txDrop, 1);
        j.send(3);
        j.f.link.faults().disarm();
        check(j.f.link.health().injectedDrops == 1 && j.found.empty(),
              "a frame fault injection drops is counted, and no finding");
        j.send(16);
        auto const lost = j.f.link.health().stageLost;
        (void)j.f.link.detach();
        j.flow.passed();
        check(j.f.link.health().stageLost > lost && j.found.empty(),
              "nor are those the link takes with it as it goes down");
        j.f.link.attach(j.f.wire.ours);
        j.send(8);
        (void)j.f.link.detach();
        j.f.link.attach(j.f.wire.ours);
        j.make(tcpBetween(true, {.seq = 1001, .acknowledged = 5001, .length = 100}));
        for(int pass = 0; pass < 50; ++pass) {
            (void)j.f.wire.drain();
            j.pass();
        }
        check(j.f.link.txStage.empty() && j.found.empty(),
              "nor is what is made on the next link before a pass");
    }
    for(std::uint32_t const newer : {5101U, 5001U}) {
        // TxStagingRing::supersede, as the stack does it: the newest frame into the place of an older one.
        Judged j{false};
        auto&  ring = j.f.link.txStage;
        j.make(tcpBetween(true, {.seq = 1001, .acknowledged = 5001, .length = 100}));
        j.make(tcpBetween(true, {.seq = 1101, .acknowledged = 5001}));
        auto const older = ring.newest();
        j.make(tcpBetween(true, {.seq = 1101, .acknowledged = 5001, .length = 100}));
        j.make(tcpBetween(true, {.seq = 1101, .acknowledged = newer}));
        check(ring.supersede(older) && ring.size() == 3,
              "an acknowledgement takes an older one's place");
        j.pass();
        check(ring.empty() && j.found.empty(),
              newer == 5001U ? "the same acknowledgement again: no finding"
                             : "one that acknowledges more: no finding");
    }
    {
        // The address goes, with frames from it staged (HostContext::dropStagedFromGoneSource).
        Judged j;
        j.send(3, false);
        auto&             host   = j.f.link.stack.host;
        auto const        held   = host.ip;
        std::size_t const staged = j.f.link.txStage.size();
        host.ip                  = Ipv4Address{"192.0.2.99"};
        host.dropStagedFromGoneSource();
        j.pass();
        host.ip = held;
        check(staged == 3 && host.stats.stagedSourceGone == 3 && j.f.link.txStage.empty()
                && j.found.empty(),
              "frames from an address that went are dropped, counted, and no finding");
    }
    {
        Judged j;
        j.send(2, false);
        j.f.link.txStage.pop();
        j.pass();
        check(j.only(MadeFrames::lost),
              "a frame dropped from the ring uncounted is found by the next");
    }
    {
        Judged j;
        j.send(1, false);
        j.f.link.txStage.pop();
        j.pass();
        check(j.only(MadeFrames::lost), "and the last one by the empty ring");
    }
    {
        Judged j;
        j.send(1, false);
        for(int pass = 0; pass < 2; ++pass) { j.flow.passed(); }
        check(j.found.empty(), "a frame that waits as long as a full ring takes to empty: clean");
        j.flow.passed();
        check(j.only(MadeFrames::kept), "longer, with nothing refused: found");
    }
}

void testWhatIsSentIsJudgedAsItIsMade() {
    using WireCheck::FlowCheck;
    Tcp const again{.seq = 1001, .acknowledged = 5001, .length = 100};
    {
        // Sent again before the peer's answers came, on the wire behind both of them and a segment between the two.
        Judged j{false};
        j.openAndSend();
        j.make(tcpBetween(true, {.seq = 1201, .acknowledged = 5001, .length = 100}));
        j.make(tcpBetween(true, again));
        j.hears(tcpBetween(false, {.seq = 5001, .acknowledged = 1101}));
        auto const front = j.f.link.txStage.front()->data();
        j.flow.onWire(front, true);
        j.f.link.txStage.pop();
        j.hears(tcpBetween(false, {.seq = 5001, .acknowledged = 1201}));
        j.pass();
        check(j.f.link.txStage.empty() && j.found.empty(),
              "data sent again, made before the acknowledgement and written behind it: clean");
    }
    {
        // Sent again behind the answer, the one thing the peer said since: on the wire it might have been made before.
        Judged j{false};
        j.openAndSend();
        j.hears(tcpBetween(false, {.seq = 5001, .acknowledged = 1101}));
        j.make(tcpBetween(true, again));
        j.pass();
        check(j.only(FlowCheck::resentBelowAck), "made behind it: found");
    }
    {
        // The peer filled the window before it acknowledges, and the stack acknowledged nothing of that: it takes an
        // acknowledgement from the right edge all the same (Tcp::acceptability).
        Judged j{false};
        j.openAndSend();
        for(std::uint32_t octet = 0; octet < 4096; octet += 1024) {
            j.hears(tcpBetween(false, {.seq = 5001 + octet, .acknowledged = 1001, .length = 1024}));
        }
        j.hears(tcpBetween(false, {.seq = 5001 + 4096, .acknowledged = 1101}));
        j.make(tcpBetween(true, again));
        j.pass();
        check(j.only(FlowCheck::resentBelowAck),
              "made behind one from the right edge of the window: found");
    }
}

void testAPassReadsABoundedNumberOfFrames() {
    Fixture f;
    f.up();
    auto const    readBefore = f.link.health().framesRead;
    constexpr int flood      = 3 * Link::receiveBatchFrames;
    int           sent       = 0;
    for(int i = 0; i < flood; ++i) {
        if(f.wire.send(arpRequest(peerMac, peerIp, ourIp))) { ++sent; }
    }
    check(sent == flood, "a flood of ARP requests is on the wire");
    f.link.poll();
    check(f.link.health().framesRead - readBefore
            == static_cast<std::uint32_t>(Link::receiveBatchFrames),
          "one pass reads its batch and comes back");
    f.link.poll();
    f.link.poll();
    check(f.link.health().framesRead - readBefore == static_cast<std::uint32_t>(flood),
          "the rest follows in later passes");
}

}   // namespace

int main() {
    // What a case provokes on purpose (the shim fails a warning no test expected): a descriptor that fails.
    UcLogShim::allow("fdlink: the descriptor failed");
    std::printf("FdLink\n");
    testWithoutADescriptorTheLinkIsDown();
    testAttachBringsTheLinkUpWithItsAddresses();
    testAFrameInIsAnsweredOut();
    testADatagramReachesItsSocketAndOneGoesBack();
    testFramesTheLinkCannotCarryAreDroppedAndCounted();
    testAFrameCutShortIsNotCompletedFromTheBuffer();
    testAFullDescriptorHoldsFramesBackWithoutLosingOrReorderingThem();
    testASourceLeavesPartOfTheRing();
    testALostWireTakesTheLinkDownAndANewOneBringsItBack();
    testDetachDropsWhatWasStaged();
    testInjectedDropsAreCountedApart();
    testTheObserverSeesEveryFrameAsTheWireCarriedIt();
    testAPassReadsABoundedNumberOfFrames();
    testWhatTheDriverTookIsFollowedToTheWire();
    testWhatIsSentIsJudgedAsItIsMade();

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

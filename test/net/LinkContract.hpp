#pragma once
// One behaviour contract for every link driver (LinkDriver.hpp): the same checks, run against each driver on its own
// chip model or wire by one test_link_contract_<driver>.cpp each. The shape is a concept and the compiler checks it;
// what the members do is behaviour, and nothing checked that the five drivers do the same thing with them - the
// connect timeout was dropped by every driver's own copy of connectTcp once, and no test called those copies.
//
// A rig puts one driver in front of its model and says what the test can do to the model:
//
//   using Driver, Clock;                     the driver, and the model's manual clock
//   static constexpr std::string_view name;
//   static constexpr bool readyFollowsLink;  ready() goes false with the medium (TC6 keeps it: its link is
//                                            the PLCA beacon, and the chip still sends and receives without one)
//   static constexpr bool restarts;          the driver re-initialises a chip that stopped answering (FdLink has
//                                            no chip: the application attaches the descriptor)
//   static constexpr bool countsInjectedTx;  an injected transmit loss has its own counter, apart from a real one
//   static constexpr bool toldOfLoss;        a lost medium is NetStack::onLinkLost (the wired drivers: a cable may
//                                            be in another network now); the radio tells the stack only of another
//                                            network, and an association lost and found again keeps both
//   Rig();                                   fresh models, the driver constructed and not yet polled
//   Driver& driver();
//   void pass();                             one main-loop pass: poll, the bus's turn, the clock a step on
//   void start();                            what brings the medium up (attach the descriptor, join the network)
//   void inject(Bytes const&);               a frame arrives from the wire
//   std::vector<Bytes> sent();               the frames that left on the wire since the last call
//   void loseLink(); void restoreLink();     the medium goes away and comes back
//   void holdTransmit(bool);                 the chip takes no frame off the driver (no credit, a full queue)
//   static constexpr bool readsWhileHeld;    ... and the driver takes in what comes meanwhile
//   bool transfersTakeTime(bool);            the driver finds the end of a transfer a pass later, so that a frame stays
//                                            under way between two passes; false: a frame goes whole within a call
//   static constexpr std::size_t leavesAfterItsAddress;
//                                            the frames a driver can have begun with between two passes, and must finish
//   void breakChip();                        the chip stops working until it is reset    (restarts)
//   std::uint32_t restartCount();            the driver's own count of re-initialisations (restarts)
//   int chipResets();                        the resets the model itself saw: pin, command or power (restarts)
//   std::uint32_t stageDrops();              the driver's count of frames its staging ring refused
//   std::uint32_t injectedTxDrops();         the driver's count of injected transmit losses (countsInjectedTx)
//   std::uint32_t stageLost();               the driver's count of frames its staging ring held when it dropped them
//   std::size_t staged();                    the frames taken and not yet sent: the driver's staging ring now, and
//                                            a frame the driver wrote into the chip without its send command yet
//   static constexpr bool dropsStagedAtLoss; a lost medium drops what is staged (the wired drivers restart the chip
//                                            or lose the descriptor); TC6 and the radio keep it for the link's return
//   static constexpr bool reportsRxOverflow; the chip says when its receive ring overflowed
//   static constexpr bool infersRxOverflow;  it does not, and the driver counts what it can see instead: a ring
//                                            found without room for one more full-size frame (not reportsRxOverflow)
//   std::size_t overflowReceive(std::vector<Bytes> const&);
//                                            the frames arrive faster than the driver reads them and past what the
//                                            chip holds; the number the chip kept, the first ones (either of the two)
//   std::uint32_t rxOverflows();             the driver's count of the overflows its chip reported, or of the full
//                                            rings it saw (either of the two)
//   static constexpr std::string_view noRxOverflowReport;
//                                            why the chip cannot say (not reportsRxOverflow), with its source
//   static constexpr std::array<std::string_view, N> saysOfLoss, saysOfBrokenChip, saysOfHeldTransmit,
//                                            saysOfRxOverflow;
//                                            the warning lines the driver logs for a lost medium, a broken chip
//                                            (restarts), a transmit held past its bound, a receive ring that overflowed
//                                            (their format's first words)
//
// What is checked, each from the outside, with the driver's own application calls:
//   1. before ready: every call refuses, openUdp with the reason (BindFailure::notReady), nothing goes out;
//   2. bring-up reaches ready() by itself;
//   3. connectTcp's timeout reaches the stack: a SYN to a silent peer ends at the given time, not at the
//      retransmission budget's (B024);
//   4. a burst of datagrams arrives at the socket each exactly once, in order;
//   5. a lost link is told to the stack once (NetStack::linkGeneration) and ends what was connecting (where the
//      driver tells it at all: toldOfLoss), sends nothing once noticed, refuses the application while ready() is
//      false, and frames arrive again once it is back - with no second report;
//   6. a chip that stopped working is reset by the driver alone - the model sees the reset, not only the driver's
//      count of it - brought back, and counted;
//   7. a frame the staging ring refuses is counted, and the refusal reaches the sender; and the stack sees the ring
//      the driver stages into: TCP's new data finds no room in a full one (Traits::txStagingReserve);
//   8. an injected loss (FaultKind::rxDrop / txDrop) takes exactly one frame, the next one passes, and a transmit
//      loss is counted apart from the staging ring's refusals;
//   9. what a port is for (PortClass) reaches the stack from each of openUdp, tcpListen and connectTcp;
//  10. frames sendTo was told were taken, still in the staging ring when the chip restarted or the medium was lost,
//      are counted (stage_lost) - exactly as many as the ring held - and a driver that keeps them across a lost
//      medium counts none;
//  11. a receive ring that overflowed is counted where the chip reports it, or where the driver sees the ring full,
//      every frame it kept arrives once, in order, and the frames after it arrive; a chip that cannot report it is
//      named, with the reason.
//  12. a stream's acknowledgements while the chip takes frames now and then: the newer takes the older one's place in
//      the staging ring (Tcp::takeOlderAcksPlace), never the front's - the driver may be half way through that one -
//      so every one on the wire is whole, none goes back, and the last says all.
//  13. an address taken from the host while its frames are staged (HostContext::dropStagedFromGoneSource): the one the
//      driver has begun with leaves, whole, no other does, and the frames staged after it all arrive.
//  14. a link that comes up is told to the stack (NetStack::onLinkUp), the first time and each time it is back: the
//      configured address is announced twice, two seconds apart (RFC 5227 sections 1.1 and 2.3), not while the link is
//      away, and a multicast group joined before the loss is reported again.
//
// The log gate (shims/uc_log/uc_log.hpp) fails the program on a warning or error line no test expected: the lines a
// rig names are expected in their own case only, from its fault on - the case checks that nothing unexpected was said
// before the fault (nothingUnexpectedSaidYet) and takes them at its end (UcLogShim::taken) -, so the same line in
// another case - a link loss while a burst arrives - or in a bring-up still fails it.
//
// The frames are built here from the RFCs' layouts (RFC 894 Ethernet, RFC 791 IPv4, RFC 768 UDP, RFC 1071 checksum,
// RFC 9293 3.1 for the TCP header read off the wire), not with the stack's writers.

#include "HostEnvironment.hpp"
#include "TestKey.hpp"
#include "kvasir/Net/FaultInjection.hpp"
#include "kvasir/Net/LinkDriver.hpp"
#include "kvasir/Net/NetTraits.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <numeric>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace LinkContract {

using Bytes = std::vector<std::byte>;
using namespace std::chrono_literals;
using Kvasir::Net::operator""_gateway;
using Kvasir::Net::operator""_ip;
using Kvasir::Net::operator""_mac;
using Kvasir::Net::operator""_subnet_mask;

inline int failures = 0;
inline int checks   = 0;

inline void check(bool               ok,
                  std::string const& what) {
    ++checks;
    std::printf("  %-90s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

// Said right before a case provokes its lines: provoked() takes every line logged so far that starts with one of
// them, so a line an earlier case (or this one's bring-up) said unexpectedly would be taken with them.
inline void nothingUnexpectedSaidYet() {
    check(UcLogShim::unexpected() == 0,
          "  before the fault, no warning or error line no test expected ("
            + std::to_string(UcLogShim::unexpected()) + ")");
}

// The lines a case provoked on purpose, taken as expected (only those logged so far: a later one is new).
template<std::size_t N>
void provoked(std::array<std::string_view,
                         N> const& prefixes) {
    for(auto const prefix : prefixes) { (void)UcLogShim::taken(prefix); }
}

inline int finish(std::string_view driver) {
    if(failures != 0) {
        std::printf("\n%.*s: FAILED %d of %d check(s)\n",
                    static_cast<int>(driver.size()),
                    driver.data(),
                    failures,
                    checks);
        return 1;
    }
    std::printf("\n%.*s: all %d checks passed\n",
                static_cast<int>(driver.size()),
                driver.data(),
                checks);
    return 0;
}

// Every rig's stack: two connections (the contract opens two at once), a socket queue that takes the whole burst, a
// service socket (a port's class is seen by the pool it came from), and a staging ring short enough to fill, its last
// frame kept from TCP's new data (check 7).
struct Sizing : Kvasir::Net::BaseNetTraits {
    static constexpr Kvasir::Net::TcpSizing     tcp{.connections = 2,
                                                    .listeners   = 1,
                                                    .rxBytes     = 2048,
                                                    .txBytes     = 2048,
                                                    .oooBlocks   = 4};
    static constexpr Kvasir::Net::PacketSizing  packets{.count = 16, .largeSlots = 1};
    static constexpr Kvasir::Net::UdpSizing     udp{.sockets          = 4,
                                                    .rxDatagrams      = 8,
                                                    .serviceSockets   = 1,
                                                    .serviceDatagrams = 2};
    static constexpr Kvasir::Net::ServiceSizing services{.txStagingFrames  = 4,
                                                         .txStagingReserve = 1};
    static constexpr bool                       faultInjection = true;
};

// A static address: the contract is about the driver, and a DHCP exchange would be one more thing every rig answers.
// The rigs of SPI parts add their bus's `spiCeiling`.
struct Config {
    using Traits = Kvasir::Net::ResolvedTraits<Sizing>;

    static constexpr Kvasir::Net::MacAddress mac = "02:00:00:00:00:01"_mac;

    static constexpr std::string_view hostname = "contract";

    static constexpr Kvasir::Net::StaticIpConfig ipConfig{"192.0.2.50"_ip,
                                                          "192.0.2.1"_gateway,
                                                          "255.255.255.0"_subnet_mask};
};

constexpr std::array<std::uint8_t, 6> peerMac{0x02, 0, 0, 0, 0, 0x02};
constexpr std::array<std::uint8_t, 4> ourIp{192, 0, 2, 50};
constexpr std::array<std::uint8_t, 4> peerIp{192, 0, 2, 60};
constexpr std::uint16_t               peerUdpPort = 9001;
constexpr std::uint16_t               ourUdpPort  = 9000;

inline Kvasir::Net::IpAddr peerAddress() {
    return Kvasir::Net::IpAddr{Kvasir::Net::Ipv4Address{"192.0.2.60"}};
}

// ---------------------------------------------------------------------------------------------------------------
// Frames

struct Build {
    Bytes bytes{};

    void octets(std::span<std::uint8_t const> values) {
        for(auto const value : values) { bytes.push_back(static_cast<std::byte>(value)); }
    }

    void byte(std::uint8_t value) { bytes.push_back(static_cast<std::byte>(value)); }

    void word(std::uint16_t value) {
        byte(static_cast<std::uint8_t>(value >> 8U));
        byte(static_cast<std::uint8_t>(value & 0xffU));
    }

    void append(std::span<std::byte const> more) {
        bytes.insert(bytes.end(), more.begin(), more.end());
    }
};

[[nodiscard]] inline std::uint16_t get16(std::span<std::byte const> from,
                                         std::size_t                offset) {
    return static_cast<std::uint16_t>((std::to_integer<unsigned>(from[offset]) << 8U)
                                      | std::to_integer<unsigned>(from[offset + 1]));
}

// RFC 1071: the one's complement of the one's complement sum of the 16-bit words.
[[nodiscard]] inline std::uint16_t internetChecksum(std::span<std::byte const> data,
                                                    std::uint32_t              sum = 0) {
    for(std::size_t i = 0; i + 1 < data.size(); i += 2) { sum += get16(data, i); }
    if(data.size() % 2 != 0) { sum += std::to_integer<unsigned>(data.back()) << 8U; }
    while((sum >> 16U) != 0) { sum = (sum & 0xffffU) + (sum >> 16U); }
    return static_cast<std::uint16_t>(~sum);
}

// The datagram's payload: `size` octets, the first one `marker`, so that which datagram arrived can be told.
[[nodiscard]] inline Bytes payloadOf(std::uint8_t marker,
                                     std::size_t  size) {
    Bytes payload(size, std::byte{0x5a});
    payload.front() = std::byte{marker};
    return payload;
}

// RFC 9293 section 3.1's pseudo header, RFC 768's: source, destination, zero, protocol, length. Summed, to go on from.
[[nodiscard]] inline std::uint32_t pseudoHeaderSum(std::span<std::uint8_t const> source,
                                                   std::span<std::uint8_t const> destination,
                                                   std::uint8_t                  protocol,
                                                   std::size_t                   length) {
    Build pseudo;
    pseudo.octets(source);
    pseudo.octets(destination);
    pseudo.word(protocol);
    pseudo.word(static_cast<std::uint16_t>(length));
    std::uint32_t sum = 0;
    for(std::size_t i = 0; i < pseudo.bytes.size(); i += 2) { sum += get16(pseudo.bytes, i); }
    return sum;
}

// RFC 894 + 791: `segment` of `protocol` from the peer to `ourMac`, its checksum (at `checksumAt`, zero so far) right.
[[nodiscard]] inline Bytes packetToUs(Kvasir::Net::MacAddress const& ourMac,
                                      std::uint8_t                   protocol,
                                      Bytes                          segment,
                                      std::size_t                    checksumAt) {
    auto const checksum
      = internetChecksum(segment, pseudoHeaderSum(peerIp, ourIp, protocol, segment.size()));
    segment[checksumAt]     = static_cast<std::byte>(checksum >> 8U);
    segment[checksumAt + 1] = static_cast<std::byte>(checksum & 0xffU);

    Build ip;
    ip.byte(0x45);
    ip.byte(0);
    ip.word(static_cast<std::uint16_t>(20 + segment.size()));
    ip.word(0x1234);
    ip.word(0);
    ip.byte(64);
    ip.byte(protocol);
    ip.word(0);
    ip.octets(peerIp);
    ip.octets(ourIp);
    auto const headerChecksum = internetChecksum(ip.bytes);
    ip.bytes[10]              = static_cast<std::byte>(headerChecksum >> 8U);
    ip.bytes[11]              = static_cast<std::byte>(headerChecksum & 0xffU);

    Build frame;
    for(auto const octet : ourMac.octets) { frame.bytes.push_back(octet); }
    frame.octets(peerMac);
    frame.word(0x0800);
    frame.append(ip.bytes);
    frame.append(segment);
    if(frame.bytes.size() < 60) {
        frame.bytes.resize(60, std::byte{0});
    }   // RFC 894's minimum, less the FCS
    return frame.bytes;
}

// RFC 768: one datagram from the peer.
[[nodiscard]] inline Bytes datagramToUs(Kvasir::Net::MacAddress const& ourMac,
                                        std::span<std::byte const>     payload) {
    Build udp;
    udp.word(peerUdpPort);
    udp.word(ourUdpPort);
    udp.word(static_cast<std::uint16_t>(8 + payload.size()));
    udp.word(0);
    udp.append(payload);
    return packetToUs(ourMac, 17, std::move(udp.bytes), 6);
}

// RFC 9293 section 3.1: one TCP segment from the peer, with RFC 7323's time stamp (NOP, NOP, kind 8) - and with it our
// acknowledgements are longer than one of TC6's 64-octet chunks.
struct Segment {
    std::uint16_t from{};
    std::uint16_t to{};
    std::uint32_t sequence{};
    std::uint32_t acknowledged{};
    std::uint8_t  flags{};
    std::uint32_t timestamp{};
};

[[nodiscard]] inline Bytes segmentToUs(Kvasir::Net::MacAddress const& ourMac,
                                       Segment const&                 is,
                                       std::span<std::byte const>     payload = {}) {
    Build      tcp;
    auto const longWord = [&](std::uint32_t value) {
        tcp.word(static_cast<std::uint16_t>(value >> 16U));
        tcp.word(static_cast<std::uint16_t>(value & 0xffffU));
    };
    tcp.word(is.from);
    tcp.word(is.to);
    longWord(is.sequence);
    longWord(is.acknowledged);
    tcp.byte(8U << 4U);
    tcp.byte(is.flags);
    tcp.word(65535);
    tcp.word(0);
    tcp.word(0);
    tcp.octets(std::array<std::uint8_t, 4>{1, 1, 8, 10});
    longWord(is.timestamp);
    longWord(0);
    tcp.append(payload);
    return packetToUs(ourMac, 6, std::move(tcp.bytes), 16);
}

// What a frame off the wire is, as far as the contract asks: IPv4 to the peer, and its protocol.
struct Seen {
    bool          toPeer{false};
    std::uint8_t  protocol{0};
    std::uint8_t  tcpFlags{0};
    std::uint16_t destinationPort{0};
};

[[nodiscard]] inline Seen look(Bytes const& frame) {
    Seen seen;
    if(frame.size() < 14 + 20 + 8 || get16(frame, 12) != 0x0800) { return seen; }
    auto const ihl = (std::to_integer<unsigned>(frame[14]) & 0x0fU) * 4U;
    if(frame.size() < 14 + ihl + 14) { return seen; }
    seen.toPeer   = std::equal(peerIp.begin(),
                               peerIp.end(),
                               frame.begin() + 30,
                               [](std::uint8_t a, std::byte b) { return std::byte{a} == b; });
    seen.protocol = std::to_integer<std::uint8_t>(frame[14 + 9]);
    seen.destinationPort = get16(frame, 14 + ihl + 2);
    if(seen.protocol == 6) { seen.tcpFlags = std::to_integer<std::uint8_t>(frame[14 + ihl + 13]); }
    return seen;
}

[[nodiscard]] inline bool isSynToPeer(Bytes const&  frame,
                                      std::uint16_t port) {
    auto const seen = look(frame);
    return seen.toPeer && seen.protocol == 6 && seen.destinationPort == port
        && (seen.tcpFlags & 0x12U) == 0x02U;
}

// RFC 5227 section 1.1: "an ARP Request in which the sender protocol address and target protocol address are both the
// host's own address", broadcast. RFC 826's packet from octet 14: operation at 6, sender 14, target 24.
[[nodiscard]] inline bool isAnnouncement(Bytes const& frame) {
    auto const ours = [&](std::ptrdiff_t at) {
        return std::equal(ourIp.begin(),
                          ourIp.end(),
                          frame.begin() + at,
                          [](std::uint8_t a, std::byte b) { return std::byte{a} == b; });
    };
    return frame.size() >= 14 + 28 && get16(frame, 12) == 0x0806 && get16(frame, 14 + 6) == 1
        && get16(frame, 0) == 0xffff && ours(14 + 14) && ours(14 + 24);
}

// RFC 2236 section 2: an IGMPv2 Membership Report, type 0x16, the group at octet 4 of the message.
[[nodiscard]] inline bool isReportFor(Bytes const&         frame,
                                      std::array<std::uint8_t,
                                                 4> const& group) {
    if(frame.size() < 14 + 20 + 8 || get16(frame, 12) != 0x0800 || frame[14 + 9] != std::byte{2}) {
        return false;
    }
    std::size_t const message = 14 + (std::to_integer<std::size_t>(frame[14]) & 0x0fU) * 4;
    return frame.size() >= message + 8 && frame[message] == std::byte{0x16}
        && std::equal(group.begin(),
                      group.end(),
                      frame.begin() + static_cast<std::ptrdiff_t>(message + 4),
                      [](std::uint8_t a, std::byte b) { return std::byte{a} == b; });
}

[[nodiscard]] inline bool isDatagramToPeer(Bytes const& frame) {
    auto const seen = look(frame);
    return seen.toPeer && seen.protocol == 17 && seen.destinationPort == peerUdpPort;
}

// ---------------------------------------------------------------------------------------------------------------
// Running

template<typename Rig>
void runFor(Rig&                      rig,
            std::chrono::microseconds span) {
    auto const end = Rig::Clock::now() + span;
    while(Rig::Clock::now() < end) { rig.pass(); }
}

template<typename Rig,
         typename Done>
bool runUntil(Rig&                      rig,
              Done                      done,
              std::chrono::microseconds limit) {
    // Asked once a pass and the answer kept: `done` may consume what it looks at (the frames sent).
    auto const end = Rig::Clock::now() + limit;
    bool       met = done();
    while(!met && Rig::Clock::now() < end) {
        rig.pass();
        met = done();
    }
    return met;
}

template<typename Rig>
std::size_t countSent(Rig& rig,
                      auto which) {
    auto const frames = rig.sent();
    return static_cast<std::size_t>(std::ranges::count_if(frames, which));
}

// The peer's hardware address for its IP address, without an exchange: setup, not the behaviour under test.
template<typename Rig>
void knowThePeer(Rig& rig) {
    rig.driver().stack.arp.insert(Kvasir::Net::Ipv4Address{"192.0.2.60"},
                                  Kvasir::Net::MacAddress{"02:00:00:00:00:02"},
                                  Rig::Clock::now());
}

template<typename Rig>
bool bringUp(Rig& rig) {
    rig.start();
    bool const up = runUntil(rig, [&] { return rig.driver().ready(); }, 10s);
    runFor(rig,
           20ms);   // what the new link says by itself leaves before the test looks at the wire
    (void)rig.sent();
    knowThePeer(rig);
    return up;
}

// Injects `count` datagrams with markers from `first` in one burst and reads them back; true when each arrived
// once, in order, and nothing more.
template<typename Rig,
         typename Socket>
bool burstArrivesOnce(Rig&         rig,
                      Socket&      socket,
                      std::uint8_t first,
                      std::size_t  count) {
    std::array<std::size_t, 6> const sizes{18, 64, 200, 900, 1472, 31};
    for(std::size_t i = 0; i < count; ++i) {
        rig.inject(
          datagramToUs(rig.driver().host.mac,
                       payloadOf(static_cast<std::uint8_t>(first + i), sizes[i % sizes.size()])));
    }
    runFor(rig, 30ms);
    std::vector<std::uint8_t> markers;
    while(auto datagram = socket.receive()) {
        auto const data = datagram->pkt.data();
        markers.push_back(data.empty() ? std::uint8_t{0}
                                       : std::to_integer<std::uint8_t>(data.front()));
    }
    runFor(rig, 30ms);
    bool const                nothingLater = !socket.pending();
    std::vector<std::uint8_t> expected;
    expected.reserve(count);
    for(std::size_t i = 0; i < count; ++i) {
        expected.push_back(static_cast<std::uint8_t>(first + i));
    }
    if(markers != expected) {
        std::string got;
        for(auto const m : markers) { got += std::to_string(m) + " "; }
        std::printf("    got markers: %s\n", got.c_str());
    }
    return markers == expected && nothingLater;
}

// ---------------------------------------------------------------------------------------------------------------
// The contract

template<typename Rig>
void beforeReadyEveryCallRefuses() {
    std::printf("%.*s: before ready\n", static_cast<int>(Rig::name.size()), Rig::name.data());
    Rig   rig;
    auto& driver = rig.driver();
    check(!driver.ready(), "a driver not yet polled is not ready");
    auto socket = driver.openUdp(ourUdpPort);
    check(!socket, "  and opens no socket");
    check(socket.failure() == Kvasir::Net::BindFailure::notReady,
          "  and says why: BindFailure::notReady (" + std::string{describe(socket.failure())}
            + ")");
    check(!driver.tcpListen(8080), "  listens on nothing");
    auto stream = driver.connectTcp(peerAddress(), 7, Kvasir::Net::PortClass::bulk, 3000ms);
    check(stream.closed() && stream.reason() == Kvasir::Net::TcpCloseReason::none,
          "  connects nowhere");
    check(rig.sent().empty(), "  and has put nothing on the wire");
}

template<typename Rig>
void bringUpReachesReady() {
    std::printf("%.*s: bring-up\n", static_cast<int>(Rig::name.size()), Rig::name.data());
    Rig rig;
    check(bringUp(rig), "the driver reaches ready() by itself");
    auto socket = rig.driver().openUdp(ourUdpPort);
    check(static_cast<bool>(socket), "  and opens a socket");
    check(rig.driver().tcpListen(8080), "  and listens");
}

template<typename Rig>
void connectTimeoutReachesTheStack() {
    std::printf("%.*s: connectTcp's timeout\n",
                static_cast<int>(Rig::name.size()),
                Rig::name.data());
    Rig rig;
    check(bringUp(rig), "up");
    auto const opened = Rig::Clock::now();
    auto bound = rig.driver().connectTcp(peerAddress(), 7, Kvasir::Net::PortClass::bulk, 3000ms);
    auto open  = rig.driver().connectTcp(peerAddress(), 8, Kvasir::Net::PortClass::bulk, 0ms);
    check(!bound.closed() && !open.closed(), "two connects to a silent peer are under way");
    std::size_t syns  = 0;
    auto const  watch = [&](std::chrono::microseconds span) {
        auto const end = Rig::Clock::now() + span;
        while(Rig::Clock::now() < end) {
            rig.pass();
            syns += countSent(rig, [](Bytes const& f) { return isSynToPeer(f, 7); });
        }
    };
    watch(2900ms
          - std::chrono::duration_cast<std::chrono::microseconds>(Rig::Clock::now() - opened));
    check(syns >= 1, "  the SYN went out (" + std::to_string(syns) + ")");
    check(!bound.closed(), "  at 2.9 s the one given 3 s is still trying");
    watch(600ms);
    check(bound.closed() && bound.reason() == Kvasir::Net::TcpCloseReason::connectTimeout,
          "  by 3.5 s it ended, for its timeout ("
            + std::to_string(static_cast<int>(bound.reason())) + ")");
    check(!open.closed(),
          "  the one given no timeout is still trying: the 3 s came through the driver");
}

template<typename Rig>
void aBurstArrivesOnce() {
    std::printf("%.*s: frames in\n", static_cast<int>(Rig::name.size()), Rig::name.data());
    Rig rig;
    check(bringUp(rig), "up");
    auto       socket = rig.driver().openUdp(ourUdpPort);
    auto const before = rig.driver().stack.host.stats.framesReceived;
    check(burstArrivesOnce(rig, socket, 1, 6),
          "six datagrams in one burst reach the socket once each, in order");
    check(rig.driver().stack.host.stats.framesReceived - before == 6,
          "  six frames reached the stack");
    check(burstArrivesOnce(rig, socket, 11, 1), "  and the one after them");
}

template<typename Rig>
void aLostLinkIsToldOnceAndComesBack() {
    std::printf("%.*s: link loss\n", static_cast<int>(Rig::name.size()), Rig::name.data());
    Rig   rig;
    auto& driver = rig.driver();
    check(bringUp(rig), "up");
    auto socket = driver.openUdp(ourUdpPort);
    // The medium seen up first: a chip's link is read at an interval (Tc6Raw: a second after bring-up), and a loss
    // before that is no change.
    runFor(rig, 2s);
    (void)rig.sent();
    auto       connecting = driver.connectTcp(peerAddress(), 7);
    auto const generation = driver.stack.linkGeneration();
    nothingUnexpectedSaidYet();
    rig.loseLink();
    std::size_t outWhileDown = 0;
    bool        everReady    = false;
    bool        refused      = true;
    auto const  end          = Rig::Clock::now() + 6s;
    bool        triedToSend  = false;
    // From the pass after the one that told the stack: before it the driver had not noticed yet (a link a chip
    // reports is read at an interval), and what left in that pass may have been on its way before the news.
    auto const noticed = [&] {
        if constexpr(Rig::toldOfLoss) {
            return driver.stack.linkGeneration() != generation;
        } else {
            return !driver.ready();
        }
    };
    bool readyAsTold = false;   // ready() after the pass that told the stack
    while(Rig::Clock::now() < end) {
        bool const told = noticed();
        rig.pass();
        auto const frames = rig.sent();
        if(!told) {
            readyAsTold = noticed() && driver.ready();
            continue;
        }
        outWhileDown += frames.size();
        everReady = everReady || driver.ready();
        if(!triedToSend) {
            triedToSend = true;
            (void)socket.sendTo(Kvasir::Net::UdpEndpoint{peerAddress(), peerUdpPort},
                                std::span<std::byte const>{payloadOf(1, 20)});
            if(!driver.ready()) {
                refused = !driver.openUdp(ourUdpPort + 1) && !driver.tcpListen(8081)
                       && driver.connectTcp(peerAddress(), 9).closed();
            }
        }
    }
    if constexpr(Rig::toldOfLoss) {
        check(driver.stack.linkGeneration() == generation + 1,
              "the stack is told of the loss once in 6 s");
        check(connecting.closed() && connecting.reason() == Kvasir::Net::TcpCloseReason::linkLost,
              "  what was connecting ended with it");
    } else {
        check(triedToSend, "the driver noticed the loss");
        check(driver.stack.linkGeneration() == generation && !connecting.closed(),
              "  the stack is not told: addresses and connections wait for the same network");
    }
    if constexpr(Rig::readyFollowsLink) {
        check(outWhileDown == 0,
              "  nothing left on the wire once it was told (" + std::to_string(outWhileDown) + ")");
        check(!readyAsTold && !everReady,
              "  ready() false from the pass that told it on (an application call between passes "
              "is refused)");
        check(refused, "  and the application was refused");
    }
    rig.restoreLink();
    check(runUntil(rig, [&] { return driver.ready(); }, 10s), "the link back: ready");
    runFor(rig, 20ms);
    knowThePeer(rig);
    check(burstArrivesOnce(rig, socket, 21, 2),
          "  frames arrive again, on the socket opened before");
    check(driver.stack.linkGeneration() == generation + (Rig::toldOfLoss ? 1U : 0U),
          "  and a link that came back is no second loss");
    provoked(Rig::saysOfLoss);
}

template<typename Rig>
void aBrokenChipIsBroughtBack() {
    if constexpr(Rig::restarts) {
        std::printf("%.*s: restart\n", static_cast<int>(Rig::name.size()), Rig::name.data());
        Rig   rig;
        auto& driver = rig.driver();
        check(bringUp(rig), "up");
        auto       socket   = driver.openUdp(ourUdpPort);
        auto const restarts = rig.restartCount();
        auto const resets   = rig.chipResets();
        nothingUnexpectedSaidYet();
        rig.breakChip();
        check(runUntil(
                rig,
                [&] { return rig.restartCount() != restarts; },
                30s),
              "a chip that stopped working is noticed, and the driver counts it");
        // The injected fault ends once noticed, so a driver that only counted would carry on as well: the chip
        // reset is what says it was re-initialised.
        bool const reset = runUntil(rig, [&] { return rig.chipResets() != resets; }, 1s);
        check(reset,
              "  the chip itself is reset (" + std::to_string(rig.chipResets() - resets) + ")");
        check(runUntil(rig, [&] { return driver.ready(); }, 10s), "  ready again by itself");
        runFor(rig, 20ms);
        knowThePeer(rig);
        check(burstArrivesOnce(rig, socket, 31, 2), "  and frames arrive again");
        provoked(Rig::saysOfBrokenChip);
    }
}

template<typename Rig>
void aFullStagingRingIsCounted() {
    std::printf("%.*s: staging ring full\n", static_cast<int>(Rig::name.size()), Rig::name.data());
    Rig   rig;
    auto& driver = rig.driver();
    check(bringUp(rig), "up");
    // On a service port, which may take the reserve (Traits::txStagingReserve) as well: the ring is full when it
    // refuses. A bulk port's datagram the stack refuses before that, and the driver never hears of it (Udp.hpp,
    // sendFrom).
    auto socket = driver.openUdp(ourUdpPort, Kvasir::Net::PortClass::service);
    nothingUnexpectedSaidYet();
    check(driver.host.roomForNewData(), "an empty staging ring has room for TCP's new data");
    rig.holdTransmit(true);
    // A frame on its way into the chip when the hold began is not the staging ring's.
    for(int i = 0; i < 4; ++i) {
        (void)socket.sendTo(Kvasir::Net::UdpEndpoint{peerAddress(), peerUdpPort},
                            std::span<std::byte const>{payloadOf(1, 100)});
        runFor(rig, 2ms);
    }
    auto const drops   = rig.stageDrops();
    int        refused = 0;
    for(int i = 0; i < 12; ++i) {
        auto const result = socket.sendTo(Kvasir::Net::UdpEndpoint{peerAddress(), peerUdpPort},
                                          std::span<std::byte const>{payloadOf(2, 100)});
        if(!ok(result)) { ++refused; }
    }
    check(refused > 0,
          "with the chip taking nothing, the staging ring refuses (" + std::to_string(refused)
            + ")");
    check(rig.stageDrops() - drops == static_cast<std::uint32_t>(refused),
          "  each refusal counted by the driver once (" + std::to_string(rig.stageDrops() - drops)
            + ")");
    // The ring the stack asks is the one the driver stages into (LinkDriverBase's drivers: HostContext::stagesInto).
    check(!driver.host.roomForNewData(), "  and TCP's new data finds no room in it");
    // A bulk port's datagram stops at the reserve: counted by the stack, and the driver never hears of it.
    auto       bulk       = driver.openUdp(static_cast<std::uint16_t>(ourUdpPort + 1));
    auto const heard      = rig.stageDrops();
    auto const counted    = driver.stack.host.stats.udpSendRefused;
    int        turnedAway = 0;
    for(int i = 0; i < 4; ++i) {
        auto const result = bulk.sendTo(Kvasir::Net::UdpEndpoint{peerAddress(), peerUdpPort},
                                        std::span<std::byte const>{payloadOf(4, 100)});
        if(!ok(result)) { ++turnedAway; }
    }
    check(turnedAway == 4 && driver.stack.host.stats.udpSendRefused - counted == 4
            && rig.stageDrops() == heard,
          "  a bulk port's datagrams are refused by the stack, which counts them, and not by the "
          "driver ("
            + std::to_string(turnedAway) + " of 4, " + std::to_string(rig.stageDrops() - heard)
            + " at the driver)");
    rig.holdTransmit(false);
    runFor(rig, 50ms);
    (void)rig.sent();
    check(ok(socket.sendTo(Kvasir::Net::UdpEndpoint{peerAddress(), peerUdpPort},
                           std::span<std::byte const>{payloadOf(3, 100)})),
          "the chip taking frames again: a datagram is taken");
    bool leftAgain = runUntil(rig, [&] { return countSent(rig, isDatagramToPeer) > 0; }, 6s);
    check(leftAgain, "  and leaves");
    provoked(Rig::saysOfHeldTransmit);
}

template<typename Rig>
void anInjectedLossTakesOneFrame() {
    std::printf("%.*s: injected losses\n", static_cast<int>(Rig::name.size()), Rig::name.data());
    Rig   rig;
    auto& driver = rig.driver();
    auto& faults = Kvasir::Net::FaultInjectorT<true>::instance();
    check(bringUp(rig), "up");
    auto socket = driver.openUdp(ourUdpPort);

    faults.arm(Kvasir::Net::FaultKind::rxDrop, 1);
    auto const received = driver.stack.host.stats.framesReceived;
    rig.inject(datagramToUs(driver.host.mac, payloadOf(41, 30)));
    runFor(rig, 30ms);
    check(faults.fired == 1 && !socket.pending()
            && driver.stack.host.stats.framesReceived == received,
          "an injected receive loss: the frame never reached the stack");
    check(burstArrivesOnce(rig, socket, 42, 1), "  the next one arrives");

    faults.arm(Kvasir::Net::FaultKind::txDrop, 1);
    auto const stageDrops = rig.stageDrops();
    auto const injected   = rig.injectedTxDrops();
    auto const result     = socket.sendTo(Kvasir::Net::UdpEndpoint{peerAddress(), peerUdpPort},
                                          std::span<std::byte const>{payloadOf(43, 30)});
    runFor(rig, 30ms);
    check(ok(result) && faults.fired == 1 && countSent(rig, isDatagramToPeer) == 0,
          "an injected transmit loss: taken, and never on the wire");
    if constexpr(Rig::countsInjectedTx) {
        check(rig.injectedTxDrops() - injected == 1, "  counted as injected");
    }
    check(rig.stageDrops() == stageDrops, "  and not as a refusal of the staging ring");
    (void)socket.sendTo(Kvasir::Net::UdpEndpoint{peerAddress(), peerUdpPort},
                        std::span<std::byte const>{payloadOf(44, 30)});
    std::size_t left = 0;
    check(runUntil(
            rig,
            [&] {
                left += countSent(rig, isDatagramToPeer);
                return left != 0;
            },
            1s),
          "  the next one leaves");
    faults.disarm();
}

template<typename Rig>
void portClassReachesTheStack() {
    std::printf("%.*s: port classes\n", static_cast<int>(Rig::name.size()), Rig::name.data());
    Rig   rig;
    auto& driver = rig.driver();
    auto& stack  = driver.stack;
    check(bringUp(rig), "up");
    constexpr std::uint16_t servicePort = 9100;
    auto const              socket = driver.openUdp(servicePort, Kvasir::Net::PortClass::service);
    bool const fromServicePool = std::ranges::any_of(stack.udpServicePool, [](auto const& slot) {
        return slot.inUse && slot.localPort == servicePort;
    });
    check(static_cast<bool>(socket) && fromServicePool,
          "openUdp(port, service): the socket comes from the service sockets");
    check(driver.tcpListen(servicePort, Kvasir::Net::PortClass::service)
            && stack.tcp.classOfListener(servicePort) == Kvasir::Net::PortClass::service,
          "tcpListen(port, service): the listener is a service one");
    auto const stream
      = driver.connectTcp(peerAddress(), 7, Kvasir::Net::PortClass::service, 3000ms);
    bool const serviceConnection = std::ranges::any_of(stack.tcp.conns, [](auto const& connection) {
        return !connection.closed() && connection.portClass == Kvasir::Net::PortClass::service;
    });
    check(!stream.closed() && serviceConnection,
          "connectTcp(..., service, ...): the connection is a service one");
}

// Frames sendTo was told were taken wait in the staging ring - the chip takes none - when `fault` strikes. Where the
// driver drops them, the count moves in the pass that drops them, by what the ring held after the pass before it.
template<typename Rig,
         typename Fault>
void framesHeldAtAFault(Rig&               rig,
                        std::string const& what,
                        bool               drops,
                        Fault              fault) {
    auto& driver = rig.driver();
    auto  socket = driver.openUdp(ourUdpPort);
    nothingUnexpectedSaidYet();
    rig.holdTransmit(true);
    // Until two wait: what the chip (or the kernel's queue) still took first is not the ring's.
    for(std::uint8_t marker = 51; marker < 61 && rig.staged() < 2; ++marker) {
        (void)socket.sendTo(Kvasir::Net::UdpEndpoint{peerAddress(), peerUdpPort},
                            std::span<std::byte const>{payloadOf(marker, 100)});
        runFor(rig, 2ms);
    }
    auto const  lost   = rig.stageLost();
    std::size_t staged = rig.staged();
    check(staged > 0,
          what + ": sendTo's frames wait in the staging ring (" + std::to_string(staged) + ")");
    fault();
    if(drops) {
        bool const moved = runUntil(
          rig,
          [&] {
              if(rig.stageLost() != lost) { return true; }
              staged = rig.staged();
              return false;
          },
          30s);
        check(moved && staged > 0 && rig.stageLost() - lost == staged,
              "  dropped, and counted: as many as the ring held ("
                + std::to_string(rig.stageLost() - lost) + " of " + std::to_string(staged) + ")");
        rig.holdTransmit(false);
    } else {
        runFor(rig, 3s);
        // At least as many: what the stack says on a lost link (its announcements) waits behind them.
        check(rig.stageLost() == lost && rig.staged() >= staged,
              "  kept for the medium's return: still staged, none counted as dropped ("
                + std::to_string(rig.staged()) + " staged, "
                + std::to_string(rig.stageLost() - lost) + " counted)");
        rig.holdTransmit(false);
    }
}

template<typename Rig>
void framesLostFromTheStagingRingAreCounted() {
    std::printf("%.*s: staged frames lost\n", static_cast<int>(Rig::name.size()), Rig::name.data());
    if constexpr(Rig::restarts) {
        Rig rig;
        check(bringUp(rig), "up");
        framesHeldAtAFault(rig, "a chip restart", true, [&] { rig.breakChip(); });
        check(runUntil(rig, [&] { return rig.driver().ready(); }, 10s), "  ready again by itself");
        provoked(Rig::saysOfBrokenChip);
        provoked(Rig::saysOfHeldTransmit);
    }
    Rig rig;
    check(bringUp(rig), "up");
    runFor(rig, 2s);   // the medium seen up first (aLostLinkIsToldOnceAndComesBack)
    framesHeldAtAFault(rig, "a lost medium", Rig::dropsStagedAtLoss, [&] { rig.loseLink(); });
    rig.restoreLink();
    check(runUntil(rig, [&] { return rig.driver().ready(); }, 30s), "  the link back: ready");
    provoked(Rig::saysOfLoss);
    provoked(Rig::saysOfHeldTransmit);
}

// The frames come in faster than the driver reads them and past what the chip holds. Read off the socket every pass:
// its queue is not what is under test.
template<typename Rig>
void anOverflowedReceiveRingIsCounted() {
    std::printf("%.*s: receive ring overflow\n",
                static_cast<int>(Rig::name.size()),
                Rig::name.data());
    if constexpr(Rig::reportsRxOverflow || Rig::infersRxOverflow) {
        if constexpr(!Rig::reportsRxOverflow) {
            std::printf("  not reported by this chip, the driver infers it: %.*s\n",
                        static_cast<int>(Rig::noRxOverflowReport.size()),
                        Rig::noRxOverflowReport.data());
        }
        Rig   rig;
        auto& driver = rig.driver();
        check(bringUp(rig), "up");
        auto socket = driver.openUdp(ourUdpPort);
        nothingUnexpectedSaidYet();
        std::vector<Bytes> flood;
        for(std::uint8_t marker = 61; marker < 61 + 24; ++marker) {
            flood.push_back(datagramToUs(driver.host.mac, payloadOf(marker, 1472)));
        }
        auto const        overflows = rig.rxOverflows();
        std::size_t const kept      = rig.overflowReceive(flood);
        check(kept < flood.size(),
              "the chip's receive ring overflowed (it kept " + std::to_string(kept) + " of "
                + std::to_string(flood.size()) + ")");
        std::vector<std::uint8_t> markers;
        auto const                end = Rig::Clock::now() + 200ms;
        while(Rig::Clock::now() < end) {
            rig.pass();
            while(auto datagram = socket.receive()) {
                auto const data = datagram->pkt.data();
                markers.push_back(data.empty() ? std::uint8_t{0}
                                               : std::to_integer<std::uint8_t>(data.front()));
            }
        }
        std::vector<std::uint8_t> expected(kept);
        std::ranges::iota(expected, std::uint8_t{61});
        if(markers != expected) {
            std::string got;
            for(auto const m : markers) { got += std::to_string(m) + " "; }
            std::printf("    got markers: %s\n", got.c_str());
        }
        check(markers == expected, "  every frame the chip kept arrives once, in order");
        check(rig.rxOverflows() != overflows,
              (Rig::reportsRxOverflow ? "  the driver counted the overflow its chip reported ("
                                      : "  the driver counted the full ring it saw (")
                + std::to_string(rig.rxOverflows() - overflows) + ")");
        check(burstArrivesOnce(rig, socket, 91, 3), "  and the frames after it arrive");
        provoked(Rig::saysOfRxOverflow);
    } else {
        std::printf("  not reported by this chip: %.*s\n",
                    static_cast<int>(Rig::noRxOverflowReport.size()),
                    Rig::noRxOverflowReport.data());
    }
}

// A peer's stream, two full segments at a time, its acknowledgements in the staging ring. First the application reads
// while the chip is being given an acknowledgement (Rig::transfersTakeTime): the window update made then goes behind
// that front frame. Then the chip takes no frame for a while: the newer one takes the older one's place.
template<typename Rig>
void anAcknowledgementTakesTheOlderOnesPlace() {
    std::printf("%.*s: a stream's acknowledgements, the chip slow to take them\n",
                static_cast<int>(Rig::name.size()),
                Rig::name.data());
    constexpr std::uint16_t from = 40000;
    constexpr std::uint16_t to   = 9200;
    constexpr std::size_t   full = 536;   // the peer's SYN names no size: RFC 9293 section 3.7.1
    constexpr std::uint8_t  syn  = 0x02;
    constexpr std::uint8_t  ack  = 0x10;
    Rig                     rig;
    auto&                   driver = rig.driver();
    check(bringUp(rig), "up");
    check(driver.tcpListen(to), "  and listens");

    // Every frame since the last call; of those to the peer's port: whole (its checksum right), and what it says.
    std::size_t   frames  = 0;
    std::size_t   broken  = 0;
    std::size_t   seen    = 0;
    std::size_t   back    = 0;
    std::uint32_t highest = 1000;
    std::uint32_t offered = 0;   // the right edge of the window
    std::uint32_t theirs  = 0;
    auto const    collect = [&] {
        for(Bytes const& frame : rig.sent()) {
            ++frames;
            if(get16(frame, 12) != 0x0800 || frame.size() < 14 + 20 + 20) { continue; }
            std::size_t const length = std::size_t{get16(frame, 16)} - 20;
            auto const        segment
              = std::span<std::byte const>{frame}.subspan(34, std::min(length, frame.size() - 34));
            if(internetChecksum(segment, pseudoHeaderSum(ourIp, peerIp, 6, segment.size())) != 0) {
                ++broken;
                continue;
            }
            auto const longWord = [&](std::size_t at) {
                return (std::uint32_t{get16(segment, at)} << 16U) | get16(segment, at + 2);
            };
            if(get16(segment, 2) != from) { continue; }
            ++seen;
            theirs = longWord(4);
            back += longWord(8) < highest ? 1U : 0U;
            highest = std::max(highest, longWord(8));
            offered = std::max(offered, longWord(8) + get16(segment, 14));
        }
    };
    auto const pass = [&] {
        rig.pass();
        collect();
    };

    rig.inject(
      segmentToUs(driver.host.mac, {.from = from, .to = to, .sequence = 1000, .flags = syn}));
    runFor(rig, 30ms);
    collect();
    check(seen == 1 && highest == 1001, "a peer's SYN is answered");
    std::uint32_t const ours     = theirs + 1;
    std::uint32_t       sequence = 1001;
    std::uint32_t       stamp    = 1;
    auto const          segment  = [&](std::span<std::byte const> payload) {
        rig.inject(segmentToUs(driver.host.mac,
                               {.from         = from,
                                .to           = to,
                                .sequence     = sequence,
                                .acknowledged = ours,
                                .flags        = ack,
                                .timestamp    = stamp++},
                               payload));
        sequence += static_cast<std::uint32_t>(payload.size());
    };
    segment({});
    runFor(rig, 10ms);
    auto stream = driver.accept(to);
    check(!stream.closed(), "  and its connection taken");
    collect();
    auto const connection = std::ranges::find_if(driver.stack.tcp.conns, [](auto const& one) {
        return one.state == Kvasir::Net::TcpState::established;
    });
    check(connection != driver.stack.tcp.conns.end(), "  established");
    if(connection == driver.stack.tcp.conns.end()) { return; }

    std::array<std::byte, 2048> read{};
    std::size_t                 due   = 0;
    std::size_t                 taken = 0;
    auto const                  two   = [&](std::uint32_t round) {
        for(int i = 0; i < 2; ++i) { segment(payloadOf(static_cast<std::uint8_t>(round), full)); }
        due += 2 * full;
    };
    auto const take = [&] { taken += stream.receive(std::span<std::byte>{read}).size(); };
    // Once the ring is empty, and a while longer: whether the peer was told of all the stack counts as offered.
    auto const allSaid = [&] {
        for(int i = 0; i < 400 && (i < 20 || rig.staged() != 0); ++i) { pass(); }
        return rig.staged() == 0 && offered == connection->rcvAdv.value();
    };

    bool const    takesTime = rig.transfersTakeTime(true);
    std::size_t   behind    = 0;
    std::uint32_t unsaid    = 0;
    for(std::uint32_t round = 0; round < 60; ++round) {
        knowThePeer(rig);
        auto const before = seen;
        two(round);
        for(int i = 0; i < 400 && rig.staged() == 0 && seen == before; ++i) { pass(); }
        for(std::uint32_t i = 0; i < round % 6; ++i) { pass(); }
        for(int i = 0; i < 400 && taken < due; ++i) {
            take();
            pass();
            behind += rig.staged() > 1 ? 1U : 0U;
        }
        unsaid += allSaid() ? 0U : 1U;
    }
    (void)rig.transfersTakeTime(false);
    check(unsaid == 0,
          "  a window update made while the chip is being given a frame leaves ("
            + std::to_string(unsaid) + " of 60 do not)");
    if(takesTime) {
        check(behind != 0,
              "  such a frame was on the bus when the next was made (" + std::to_string(behind)
                + " times)");
    }

    unsaid                      = 0;
    std::uint32_t const handed  = driver.host.stats.framesSent;
    std::size_t const   arrived = frames;
    for(std::uint32_t round = 0; round < 240; ++round) {
        // A hold is twelve rounds long: the radio's chip has given eight credits before it. The peer keeps to the
        // window, also to one whose acknowledgement is still staged.
        if(round % 12 == 0) { knowThePeer(rig); }
        for(int i = 0; i < 200 && connection->rcvAdv.value() - sequence < 2 * full; ++i) { pass(); }
        rig.holdTransmit(true);
        two(round);
        for(int i = 0; i < 200 && taken < due; ++i) {
            if(i == 6 && !Rig::readsWhileHeld) { rig.holdTransmit(false); }
            pass();
            take();
        }
        for(std::uint32_t i = 0; i < round % 3; ++i) { pass(); }
        if(round % 12 == 11) {
            rig.holdTransmit(false);
            unsaid += allSaid() ? 0U : 1U;
        }
    }
    std::size_t const replaced = driver.host.stats.framesSent - handed - (frames - arrived);
    check(unsaid == 0,
          "  every window the stack counts as offered was on the wire (" + std::to_string(unsaid)
            + " times of 20 not)");
    if(Rig::readsWhileHeld) {
        check(replaced != 0,
              "  and older acknowledgements gave their place away (" + std::to_string(replaced)
                + ")");
    }
    check(taken == due, "  its stream arrives whole (" + std::to_string(taken) + " octets)");
    check(broken == 0,
          "  every segment on the wire is whole (" + std::to_string(broken) + " are not)");
    check(back == 0, "  no acknowledgement goes back (" + std::to_string(back) + " do)");
    check(highest == sequence, "  the last says all of it");
    provoked(Rig::saysOfHeldTransmit);
}

// The host's address is another one while frames from the old one wait, at every point of a frame's way into the chip;
// what is sent next is built in the packets the dropped ones gave back.
template<typename Rig>
void nothingStagedLeavesFromAnAddressThatWent() {
    std::printf("%.*s: the address goes while its frames are staged\n",
                static_cast<int>(Rig::name.size()),
                Rig::name.data());
    Rig   rig;
    auto& driver = rig.driver();
    check(bringUp(rig), "up");
    auto          socket  = driver.openUdp(ourUdpPort, Kvasir::Net::PortClass::service);
    std::size_t   after   = 0;   // frames from an address that had gone
    std::size_t   most    = 0;   // of one change
    std::size_t   fresh   = 0;   // from the address in its place
    std::size_t   missing = 0;
    std::size_t   broken  = 0;
    std::size_t   arrived = 0;
    std::size_t   sent    = 0;
    std::uint8_t  old     = 0;   // last octet of the address that went, 0: none
    std::uint32_t dropped = 0;
    auto const    collect = [&] {
        for(Bytes const& frame : rig.sent()) {
            if(!isDatagramToPeer(frame)) { continue; }
            std::size_t const length = std::size_t{get16(frame, 16)} - 20;
            auto const        udp
              = std::span<std::byte const>{frame}.subspan(34, std::min(length, frame.size() - 34));
            auto const source = std::to_integer<std::uint8_t>(frame[29]);
            auto       from   = ourIp;
            from[3]           = source;
            broken += internetChecksum(udp, pseudoHeaderSum(from, peerIp, 17, udp.size())) != 0;
            ++arrived;
            after += source == old ? 1U : 0U;
            fresh += old != 0 && source != old ? 1U : 0U;
        }
    };
    auto const pass = [&] {
        rig.pass();
        collect();
    };
    auto const stage = [&](std::uint32_t round) {
        for(std::size_t i = 0; i < 3; ++i) {
            Bytes const payload(200, static_cast<std::byte>(std::size_t{3} * round + i));
            sent += ok(socket.sendTo({peerAddress(), peerUdpPort}, payload)) ? 1U : 0U;
        }
    };
    (void)rig.transfersTakeTime(true);
    std::uint32_t const counted = driver.host.stats.stagedSourceGone;
    for(std::uint32_t round = 0; round < 240; ++round) {
        if(round % 12 == 0) { knowThePeer(rig); }
        stage(2 * round);
        for(std::uint32_t i = 0; i < round % 24; ++i) { pass(); }
        old            = std::to_integer<std::uint8_t>(driver.host.ip.octets[3]);
        driver.host.ip = Kvasir::Net::Ipv4Address{old == 50 ? "192.0.2.51" : "192.0.2.50"};
        after          = 0;
        fresh          = 0;
        driver.host.dropStagedFromGoneSource();
        std::size_t const before = sent;
        stage(2 * round + 1);
        std::size_t const staged = sent - before;
        for(int i = 0; i < 2000 && (i < 40 || rig.staged() != 0); ++i) { pass(); }
        most = std::max(most, after);
        missing += staged - std::min(staged, fresh);
        old = 0;
    }
    (void)rig.transfersTakeTime(false);
    dropped = driver.host.stats.stagedSourceGone - counted;
    check(dropped != 0 && arrived + dropped == sent,
          "  each one leaves or is counted (" + std::to_string(sent) + " staged, "
            + std::to_string(arrived) + " on the wire, " + std::to_string(dropped) + " dropped)");
    check(most <= Rig::leavesAfterItsAddress,
          "  no more from the old address than the driver had begun with (at most "
            + std::to_string(most) + ")");
    check(missing == 0,
          "  every one from the new address leaves (" + std::to_string(missing) + " do not)");
    check(broken == 0,
          "  every datagram on the wire is whole (" + std::to_string(broken) + " are not)");
    provoked(Rig::saysOfHeldTransmit);
}

template<typename Rig>
void aLinkUpIsToldToTheStack() {
    std::printf("%.*s: link up\n", static_cast<int>(Rig::name.size()), Rig::name.data());
    constexpr std::array<std::uint8_t, 4> group{239, 1, 2, 3};
    Rig                                   rig;
    auto&                                 driver = rig.driver();

    struct Said {
        std::vector<typename Rig::Clock::time_point> announced;
        std::size_t                                  reports{0};
    };

    auto const listen = [&](Said& said, std::chrono::microseconds span) {
        auto const end = Rig::Clock::now() + span;
        while(Rig::Clock::now() < end) {
            rig.pass();
            for(auto const& frame : rig.sent()) {
                if(isAnnouncement(frame)) { said.announced.push_back(Rig::Clock::now()); }
                if(isReportFor(frame, group)) { ++said.reports; }
            }
        }
    };
    // Up from here, whenever the driver sees it: what is said until it is ready and for six seconds more (a chip
    // whose link is read at an interval, Tc6Raw, sees it up to a second after ready()).
    auto const afterUp = [&] {
        Said       said;
        auto const limit = Rig::Clock::now() + 30s;
        while(!driver.ready() && Rig::Clock::now() < limit) { listen(said, 1ms); }
        listen(said, 6s);
        return said;
    };
    auto const twice = [](Said const& said) {
        if(said.announced.size() != 2) { return false; }
        auto const apart = said.announced[1] - said.announced[0];
        return apart >= 1990ms && apart < 2050ms;
    };
    rig.start();
    auto const first = afterUp();
    check(driver.ready() && twice(first),
          "the configured address is announced twice, two seconds apart ("
            + std::to_string(first.announced.size()) + ")");
    check(driver.joinMulticast(Kvasir::Net::IpAddr{Kvasir::Net::Ipv4Address{"239.1.2.3"}}),
          "  a group is joined");
    runFor(rig, 100ms);
    (void)rig.sent();
    nothingUnexpectedSaidYet();
    rig.loseLink();
    runFor(rig, 3s);
    (void)rig.sent();
    Said away;
    listen(away, 3s);
    check(away.announced.empty(), "  the link away: nothing is announced");
    rig.restoreLink();
    auto const again = afterUp();
    check(driver.ready() && twice(again),
          "  the link back: twice again (" + std::to_string(again.announced.size()) + ")");
    check(again.reports != 0, "  and the group is reported again");
    provoked(Rig::saysOfLoss);
}

template<typename Rig>
int run() {
    static_assert(Kvasir::Net::LinkDriver<typename Rig::Driver>);
    beforeReadyEveryCallRefuses<Rig>();
    bringUpReachesReady<Rig>();
    connectTimeoutReachesTheStack<Rig>();
    aBurstArrivesOnce<Rig>();
    aLostLinkIsToldOnceAndComesBack<Rig>();
    aLinkUpIsToldToTheStack<Rig>();
    aBrokenChipIsBroughtBack<Rig>();
    aFullStagingRingIsCounted<Rig>();
    anInjectedLossTakesOneFrame<Rig>();
    portClassReachesTheStack<Rig>();
    framesLostFromTheStagingRingAreCounted<Rig>();
    anOverflowedReceiveRingIsCounted<Rig>();
    anAcknowledgementTakesTheOlderOnesPlace<Rig>();
    nothingStagedLeavesFromAnAddressThatWent<Rig>();
    return finish(Rig::name);
}

}   // namespace LinkContract

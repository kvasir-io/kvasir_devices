// The silent-link watch (LinkSilence.hpp) through the whole stack, on the host link (HostEnvironment.hpp):
// "transmitting without receiving for a window" - and the cases that must NOT end in a restart.
//
//   * frames out, nothing in: after Traits::linkSilence (30 s) from the first unanswered frame the stack asks the
//     neighbour it heard from last - an ARP request for it, three times a second apart (RFC 4861 section 10:
//     MAX_MULTICAST_SOLICIT, RetransTimer) - and when nothing at all arrives, one verdict: silentLinkRestart() once,
//     counted, linkSilenced() until a frame arrives;
//   * a quiet but healthy link - the neighbour answers the probe - never gets one, and costs one probe per window;
//   * a link nobody ever spoke on, and one where nobody can be asked (a broadcast heard, no neighbour learned), never
//     gets one either;
//   * a neighbour that left: the verdicts thin out, the window doubling to 8 x;
//   * the next frame ends it all: silenced no more, the window back to 30 s;
//   * a lost link forgets what was heard, a switched-off watch asks nobody;
//   * IPv6: a neighbour learned by Neighbor Discovery is asked with a Neighbor Solicitation;
//   * with neighbour unreachability detection, which gives the silent neighbour up first, the verdict all the same.
//
// Counters are read by name (forEach), the frames from the link's history.
#include "HostEnvironment.hpp"
#include "kvasir/Net/NetStack.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace {

int failures = 0;
int checks   = 0;

void check(bool               ok,
           std::string const& what) {
    ++checks;
    std::printf("  %-100s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

using namespace Kvasir::Net;
using namespace std::chrono_literals;
using NetFuzz::FuzzClock;

// The watch alone: without the per-neighbour detection (RFC 4861 section 7.3), which would probe the neighbour in use
// and give it up within ten seconds, no question but the watch's goes out. With it, the default:
// testTheWatchOutlivesTheDetection.
struct WatchSizing : NetFuzz::FuzzSizing {
    static constexpr bool neighborReachability = false;
};

struct WatchConfig : NetFuzz::FuzzConfig {
    using Traits = ResolvedTraits<WatchSizing>;
};

// NetFuzz::NullLink for a stack of `Config`: it keeps every frame handed to it, each judged by WireCheck.
template<typename Config>
class TestLink {
public:
    using Stack = NetStack<FuzzClock, Config>;

    TestLink() : stack{NetFuzz::testKey()} {
        stack.host.packetSink
          = PacketSink<typename Config::Traits>::template bind<&TestLink::sink>(*this);
        stack.host.ip            = Config::ipConfig.ownIp;
        stack.host.gateway       = Config::ipConfig.gateway;
        stack.host.subnet        = Config::ipConfig.subnetMask;
        stack.host.mac           = Config::mac;
        stack.host.v6LinkLocal   = linkLocalFromMac(stack.host.mac);
        stack.dhcpClient.enabled = false;   // no server to talk to
        stack.dhcpv6.enabled     = false;
    }

    TestLink(TestLink const&)            = delete;
    TestLink& operator=(TestLink const&) = delete;

    Stack                               stack;
    std::size_t                         transmitted{0};
    bool                                keepFrames{false};
    std::vector<std::vector<std::byte>> frames{};

    bool sink(Packet<typename Config::Traits>&& frame) {
        auto const d = frame.data();
        NetFuzz::requireWellFormed(d, stack.host.mac);
        if(keepFrames) { frames.emplace_back(d.begin(), d.end()); }
        ++transmitted;
        return true;
    }

    void receive(std::span<std::byte> frame) {
        NetFuzz::receiveAccounted(stack, frame, FuzzClock::now());
    }

    void tick(std::chrono::milliseconds by) {
        FuzzClock::advance(by);
        stack.serviceFast(FuzzClock::now());
        stack.serviceSlow(FuzzClock::now());
    }
};

using Link = TestLink<WatchConfig>;

MacAddress const  peerMac{"02:00:00:00:00:fe"};
Ipv4Address const peerIp{"192.0.2.1"};   // FuzzConfig's gateway
Ipv4Address const ourIp{"192.0.2.50"};
MacAddress const  otherMac{"02:00:00:00:00:aa"};

constexpr std::uint16_t udpPort = 9;   // discard: nothing answers it

// One counter of the stack's table, by its report name (so a removed or renamed row reads as missing, -1).
template<typename L>
long counter(L const&         link,
             std::string_view name) {
    long value = -1;
    link.stack.host.stats.forEach([&](std::string_view n, std::string_view, std::uint32_t v) {
        if(n == name) { value = static_cast<long>(v); }
    });
    return value;
}

// An ARP packet as it arrives on the wire (RFC 826).
std::vector<std::byte> arpFrame(std::uint16_t     operation,
                                MacAddress const& senderMac,
                                Ipv4Address       senderIp,
                                Ipv4Address       targetIp,
                                MacAddress const& dstMac) {
    std::vector<std::byte> f(14 + 28, std::byte{0});
    (void)EthHeader::write(std::span<std::byte>{f}, dstMac, senderMac, EtherType::arp);
    auto const a = std::span{f}.subspan(14);
    storeBigEndian<std::uint16_t>(a, 0, 1);        // Ethernet
    storeBigEndian<std::uint16_t>(a, 2, 0x0800);   // IPv4
    a[4] = std::byte{6};
    a[5] = std::byte{4};
    storeBigEndian<std::uint16_t>(a, 6, operation);
    std::ranges::copy(senderMac.octets, a.subspan(8).begin());
    std::ranges::copy(senderIp.octets, a.subspan(14).begin());
    std::ranges::copy(targetIp.octets, a.subspan(24).begin());
    return f;
}

// The peer asks for our address: the stack learns it (a request addressed to us may create an entry) and answers.
template<typename L>
void peerAsks(L& link) {
    auto f = arpFrame(1, peerMac, peerIp, ourIp, MacAddress{"ff:ff:ff:ff:ff:ff"});
    link.receive(std::span<std::byte>{f});
}

// The peer's answer to our question.
template<typename L>
void peerAnswers(L& link) {
    auto f = arpFrame(2, peerMac, peerIp, ourIp, NetFuzz::FuzzConfig::mac);
    link.receive(std::span<std::byte>{f});
}

// ARP requests (operation 1) for `target` among the frames sent since `from`.
template<typename L>
std::size_t arpRequestsFor(L const&    link,
                           Ipv4Address target,
                           std::size_t from = 0) {
    std::size_t n = 0;
    for(std::size_t i = from; i < link.frames.size(); ++i) {
        auto const& f = link.frames[i];
        if(f.size() < 42 || loadBigEndian<std::uint16_t>(f, 12) != 0x0806) { continue; }
        if(loadBigEndian<std::uint16_t>(f, 14 + 6) != 1) { continue; }
        if(std::ranges::equal(std::span{f}.subspan(14 + 24, 4), target.octets)) { ++n; }
    }
    return n;
}

// Neighbor Solicitations (type 135, RFC 4861 section 4.3) for `target`.
std::size_t neighborSolicitationsFor(Link const& link,
                                     Ipv6Address target) {
    std::size_t n = 0;
    for(auto const& f : link.frames) {
        if(f.size() < 14 + 40 + 24 || loadBigEndian<std::uint16_t>(f, 12) != 0x86dd) { continue; }
        if(std::to_integer<std::uint8_t>(f[14 + 6]) != 58
           || std::to_integer<std::uint8_t>(f[14 + 40]) != 135)
        {
            continue;
        }
        if(std::ranges::equal(std::span{f}.subspan(14 + 40 + 8, 16), target.bytes)) { ++n; }
    }
    return n;
}

// A host on the link nobody resolves: a broadcast with an EtherType the stack counts and drops (0x88b5: no
// enumerator of EtherType, so it goes into the frame as bytes).
void strangerBroadcasts(Link& link) {
    std::vector<std::byte>     f(60, std::byte{0x5a});
    std::span<std::byte> const frame{f};
    (void)EthHeader::write(frame, MacAddress{"ff:ff:ff:ff:ff:ff"}, otherMac, EtherType::ipv4);
    storeBigEndian<std::uint16_t>(frame, EthHeader::etherTypeOffset, 0x88b5);
    link.receive(frame);
}

// A link with the history on, its clock at zero, its port open.
template<typename L>
struct BoardOf {
    L                                         link{};
    Kvasir::Net::UdpSocket<typename L::Stack> port;
    std::vector<FuzzClock::time_point>        restarts{};
    std::size_t                               answeredProbes{0};
    bool answer{false};   // the peer answers our ARP requests for it

    BoardOf() : port{link.stack.openUdp(udpPort)} {
        FuzzClock::reset();
        link.keepFrames = true;
    }

    BoardOf(BoardOf const&)            = delete;
    BoardOf& operator=(BoardOf const&) = delete;

    void send() {
        std::array<std::byte, 16> const payload{};
        (void)port.sendTo(UdpEndpoint{IpAddr{peerIp}, udpPort},
                          std::span<std::byte const>{payload});
    }

    // `span` of passes 100 ms apart; a datagram to the peer every `every` (none at zero). Each verdict's time is
    // kept, and when `answer` is set every new ARP request for the peer is answered at once.
    void run(std::chrono::milliseconds span,
             std::chrono::milliseconds every = 1s) {
        auto const end      = FuzzClock::now() + span;
        auto       nextSend = FuzzClock::now();
        while(FuzzClock::now() < end) {
            if(every != 0ms && FuzzClock::now() >= nextSend) {
                send();
                nextSend += every;
            }
            auto const before = link.frames.size();
            link.tick(100ms);
            if(link.stack.silentLinkRestart()) { restarts.push_back(FuzzClock::now()); }
            if(answer && arpRequestsFor(link, peerIp, before) != 0) {
                ++answeredProbes;
                peerAnswers(link);
            }
        }
    }
};

using Board = BoardOf<Link>;

void testFramesOutAndNothingInEndInOneVerdict() {
    std::printf("frames out, nothing in\n");
    Board b;
    peerAsks(b.link);
    b.link.tick(100ms);
    check(b.link.stack.arp.lookup(peerIp).has_value(), "the peer that asked for us is learned");
    auto const first = FuzzClock::now();
    b.run(29'800ms);
    check(arpRequestsFor(b.link, peerIp) == 0,
          "no question for 30 s after the first unanswered frame");
    check(counter(b.link, "link_silence_probes") == 0, "  and none counted");
    b.run(400ms);
    check(arpRequestsFor(b.link, peerIp) == 1, "at 30 s the peer is asked (an ARP request for it)");
    b.run(1000ms);
    check(arpRequestsFor(b.link, peerIp) == 2, "  again a second later (RetransTimer)");
    b.run(1000ms);
    check(arpRequestsFor(b.link, peerIp) == 3, "  and a third time (MAX_MULTICAST_SOLICIT)");
    check(b.restarts.empty(), "no verdict while the last probe's answer time runs");
    check(!b.link.stack.linkSilenced(), "  and the link not silenced yet");
    b.run(1000ms);
    check(b.restarts.size() == 1, "one verdict a second after the third probe");
    check(!b.restarts.empty() && b.restarts.front() - first >= 33s
            && b.restarts.front() - first < 33'300ms,
          "  33 s after the first unanswered frame");
    check(counter(b.link, "link_silence_probes") == 3, "three probes counted");
    check(counter(b.link, "link_silent_restarts") == 1, "one restart counted");
    check(b.link.stack.linkSilenced(), "the link stays silenced");
    check(!b.link.stack.silentLinkRestart(), "silentLinkRestart() answers each verdict once");
    check(neighborSolicitationsFor(b.link, linkLocalFromMac(peerMac)) == 0,
          "no NS: no IPv6 neighbour was learned");
}

void testAQuietButHealthyLinkIsNeverRestarted() {
    std::printf("a quiet but healthy link: the neighbour answers\n");
    Board b;
    b.answer = true;
    peerAsks(b.link);
    b.run(10min);
    check(b.restarts.empty(), "ten minutes of frames out and the neighbour answering: no verdict");
    check(counter(b.link, "link_silent_restarts") == 0, "  none counted");
    auto const probes = counter(b.link, "link_silence_probes");
    check(probes >= 15 && probes <= 20,
          "one probe per window, answered at once (" + std::to_string(probes) + " in 10 min)");
    check(!b.link.stack.linkSilenced(), "never silenced");

    // Only our own periodic frames go out - the multicast re-reports every minute - and the neighbour answers.
    std::printf("an idle link: only our own frames out\n");
    Board idle;
    idle.answer = true;
    peerAsks(idle.link);
    idle.run(10min, 0ms);
    check(idle.restarts.empty(), "ten idle minutes: no verdict");
    check(idle.link.transmitted > 5,
          "  while the stack sent its own frames (" + std::to_string(idle.link.transmitted) + ")");
    // The neighbour's entry expired after a minute (arpEntryTtl); its answer to a probe is one we asked for, so it
    // is taken - not refused as unsolicited - and the entry is valid again.
    check(counter(idle.link, "neighbor_unsolicited_ignored") == 0,
          "  each answer to a probe taken as solicited");
    check(idle.link.stack.arp.lookup(peerIp).has_value(),
          "  and the neighbour's entry valid again");
}

void testTheNeighbourHeardFromLastIsAsked() {
    std::printf("two neighbours: the one heard from last is asked\n");
    Board             b;
    Ipv4Address const second{"192.0.2.2"};
    MacAddress const  secondMac{"02:00:00:00:00:fd"};
    peerAsks(b.link);
    b.link.tick(5s);
    auto f = arpFrame(1, secondMac, second, ourIp, MacAddress{"ff:ff:ff:ff:ff:ff"});
    b.link.receive(std::span<std::byte>{f});
    b.link.tick(100ms);
    b.run(31s);
    check(arpRequestsFor(b.link, second) == 1, "the neighbour heard from last is asked");
    check(arpRequestsFor(b.link, peerIp) == 0, "  not the one before it");
}

void testALinkNobodySpokeOnProvesNothing() {
    std::printf("never heard, or nobody to ask\n");
    Board never;
    never.run(5min);
    check(never.link.transmitted > 0, "frames went out on a link nothing ever arrived from");
    check(never.restarts.empty(), "  no verdict");
    check(counter(never.link, "link_silence_probes") == 0, "  nobody asked");

    Board nobody;
    strangerBroadcasts(nobody.link);
    nobody.run(5min);
    check(nobody.link.stack.host.stats.framesReceived == 1,
          "one broadcast heard, no neighbour learned from it");
    check(nobody.restarts.empty(), "  no verdict without a neighbour to ask");
    check(counter(nobody.link, "link_silence_probes") == 0, "  and no probe counted");
}

void testANeighbourThatLeftIsRetriedMoreAndMoreRarely() {
    std::printf("the neighbour left: the verdicts thin out\n");
    Board b;
    peerAsks(b.link);
    b.link.tick(100ms);
    b.run(15min);
    // Windows of 30, 60, 120, 240 and 240 s, each from the first frame out after the verdict before (the next
    // datagram, within a second) and followed by 3 s of probes: verdicts at about 33, 97, 221, 465 and 709 s.
    check(b.restarts.size() == 5,
          "five verdicts in 15 minutes (" + std::to_string(b.restarts.size()) + ")");
    bool spacing = b.restarts.size() == 5;
    for(std::size_t i = 1; spacing && i < b.restarts.size(); ++i) {
        auto const window = 30s * (1U << std::min<std::size_t>(i, 3));
        auto const gap    = b.restarts[i] - b.restarts[i - 1];
        spacing           = gap >= window + 3s && gap <= window + 4'200ms;
    }
    check(spacing, "  each window twice the last, up to 8 x");
    check(b.link.stack.linkSilenced(), "silenced throughout");
}

void testTheNextFrameEndsIt() {
    std::printf("a frame arrives: recovered\n");
    Board b;
    peerAsks(b.link);
    b.link.tick(100ms);
    b.run(34s);
    check(b.restarts.size() == 1, "one verdict");
    check(b.link.stack.linkSilenced(), "silenced");
    peerAnswers(b.link);
    b.link.tick(100ms);
    check(!b.link.stack.linkSilenced(), "the next frame in ends the silence");
    auto const probesBefore = counter(b.link, "link_silence_probes");
    b.run(29'500ms);
    check(counter(b.link, "link_silence_probes") == probesBefore,
          "the window is 30 s again: no probe before it");
    b.run(5s);
    check(b.restarts.size() == 2, "  and a verdict after it");
}

void testALostLinkForgetsWhatItHeard() {
    std::printf("a lost link, a watch switched off\n");
    Board b;
    peerAsks(b.link);
    b.link.tick(100ms);
    b.link.stack.onLinkLost(FuzzClock::now());
    b.run(2min);
    check(b.restarts.empty(), "after a link loss: no verdict until something is heard again");
    check(counter(b.link, "link_silence_probes") == 0, "  nobody asked");

    // A verdict reached on a link that is then lost: the new link is not silenced, and the verdict nobody acted on
    // yet is not acted on any more.
    Board lost;
    peerAsks(lost.link);
    lost.link.tick(100ms);
    for(int pass = 0; pass < 400 && counter(lost.link, "link_silent_restarts") == 0; ++pass) {
        if(pass % 10 == 0) { lost.send(); }
        lost.link.tick(100ms);
    }
    check(counter(lost.link, "link_silent_restarts") == 1 && lost.link.stack.linkSilenced(),
          "a verdict, not yet acted on");
    lost.link.stack.onLinkLost(FuzzClock::now());
    check(!lost.link.stack.linkSilenced(), "after the link loss the link is not silenced");
    check(!lost.link.stack.silentLinkRestart(), "  and the old link's verdict is dropped");

    Board off;
    peerAsks(off.link);
    off.link.tick(100ms);
    off.link.stack.watchSilence(false);
    off.run(2min);
    check(off.restarts.empty() && counter(off.link, "link_silence_probes") == 0,
          "a watch switched off asks nobody");
    off.link.stack.watchSilence(true);
    off.run(40s);
    check(off.restarts.size() == 1, "switched on again, it judges again");
}

// A Neighbor Solicitation from `from`, for our link-local address, with its source link-layer address option (RFC
// 4861 sections 4.3, 4.6.1): a neighbour that asks us is a neighbour learned.
std::vector<std::byte> solicitationFrom(Ipv6Address const& from,
                                        MacAddress const&  fromMac,
                                        Ipv6Address const& ours) {
    std::vector<std::byte> icmp(32, std::byte{0});
    icmp[0] = std::byte{135};
    std::ranges::copy(ours.bytes, icmp.begin() + 8);
    icmp[24] = std::byte{1};   // source link-layer address
    icmp[25] = std::byte{1};   // 8 bytes
    std::ranges::copy(fromMac.octets, icmp.begin() + 26);
    Ipv6Address const      dst = ours.solicitedNode();
    std::vector<std::byte> f(14 + 40 + icmp.size(), std::byte{0});
    (void)
      EthHeader::write(std::span<std::byte>{f}, ipv6MulticastMac(dst), fromMac, EtherType::ipv6);
    auto const ip = std::span{f}.subspan(14);
    ip[0]         = std::byte{0x60};
    storeBigEndian<std::uint16_t>(ip, 4, static_cast<std::uint16_t>(icmp.size()));
    ip[6] = std::byte{58};
    ip[7] = std::byte{255};
    std::ranges::copy(from.bytes, ip.subspan(8).begin());
    std::ranges::copy(dst.bytes, ip.subspan(24).begin());
    storeBigEndian<std::uint16_t>(icmp,
                                  2,
                                  l4ChecksumV6(from, dst, 58, std::span<std::byte const>{icmp}));
    std::ranges::copy(icmp, ip.subspan(40).begin());
    return f;
}

void testAnIpv6NeighbourIsAskedWithANeighborSolicitation() {
    std::printf("IPv6: the neighbour is asked with an NS\n");
    Board             b;
    Ipv6Address const peerV6 = linkLocalFromMac(peerMac);
    auto              ns     = solicitationFrom(peerV6, peerMac, b.link.stack.host.v6LinkLocal);
    b.link.receive(std::span<std::byte>{ns});
    b.link.tick(100ms);
    check(b.link.stack.ndp.lookup(peerV6).has_value(), "the neighbour that asked is learned");
    auto port = b.link.stack.openUdp(udpPort + 1);
    for(int i = 0; i < 40; ++i) {
        std::array<std::byte, 16> const payload{};
        (void)port.sendTo(UdpEndpoint{IpAddr{peerV6}, udpPort},
                          std::span<std::byte const>{payload});
        for(int t = 0; t < 10; ++t) {
            b.link.tick(100ms);
            if(b.link.stack.silentLinkRestart()) { b.restarts.push_back(FuzzClock::now()); }
        }
    }
    check(neighborSolicitationsFor(b.link, peerV6) == 3, "three Neighbor Solicitations for it");
    check(arpRequestsFor(b.link, peerIp) == 0, "no ARP request: no IPv4 neighbour was learned");
    check(b.restarts.size() == 1, "and the verdict");
}

// With the per-neighbour detection on - the default - frames out to the peer and nothing in: it is probed
// (DELAY_FIRST_PROBE_TIME, then MAX_UNICAST_SOLICIT probes RetransTimer apart) and given up within ten seconds (RFC
// 4861 section 7.3.3: "the entry SHOULD be deleted"). The watch asks the neighbour heard from last all the same, and
// the dead receive path still ends in its verdict: a neighbour given up is no longer used, but not forgotten.
void testTheWatchOutlivesTheDetection() {
    std::printf(
      "with neighbour unreachability detection: the peer given up, the verdict all the same\n");
    static_assert(NetFuzz::FuzzTraits::neighborReachability, "the detection is on by default");
    BoardOf<NetFuzz::NullLink> b;
    peerAsks(b.link);
    b.link.tick(100ms);
    auto const first = FuzzClock::now();
    b.run(10s);
    check(!b.link.stack.arp.lookup(peerIp).has_value()
            && counter(b.link, "neighbor_unreachable") == 1,
          "the peer probed and given up within ten seconds");
    b.run(24s);
    check(counter(b.link, "link_silence_probes") == 3,
          "the watch asked it three times all the same");
    check(b.restarts.size() == 1 && b.restarts.front() - first < 34s,
          "  and its verdict came after the window and the probes");
}

}   // namespace

int main() {
    // Provoked on purpose: the silence watch's verdict is what these cases are about.
    UcLogShim::allow("net: frames out and nothing in");
    std::printf("link silence tests\n");
    testFramesOutAndNothingInEndInOneVerdict();
    testAQuietButHealthyLinkIsNeverRestarted();
    testTheNeighbourHeardFromLastIsAsked();
    testALinkNobodySpokeOnProvesNothing();
    testANeighbourThatLeftIsRetriedMoreAndMoreRarely();
    testTheNextFrameEndsIt();
    testALostLinkForgetsWhatItHeard();
    testAnIpv6NeighbourIsAskedWithANeighborSolicitation();
    testTheWatchOutlivesTheDetection();
    std::printf("\n%d checks, %d failed\n", checks, failures);
    return failures == 0 ? 0 : 1;
}

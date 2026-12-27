#pragma once
// NetStack<Clock, Config> — hardware-agnostic protocol stack assembly.
//
// Bundles all protocol layers (ARP, IPv4, IPv6, NDP, SLAAC, UDP, TCP, DHCP)
// into one object and exposes:
//   - on_frame(frame, now)  — feed a received Ethernet frame into the stack
//   - serviceFast(now)     — call every poll tick (TCP timers)
//   - serviceSlow(now)     — call every few ms (ARP, NDP, SLAAC, DHCP)
//   - application API: udpBind / tcpListen / tcp_accept / joinMulticast …
//
// Hardware drivers (W5500Raw, TC6Raw, …) own a NetStack member, set
// host.packetSink to their TX function, and call on_frame / service_*.
//
// Config requirements (same convention as W5500Raw::Config):
//   static constexpr MacAddress       mac = ...;    // hardware MAC address
//   static constexpr std::string_view hostname = ...;   // DHCP hostname
//   static constexpr [DhcpIpConfig|StaticIpConfig] ipConfig{};
//   static constexpr bool enableDhcpv6 = true;     // optional, defaults to false

#include "kvasir/Net/Arp.hpp"
#include "kvasir/Net/Dhcp.hpp"
#include "kvasir/Net/Dhcpv6.hpp"
#include "kvasir/Net/EntropyPool.hpp"
#include "kvasir/Net/Ethernet.hpp"
#include "kvasir/Net/FaultInjection.hpp"
#include "kvasir/Net/Handles.hpp"
#include "kvasir/Net/Host.hpp"
#include "kvasir/Net/Hot.hpp"
#include "kvasir/Net/Icmp.hpp"
#include "kvasir/Net/Icmpv6.hpp"
#include "kvasir/Net/Instant.hpp"
#include "kvasir/Net/IpAddr.hpp"
#include "kvasir/Net/Ipv4.hpp"
#include "kvasir/Net/Ipv6.hpp"
#include "kvasir/Net/L3.hpp"
#include "kvasir/Net/LinkSilence.hpp"
#include "kvasir/Net/Log.hpp"
#include "kvasir/Net/NetFormatters.hpp"
#include "kvasir/Net/NetTraits.hpp"
#include "kvasir/Net/RouterAdvertiser.hpp"
#include "kvasir/Net/Slaac.hpp"
#include "kvasir/Net/Tcp.hpp"
#include "kvasir/Net/TcpConnectionPool.hpp"
#include "kvasir/Net/Udp.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <string_view>
#include <type_traits>
#include <utility>

namespace Kvasir::Net {

// The v6 headers name protocol 58 on its own, because they do not otherwise
// depend on the v4 header that carries IpProto. This is the only place both
// spellings are visible, so it is where they are held to each other.
static_assert(std::to_underlying(IpProto::icmpv6) == icmpv6Protocol);
static_assert(std::to_underlying(IpProto::tcp) == tcpNextHeader);
static_assert(std::to_underlying(IpProto::udp) == udpNextHeader);

// Config::mac, a value or a function ("One image for many devices" below).
template<typename Config>
constexpr MacAddress configMac() {
    if constexpr(requires { Config::mac(); }) {
        return Config::mac();
    } else {
        return Config::mac;
    }
}

// For a driver that takes Config::mac as a value only (each but W5500Raw), in its class body before anything else reads
// the address: a function is refused here by name - without it, by the template errors of its uses, or only once a
// member that uses it is called.
template<typename Config>
consteval bool validateMacIsAValue() {
    static_assert(
      !requires { Config::mac(); },
      "NetStack: this driver takes Config::mac as a value, not as a function - "
      "`static constexpr MacAddress mac = \"..\"_mac;`");
    return true;
}

// What a Config has to provide, checked with a message each. Without this a
// missing or mistyped member surfaced as a forty-line template diagnostic
// somewhere inside Dhcp.hpp.
//
//   struct NetCfg {
//       using Traits = MyTraits;                              // optional
//       static constexpr MacAddress       mac = "de:ad:be:ef:00:01"_mac;
//       static constexpr std::string_view hostname = "board";  // DHCP only
//       static constexpr DhcpIpConfig     ipConfig{};         // or StaticIpConfig{...}
//       static constexpr bool             enableDhcpv6 = true; // optional
//   };
//
// One image for many devices: `mac` and `hostname` may each be a function instead, asked while the device runs -
// `static MacAddress mac() { return ..; }`, `static std::string_view hostname() { return ..; }`. It gives the same
// answer every time and is ready before the driver's first poll. W5500Raw is the driver that takes `mac` so, the others
// refuse it (validateMacIsAValue). What no compiler sees is the application's to keep: the group bit clear, a name of
// 1..63 characters (a longer one is left out of the DHCP messages).
template<typename Config>
consteval bool validateConfig() {
    static_assert(
      requires { Config::mac; },
      "NetStack: Config::mac is missing - `static constexpr MacAddress mac = \"..\"_mac;`");
    if constexpr(requires { Config::mac(); }) {
        static_assert(std::is_same_v<std::remove_cvref_t<decltype(Config::mac())>, MacAddress>,
                      "NetStack: Config::mac is a function that returns no MacAddress");
    } else if constexpr(requires { Config::mac; }) {
        static_assert(std::is_same_v<std::remove_cvref_t<decltype(Config::mac)>, MacAddress>,
                      "NetStack: Config::mac must be a MacAddress or a function that returns one, "
                      "not a string");
        if constexpr(std::is_same_v<std::remove_cvref_t<decltype(Config::mac)>, MacAddress>) {
            constexpr auto first = std::to_integer<unsigned>(Config::mac.octets[0]);
            static_assert((first & 0x01U) == 0,
                          "NetStack: Config::mac is a multicast address (first octet odd) - "
                          "a host MAC must have the group bit clear");
            static_assert(!std::ranges::all_of(Config::mac.octets,
                                               [](std::byte b) { return b == std::byte{0}; }),
                          "NetStack: Config::mac is all zero");
        }
    }
    static_assert(
      requires { Config::ipConfig; },
      "NetStack: Config::ipConfig is missing - `static constexpr DhcpIpConfig ipConfig{};` "
      "for DHCP, or a StaticIpConfig{own_ip, gateway, subnet_mask}");
    if constexpr(requires { Config::ipConfig; }) {
        using Ip = std::remove_cvref_t<decltype(Config::ipConfig)>;
        static_assert(std::is_same_v<Ip, DhcpIpConfig> || std::is_same_v<Ip, StaticIpConfig>,
                      "NetStack: Config::ipConfig must be a DhcpIpConfig or a StaticIpConfig");
        if constexpr(std::is_same_v<Ip, DhcpIpConfig>) {
            static_assert(
              requires { Config::hostname; },
              "NetStack: DHCP is on (ipConfig is a DhcpIpConfig) but Config::hostname is "
              "missing - `static constexpr std::string_view hostname = \"..\";`");
        }
    }
    if constexpr(requires { Config::hostname(); }) {
        static_assert(
          std::is_same_v<std::remove_cvref_t<decltype(Config::hostname())>, std::string_view>,
          "NetStack: Config::hostname is a function that returns no std::string_view");
    } else if constexpr(requires { Config::hostname; }) {
        static_assert(std::is_convertible_v<decltype(Config::hostname), std::string_view>,
                      "NetStack: Config::hostname must be a std::string_view or a function that "
                      "returns one");
        if constexpr(std::is_convertible_v<decltype(Config::hostname), std::string_view>) {
            constexpr std::string_view name{Config::hostname};
            static_assert(!name.empty() && name.size() <= 63,
                          "NetStack: Config::hostname must be 1..63 characters (one DNS label)");
        }
    }
    if constexpr(requires { Config::enableDhcpv6; }) {
        static_assert(std::is_same_v<std::remove_cvref_t<decltype(Config::enableDhcpv6)>, bool>,
                      "NetStack: Config::enableDhcpv6 must be a bool");
    }
    // Members that COMPILE here and do nothing, because ResolvedTraits reads
    // them from the Traits struct and never looks at the Config. Each of
    // these is a mistake somebody actually made (dhcpServerControl cost a
    // flash cycle and reported "dhcpd not compiled in" from a build that
    // looked correct), and a member that is silently ignored is worse than a
    // build error saying where it belongs.
    static_assert(
      !requires { Config::dhcpServerControl; },
      "NetStack: dhcpServerControl belongs in the TRAITS struct, not the Config - "
      "here it compiles and does nothing (ResolvedTraits reads the traits)");
    static_assert(
      !requires { Config::metrics; },
      "NetStack: metrics belongs in the TRAITS struct, not the Config - "
      "here it compiles and does nothing");
    static_assert(
      !requires { Config::faultInjection; },
      "NetStack: faultInjection belongs in the TRAITS struct, not the Config - "
      "here it compiles and does nothing");
    // Name the traits explicitly. The silent fallback to the library defaults
    // served a t1s board 8 connections and no arena while the config beside
    // it said 20 - and the two boards then failed DIFFERENT tests for no
    // visible reason. `using Traits = Kvasir::Net::BaseNetTraits;` is the
    // one-line way to say "the defaults, on purpose".
    static_assert(
      requires { typename Config::Traits; },
      "NetStack: Config names no Traits - add `using Traits = ...;` "
      "(BaseNetTraits to take the library defaults deliberately)");
    return true;
}

template<typename ClockT, typename Config_>
struct NetStack {
    using Clock  = ClockT;
    using Config = Config_;

    static_assert(validateConfig<Config>());
    // All sizing/timing knobs come from the traits the Config names (or the
    // library defaults when it names none) - see NetTraits.hpp.
    using Traits     = net_traits_of_t<Config>;
    using time_point = typename Clock::time_point;

    static constexpr bool hasDhcp
      = std::is_same_v<DhcpIpConfig, std::remove_cvref_t<decltype(Config::ipConfig)>>;

    static constexpr bool wantDhcpv6 = [] {
        if constexpr(requires { Config::enableDhcpv6; }) {
            return Config::enableDhcpv6;
        } else {
            return false;
        }
    }();

    // ---------- zero-copy buffer pool + protocol layers -----------------------
    // (layers are public for DHCP client access)
    PacketPool<Traits>              pool{};
    HostContext<Traits>             host;
    ArpResolver<Clock, Traits>      arp{host};
    Ipv4Layer<Clock, Traits>        ipv4{host, arp};
    NdpResolver<Clock, Traits>      ndp{host};
    Ipv6Layer<Clock, Traits>        ipv6{host, ndp};
    L3<Clock, Traits>               l3{ipv4, ipv6};
    UdpDemux<Clock, Traits>         udp{&host, &l3};
    Tcp<Clock, Traits>              tcp{host, l3};
    Slaac<Clock, Traits>            slaac{host, ndp};
    RouterAdvertiser<Clock, Traits> advertiser{host};

    // Socket pools live here; UdpDemux holds type-erased refs.
    //
    // Two classes, for the same reason the packet pool has two slot classes: a
    // bulk port needs a queue that absorbs a burst, a service port holds one
    // small request at a time, and sizing every port for the burst is what
    // makes the UDP line the third-largest thing in the stack.
    std::array<Kvasir::Net::UdpSocketSlot<Clock, Traits>, Traits::udpSockets> udpPool{};
    std::array<Kvasir::Net::UdpSocketSlot<Clock, Traits, Traits::udpServiceDatagrams>,
               Traits::udpServiceSockets>
      udpServicePool{};

    // ---------- exported aliases (mirror W5500Raw conventions) ----------------
    using UdpSlot                            = Kvasir::Net::UdpSocketSlot<Clock, Traits>;
    using TcpConn                            = TcpConnection<Clock, Traits>;
    static constexpr std::size_t tcpPoolSize = decltype(tcp)::connectionCount;

    // What a handle points at, whichever class it came from.
    using UdpSocketRef = UdpSocketBase<Clock, Traits>;

    // ---------- DHCP (templated on NetStack itself) ---------------------------
    using DhcpClient_t = std::conditional_t<hasDhcp, DhcpClient<NetStack>, EmptyDhcpClient>;
    DhcpClient_t dhcpClient{*this};
    // Same elision for v6: the real client was instantiated even when the
    // config never asked for DHCPv6 - RAM (its 130-byte DUID buffer among it)
    // for a feature serviceSlow() would never service.
    using Dhcpv6Client_t
      = std::conditional_t<wantDhcpv6, Dhcpv6Client<NetStack>, EmptyDhcpv6Client>;
    Dhcpv6Client_t dhcpv6{*this};

    // `key` is the 128-bit secret every unguessable value is drawn from (RFC
    // 6528 initial sequence numbers, ports, transaction ids: Isn.hpp), from
    // the platform's entropy (EntropyPool.hpp). A constructor argument, so no
    // stack exists without it. Build the stack - and the driver or Node that
    // holds it - as a static inside main, not at namespace scope: global
    // constructors run before the periphery clocks and the Startup list's
    // phases (Kvasir_SDK StartUp.hpp, StartupImpl::ResetISR), so a TRNG read
    // there is still in reset; a function-local static is built when main
    // first reaches it, after them.
    explicit NetStack(SecretKey key) : host{key} { host.pool = &pool; }

    // ---------- socket pools (internal) ---------------------------------------

    // Which pool a port comes from.
    //
    // The caller decides, because only the caller knows what the port is for -
    // and inferring it from the port number would be wrong the first time
    // somebody runs bulk traffic over a well-known one. The stack's own
    // clients (DHCP, DNS, SNTP, mDNS, PTP) ask for `service` themselves, so
    // most of the benefit needs no application change at all.
    //
    // A service request falls back to the bulk pool when no service socket is
    // free, and vice versa: running out of one class must degrade to using
    // more memory, never to a port that will not open.
private:
    UdpSocketBase<Clock,
                  Traits>*
    udpBind(std::uint16_t port,
            PortClass     which = PortClass::bulk) {
        // An armed table_full (FaultInjection.hpp): as if every socket were bound.
        if(FaultInjectorT<Traits::faultInjection>::instance().fire(FaultKind::tableFull)) {
            return nullptr;
        }
        if(which == PortClass::service) {
            if(auto* socket = bindFrom(udpServicePool, port, which)) { return socket; }
            return bindFrom(udpPool, port, which);
        }
        if(auto* socket = bindFrom(udpPool, port, which)) { return socket; }
        return bindFrom(udpServicePool, port, which);
    }

    void udpRelease(UdpSocketBase<Clock,
                                  Traits>* socket) {
        if(socket != nullptr) { udp.remove(*socket); }
    }

    template<typename SocketPool>
    UdpSocketBase<Clock,
                  Traits>*
    bindFrom(SocketPool&   sockets,
             std::uint16_t port,
             PortClass     which) {
        for(auto& socket : sockets) {
            if(socket.inUse) { continue; }
            socket.portClass = which;
            return udp.add(socket, port) ? &socket : nullptr;
        }
        return nullptr;
    }

public:
    // Join a multicast group: the IP layer accepts datagrams to it, and the network is told (IGMPv2 Report,
    // MLDv1 Report). Joins are counted, one per call, so two users of one group each leave it. False when the
    // table (four per family) is full. The all-systems and all-nodes groups (224.0.0.1, ff02::1) are listened
    // on regardless and never reported (RFC 2236 section 6, RFC 2710 section 5), nor is a group of the reserved or
    // the node-local scope (HostContext::isReported).
    bool joinMulticast(IpAddr group) {
        if(group.isV4()) {
            bool const ok = host.v4Groups.join(group.v4());
            if(ok && host.hasIp() && group.v4() != allHostsMulticast) {
                ipv4.sendIgmpReport(group.v4());
            }
            return ok;
        }
        bool const ok = host.v6Groups.join(group.v6());
        if(ok && host.hasV6() && host.isReported(group.v6())) { ndp.sendMldReport(group.v6()); }
        return ok;
    }

    // Undo one joinMulticast. When the last join of a group is undone the group is left: the IP layer drops
    // its datagrams again, and the network is told - an IGMPv2 Leave Group to 224.0.0.2 (RFC 2236 section 3;
    // needs our IPv4 address, as the Report does) or an MLDv1 Done to ff02::2 (RFC 2710 section 4; from :: when
    // there is no link-local address yet, RFC 3590). False when the group was not joined.
    bool leaveMulticast(IpAddr group) {
        if(group.isV4()) {
            auto const left = host.v4Groups.leave(group.v4());
            if(left == GroupLeave::left) { placesMoved(); }
            if(left == GroupLeave::left && host.hasIp() && group.v4() != allHostsMulticast) {
                ipv4.sendIgmpLeave(group.v4());
            }
            return left != GroupLeave::notJoined;
        }
        auto const left = host.v6Groups.leave(group.v6());
        if(left == GroupLeave::left) { placesMoved(); }
        if(left == GroupLeave::left && host.isReported(group.v6())) { ndp.sendMldDone(group.v6()); }
        return left != GroupLeave::notJoined;
    }

    // Re-announce EVERY joined multicast group. The driver calls this when
    // the link comes back: a rejoin is a new association and the access
    // point's snooping state for this station is gone with the old one -
    // and the groups whose services deliberately hold their sockets across
    // link loss (PTP; the metrics group) are exactly the ones no service
    // restart will ever re-join. Found on the radio: after "connection lost
    // - rejoining", flood-range multicast (mDNS) kept working while every
    // snooped group went silently deaf.
    void reannounceMulticast() {
        host.oweReports();
        sayOwed();
    }

    // The driver's report that the link is up and takes frames: at the first start, and each time it is back. An
    // address the host holds already - a configured one, an access point's own, or a lease a wireless station keeps
    // over a lost association - is announced, twice (ArpResolver::announce): a board put in the place of another one
    // is unreachable from every host that still has the old one's hardware address in its cache, until that entry
    // ages out or the board speaks to that host. One a lease brings later is announced by the DHCP client. And every
    // multicast group is said again.
    void onLinkUp(time_point now) {
        arp.announce(now);
        reannounceMulticast();
    }

    // Say who we are, to everybody: the station is where it was on its network, and reaches it another way. A
    // wireless station whose chip moved it to another access point of the same network keeps its addresses and
    // its connections - and nothing addressed to it arrives until a frame of its own has gone out, because
    // bridges and access points forward to where they last HEARD a station (seen on a mesh: 22 s, ended by the
    // station's next frame). So: an ARP announcement (RFC 5227 section 2.3), an unsolicited neighbour
    // advertisement for every assigned address (RFC 4861 section 7.2.6 - to all nodes, Solicited clear; the
    // section speaks of a changed link-layer address, the frame serves a changed path as well), and every
    // multicast group again (the new access point has no snooping state for us).
    //
    // RFC 5227 section 2.1 has a host PROBE again "when an 802.11 wireless interface associates with a new base
    // station". Not done: probing means not using the address meanwhile, and a station that roamed inside its
    // network has connections on it. The announcement, and the conflict detection that runs all the time
    // (Arp.hpp), stand in. RFC 4861 section 7.2.6 asks for "a small delay" between the advertisements of several
    // addresses: there is none - a handful of frames.
    //
    // What the link refuses is owed, one by one: it goes on a later pass, with those behind it (sayOwed).
    void announcePresence(time_point now) {
        arp.announceOnce(now);
        advertisementsOwed_ = everyAddress;
        host.oweReports();
        sayOwed();
    }

    // The driver's report that the point of attachment changed while the link stayed up (a roam). Tell the network
    // (announcePresence - the driver repeats that once, RFC 5227's ANNOUNCE_NUM is 2) and ask it: the DHCP lease
    // is renewed now (DhcpClient::confirm), and the routers are solicited so that prefixes and lifetimes are
    // theirs again (RFC 4861 section 6.3.7). An address DHCPv6 assigned is asked about (Dhcpv6Client::confirm,
    // RFC 8415 section 18.2.12). Addresses and connections are kept: this is not a link that went down.
    void attachmentChanged(time_point now) {
        ++host.stats.attachmentChanges;
        announcePresence(now);
        dhcpClient.confirm(now);
        dhcpv6.confirm(now);
        ndp.solicitRouters();
    }

    // The driver's report that the link is attached again and the addresses were kept (a station that joined its
    // network again): a DHCP client still on its way to a lease asks at once, one that holds its lease asks for
    // it - by the request whose answer comes by broadcast (DhcpClient::attached).
    void attachedAgain(time_point now) { dhcpClient.attached(now); }

    // True once per verdict of the DHCP client: it has asked for Traits::dhcpSilence and no reply came
    // (DhcpClient::silence). Asked by a driver whose attachment can be made anew, which then makes it anew: the
    // exchange is the one proof that broadcast reaches this station. Out of line as the silent-link look is.
    [[nodiscard]] [[NET_COLD]] bool dhcpSilence(time_point now) { return dhcpClient.silence(now); }

    bool tcpListen(std::uint16_t port,
                   PortClass     which = PortClass::bulk) {
        return tcp.listen(port, which);
    }

    // ---- the application interface ----------------------------------------
    // Sockets and connections as move-only owning objects. The pointer-based
    // calls they are built on are private below: there used to be two public
    // ways to open a connection, and the raw one handed out a pointer whose
    // release was the caller's job. Stack components and tests that need the
    // connection object itself go through the `tcp` layer directly.
    // The empty handle says why it is empty: UdpSocket::failure().
    // Qualified: `UdpSocket` is also a member alias name in the drivers that
    // wrap this class, and [basic.scope.class] wants the template named
    // unambiguously here (gcc -Wchanges-meaning).
    Kvasir::Net::UdpSocket<NetStack> openUdp(std::uint16_t port,
                                             PortClass     which = PortClass::bulk) {
        if(udp.isBound(port)) { return Kvasir::Net::UdpSocket<NetStack>{BindFailure::portInUse}; }
        auto* socket = udpBind(port, which);
        if(socket == nullptr) {
            ++host.stats.udpSocketsExhausted;
            return Kvasir::Net::UdpSocket<NetStack>{BindFailure::noSocket};
        }
        return {*this, socket};
    }

    TcpStream<NetStack> accept(std::uint16_t port) { return {*this, tcp.accept(port)}; }

    // No `now` parameter - the handle layer reads the clock itself; see
    // UdpSocket::sendTo. `timeout` bounds the handshake: still SYN_SENT when
    // it passes and the connection is aborted with reason connect_timeout.
    // Zero leaves it to the retransmission budget (with the default traits the last SYN after 183 s, given up
    // after 243 s).
    TcpStream<NetStack> connectTcp(IpAddr                    ipAddr,
                                   std::uint16_t             port,
                                   PortClass                 which = PortClass::bulk,
                                   std::chrono::milliseconds timeout
                                   = std::chrono::milliseconds{0}) {
        return {*this, tcp.connect(ipAddr, port, Clock::now(), which, timeout)};
    }

private:
    // The handles give their slots back through these; nothing else does.
    friend class Kvasir::Net::UdpSocket<NetStack>;
    friend class TcpStream<NetStack>;

    void tcpRelease(TcpConn* connection) { tcp.release(connection); }

public:
    // ---------- frame dispatch ------------------------------------------------

    // Feed a received Ethernet frame into the protocol stack.
    [[NET_HOT]] void onFrame(std::span<std::byte> frame,
                             time_point           now) {
        ++host.stats.framesReceived;
        stampArrival(now);
        onFrameImpl(frame, now, nullptr);
    }

    // Zero-copy variant: the driver hands over ownership of the pool packet
    // holding the frame. UDP datagrams keep living in this packet all the way
    // to the application; everything else parses in place and the packet
    // returns to the pool when this call ends.
    [[NET_HOT]] void onFrame(Packet<Traits>&& packet,
                             time_point       now) {
        ++host.stats.framesReceived;
        stampArrival(now);
        onFrameImpl(packet.data(), now, &packet);
    }

    // Record that a frame arrived, for the silent-link watch (LinkSilence.hpp), and when, for the one protocol that
    // cares.
    void stampArrival(time_point now) {
        if constexpr(Silence::enabled) { silence_.noteReceived(); }
        host.rxTimestamp = hostTime<std::chrono::nanoseconds>(now);
    }

private:
    [[NET_HOT]] void onFrameImpl(std::span<std::byte> frame,
                                 time_point           now,
                                 Packet<Traits>*      owner) {
        if constexpr(decltype(tcp)::smallRing) { tcp.noteFrame(); }
        auto eth = parseEth(frame);
        if(!eth) {
            // Shorter than an Ethernet header. Nothing below can look at it,
            // so this is the only place it can be counted.
            ++host.stats.framesDroppedMalformed;
            return;
        }

        // Software MAC filter (chip filter is off so IPv6 multicast arrives):
        // drop unicast frames not addressed to us. Counted like the IP-level
        // ones, so every frame in frames_received is accounted for.
        if(!isGroupMac(eth->dst) && eth->dst.octets != host.mac.octets) {
            ++host.stats.framesDroppedNotForUs;
            return;
        }

        if(eth->ethertype == EtherType::arp) {
            arp.onArp(std::span<std::byte const>{eth->payload}, now);
            return;
        }
        bool const linkMulticast = isGroupMac(eth->dst);
        if(eth->ethertype == EtherType::ipv4) {
            auto pkt = ipv4.receive(eth->payload, now);
            if(!pkt) { return; }
            pkt->linkMulticast = linkMulticast;
            switch(static_cast<IpProto>(pkt->proto)) {
            case IpProto::icmp:
                NET_LOG_D("rx ICMPv4 from {} ({} B)", pkt->src, pkt->payload.size());
                icmpOnReceive(ipv4, tcp, *pkt, now, owner);
                break;
            case IpProto::udp:  udp.onRx(*pkt, now, owner); break;
            case IpProto::tcp:  tcp.onSegment(*pkt, now, owner); break;
            case IpProto::igmp: ipv4.onIgmp(pkt->payload, now); break;
            // No ICMP Protocol Unreachable (RFC 1122 section 3.2.2.1, a SHOULD): counted only.
            default: ++host.stats.ipUnknownProtocol; break;
            }
            return;
        }
        if(eth->ethertype == EtherType::ipv6) {
            auto pkt = ipv6.receive(eth->payload, linkMulticast, now);
            if(!pkt) { return; }
            pkt->linkMulticast = linkMulticast;
            switch(static_cast<IpProto>(pkt->proto)) {
            case IpProto::icmpv6:   // ICMPv6 incl. Neighbor Discovery
                icmpv6OnReceive(ipv6, ndp, slaac, advertiser, tcp, *pkt, now, owner);
                break;
            case IpProto::udp: udp.onRx(*pkt, now, owner); break;
            case IpProto::tcp: tcp.onSegment(*pkt, now, owner); break;
            // Only a reassembled datagram gets here (the layer refuses the rest), its next header taken
            // from the Fragment header - an extension header behind it is not walked.
            default: ++host.stats.ipUnknownProtocol; break;
            }
            return;
        }
        // Anything else - LLDP, a VLAN tag, an 802.3 length - has no layer here. Counted, so that every frame in
        // frames_received has an outcome.
        ++host.stats.framesDroppedEtherType;
    }

public:
    // ---------- link state ----------------------------------------------------

    // The link went down. Everything learned on it is now wrong: the
    // addresses, the neighbours, the routers, the connections. Each driver
    // used to do a subset of this by hand - the wired one cleared addresses
    // and restarted DHCP, the radio the same under a different name, the T1S
    // one nothing at all - and none of them touched TCP, ARP or ND, so a
    // connection kept retransmitting from 0.0.0.0 and a neighbour cache full
    // of the old segment's MACs met the new one (the recurring "state that
    // outlives its network" family). One function,
    // called by every driver on the transition - by the radio when it goes to
    // another network or role: one that finds the same network again keeps
    // all of it.
    //
    // Deliberately NOT cleared: UDP sockets and listeners (the application
    // owns those and rebinds nothing) - but the datagrams they hold go: a
    // service pumped only while the link is ready would answer them on the
    // next one, whenever that comes -, and the multicast group table (the
    // groups are still wanted; onLinkUp() says them again on the way back
    // up).
    void onLinkLost(time_point now) {
        ++linkGeneration_;
        tcp.abortAll(now);
        if constexpr(hasDhcp) {
            host.ip      = Ipv4Address{};
            host.gateway = Gateway{};
            host.subnet  = SubnetMask{};
        } else {
            // A static address was configured, not learned: it stays.
            host.ip      = Config::ipConfig.ownIp;
            host.gateway = Config::ipConfig.gateway;
            host.subnet  = Config::ipConfig.subnetMask;
        }
        host.clearV6Addresses();
        host.clearV6Dhcp();
        slaac.restart();   // also forgets the router and every on-link prefix
        // After the addresses: a parked frame from one that went is counted as such (NeighborCache::clear).
        arp.clear();
        arp.stopAnnouncing();
        ndp.clear();
        dhcpClient.restart();
        dhcpv6.restart();
        host.dropStagedFromGoneSource();
        auto const giveUp = [&](auto& sockets) {
            for(auto& socket : sockets) {
                host.stats.udpEvicted += static_cast<std::uint32_t>(socket.queued());
                socket.reset();
            }
        };
        giveUp(udpPool);
        giveUp(udpServicePool);
        silence_.reset();   // what was heard was heard on the old link
        restartDue_ = false;
    }

    // How many times the link has been lost since boot. A component that
    // holds state learned on a link - a lease, a DNS answer, an announcement,
    // a connection - remembers the generation it learned it on and starts
    // over when this has moved (see LinkEpoch). That replaces the list of
    // `x.reset()` calls the application used to keep in its main loop, where
    // every omission was silent: the component kept answering with the old
    // network's facts. The counter, not a flag, so that two losses between
    // two polls still read as a change.
    [[nodiscard]] std::uint32_t linkGeneration() const { return linkGeneration_; }

    // ---------- periodic timers -----------------------------------------------

    // Call every poll tick — drives TCP retransmission and window management.
    void serviceFast(time_point now) { tcp.service(now); }

    // Call every few ms — ARP/NDP/SLAAC/DHCP housekeeping. Hot and out of line: a function of its own with the hot
    // set (in RAM with HOT_FUNCS=ram) in every build of an image, not where the inliner puts it (Hot.hpp).
    [[NET_HOT,
      gnu::noinline]] void
    serviceSlow(time_point now) {
        host.questionWaits = false;
        arp.service(now);
        arp.sendOwed(now);
        ndp.service(now);
        ndp.sendOwed();
        if((advertisementsOwed_ | host.reportsOwed) != 0) { sayOwed(); }
        slaac.service(now);
        advertiser.service(now);
        dhcpClient.service(now);
        dhcpv6.service(now);

        // The safety net behind reannounceMulticast(): snooping state can
        // also vanish without anything the driver can see (the switch
        // rebooted, the AP shed state under pressure), and then only an
        // unsolicited re-report brings the groups back. Armed lazily, not
        // fired at boot: every join has already announced itself, so a
        // boot-time burst adds nothing - and it put stray reports in front
        // of tests inspecting the first emitted frame.
        if constexpr(Traits::multicastRereport.count() != 0) {
            if(!multicastRereportAt_.set()) {
                multicastRereportAt_ = now + Traits::multicastRereport;
            } else if(multicastRereportAt_.reached(now)) {
                multicastRereportAt_ = now + Traits::multicastRereport;
                reannounceMulticast();
            }
        }
        if constexpr(Silence::enabled) { lookForSilence(now); }
    }

    // ---------- the silent link (LinkSilence.hpp) ------------------------------

    // True once per silent-link verdict - frames out and nothing in for Traits::linkSilence, the neighbour heard from
    // last asked and silent too: the driver restarts its chip, through the path its own watchdogs take. Every
    // driver asks right after its serviceSlow(); counted here (link_silent_restarts), before the answer is read.
    [[nodiscard]] bool silentLinkRestart() { return std::exchange(restartDue_, false); }

    // A verdict stands and nothing has arrived since: what Node::poll's Tick::live reports (false).
    [[nodiscard]] bool linkSilenced() const { return silence_.silenced(); }

    // On by default. A driver switches it off where silence is the normal state: an access point no station
    // talks to.
    void watchSilence(bool on) { silence_.watch(on); }

private:
    using Silence = LinkSilence<Clock, Traits>;

    // Out of line (NET_COLD): it runs every few milliseconds, and inlined into a driver's poll it would take SRAM
    // where that poll runs from it (HOT_FUNCS ram).
    [[NET_COLD]] void lookForSilence(time_point now) {
        bool const sent    = host.sentSinceLook;
        host.sentSinceLook = false;
        switch(silence_.look(now, sent)) {
        case SilenceStep::none: break;
        case SilenceStep::probe:
            {
                // Both families: the neighbour may answer on either.
                bool const askedV4 = arp.probeLastHeard(now);
                bool const askedV6 = ndp.probeLastHeard(now);
                if(askedV4 || askedV6) {
                    ++host.stats.linkSilenceProbes;
                } else {
                    silence_.nobodyToAsk();
                }
                break;
            }
        case SilenceStep::restart:
            ++host.stats.linkSilentRestarts;
            NET_LOG_W("net: frames out and nothing in, {} probes unanswered - restarting the link",
                      Silence::probeCount);
            restartDue_ = true;
            break;
        }
    }

    // The addresses announcePresence() has yet to advertise, a bit each: the link-local one, those of the prefixes,
    // DHCPv6's.
    static constexpr std::uint32_t everyAddress = (1U << (2 + Traits::slaacAddresses)) - 1U;
    std::uint32_t                  advertisementsOwed_{0};

    // The groups behind one that is left move up in their table: whose reports are owed is no longer known, so all are.
    void placesMoved() {
        if(host.reportsOwed != 0) { host.reportsOwed = ~std::uint32_t{0}; }
    }

    // The advertisements owed, then the reports (HostContext::reportsOwed), in their order. Each that leaves is owed
    // no longer; the first without a place ends the pass, and is the first of the next: at one free place a pass,
    // starting over would never come to the last. The group of a link-local address still under test is reported here
    // before the probe (RFC 4862 section 5.4.2), or a switch that snoops keeps the objection from us.
    [[NET_COLD]] void sayOwed() {
        bool          room      = true;
        std::uint32_t mark      = 1;
        auto const    advertise = [&](Ipv6Address address, bool assigned) {
            if(room && (advertisementsOwed_ & mark) != 0) {
                room = !assigned || !host.hasV6()
                    || (host.placeToAsk(ndp.ndpFrameBytes(32))
                        && host.asked(ndp.advertise(address,
                                                    allNodesMulticast,
                                                    ipv6MulticastMac(allNodesMulticast),
                                                    false)));
                if(room) { advertisementsOwed_ &= ~mark; }
            }
            mark <<= 1;
        };
        advertise(host.v6LinkLocal, true);
        for(auto const& entry : host.v6Addresses) {
            advertise(entry.address, entry.inUse && !entry.tentative);
        }
        advertise(host.v6Dhcp, host.v6HasDhcp && !host.v6DhcpTentative);

        auto const due
          = [&](std::size_t place) { return room && (host.reportsOwed >> place & 1U) != 0; };
        if(host.hasIp()) {
            host.forEachV4ReportedGroup([&](Ipv4Address group, std::size_t place) {
                if(due(place)) { room = ipv4.sendIgmpReport(group); }
            });
        }
        host.forEachV6ListenedGroup([&](Ipv6Address group, std::size_t place) {
            if(due(place)) { room = ndp.sendMldReport(group); }
        });
        // Through all of them: what is still marked is no membership any more.
        if(room) { host.reportsOwed = 0; }
    }

    Silence        silence_{};
    bool           restartDue_{false};
    Instant<Clock> multicastRereportAt_{};   // armed by the first slow pass
    std::uint32_t  linkGeneration_{0};
};

// The component-side half of link_generation(): one of these per component,
// asked once per service() pass.
//
//   if(epoch_.changed(eth)) { start_over(); }
//
// The first call after construction answers false - a component has nothing
// to forget before it has learned anything - and every later call answers true
// exactly once per link loss, however many losses went by in between.
template<typename Eth>
class LinkEpoch {
public:
    [[nodiscard]] bool changed(Eth const& eth) {
        auto const current = eth.stack.linkGeneration();
        if(!primed_) {
            primed_ = true;
            seen_   = current;
            return false;
        }
        if(current == seen_) { return false; }
        seen_ = current;
        return true;
    }

private:
    std::uint32_t seen_{0};
    bool          primed_{false};
};

}   // namespace Kvasir::Net

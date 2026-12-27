// What a receive queue nobody empties costs the rest of the stack.
//
// A queued datagram holds the pool packet it arrived in (zero copy, Udp.hpp) until the application takes it, and
// a TCP segment of rxKeepPacketBytes or more is kept in its packet until the application reads it (HybridRxQueue).
// Those queues are sized for bursts and windows, not by the pool: Profile::Sensor has six sockets of sixteen
// datagrams against sixteen frame slots and one large one, so two sockets the application does not read hold
// every packet there is. The pool is also where every answer is built - an ARP reply, a TCP acknowledgement, a
// DHCP renewal - and with no packet none of them leaves: the device stops answering while its datagrams sit
// safely queued.
//
// The suite runs the shipped profiles' sizing (NetTraits.hpp, namespace Profile; nothing else in the host suite
// uses them) over a link that hands frames over the way the drivers do: read into a packet of the pool when
// there is one (FdLink::receive, W5500Raw, Ch390Raw), into a buffer of its own when the pool is dry. And it
// prints, for every profile, the worst case each holder of packets can take, and what the application leaves
// when it holds all it can - the demand table.
#include "HostEnvironment.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

using namespace Kvasir::Net;
using NetFuzz::FuzzClock;

namespace {

int failures = 0;

void check(bool               ok,
           std::string const& what) {
    std::printf("  %-78s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

// What an answer needs of the pool while the queues hold the rest: one frame slot for the driver to read the next
// frame into and one to build the answer in. The test's own number, the requirement - not read from the stack.
constexpr std::size_t answerSlots = 2;

MacAddress const  ourMac{"02:00:00:00:00:01"};
Ipv4Address const ourIp{"192.0.2.50"};
MacAddress const  peerMac{"02:00:00:00:00:02"};
Ipv4Address const peerIp{"192.0.2.60"};
MacAddress const  strangerMac{"02:00:00:00:00:03"};
Ipv4Address const strangerIp{"192.0.2.61"};
MacAddress const  serverMac{"02:00:00:00:00:aa"};
Ipv4Address const serverIp{"192.0.2.1"};
Ipv4Address const leasedIp{"192.0.2.77"};
Ipv4Address const everybody{"255.255.255.255"};

constexpr std::uint16_t configPort = 8080;
constexpr std::uint16_t firstHog   = 5000;

template<typename Profile>
struct StaticConfig {
    using Traits = ResolvedTraits<Profile>;

    static constexpr MacAddress mac = "02:00:00:00:00:01"_mac;

    static constexpr std::string_view hostname = "pool";

    static constexpr StaticIpConfig ipConfig{"192.0.2.50"_ip,
                                             "192.0.2.1"_gateway,
                                             "255.255.255.0"_subnet_mask};
};

template<typename Profile>
struct DhcpConfig {
    using Traits = ResolvedTraits<Profile>;

    static constexpr MacAddress mac = "02:00:00:00:00:01"_mac;

    static constexpr std::string_view hostname = "pool";

    static constexpr DhcpIpConfig ipConfig{};
};

// A link that hands a frame over the way a driver does (FdLink::receive): read straight into a packet of the pool
// when there is one, so that a datagram stays in it up to the application, and into a buffer of the link's own
// when the pool is dry - parsed in place, because the frame that frees packets may be the next one. With
// `ownBuffer` always into its own (W5500Raw::dispatch): a datagram the socket keeps is then copied. What the stack
// sends is judged by WireCheck and kept; every frame in has to have exactly one outcome (Counters.hpp outcomes()).
template<typename Config>
class Board {
public:
    using Stack  = NetStack<FuzzClock, Config>;
    using Traits = typename Stack::Traits;

    Board() {
        stack.host.packetSink  = PacketSink<Traits>::template bind<&Board::sink>(*this);
        stack.host.mac         = Config::mac;
        stack.host.v6LinkLocal = linkLocalFromMac(stack.host.mac);
        if constexpr(!Stack::hasDhcp) {
            stack.host.ip      = Config::ipConfig.ownIp;
            stack.host.gateway = Config::ipConfig.gateway;
            stack.host.subnet  = Config::ipConfig.subnetMask;
        }
        stack.dhcpv6.enabled = false;
    }

    Board(Board const&)            = delete;
    Board& operator=(Board const&) = delete;

    Stack                               stack{NetFuzz::testKey()};
    std::vector<std::vector<std::byte>> sent{};
    bool                                accounted{true};
    bool                                ownBuffer{false};
    // reads a frame into a whole slot, whatever its length
    bool wholeSlots{false};
    // A link that takes no frame for now (`stalled`): what is sent waits in its packet, as in a driver's staging
    // ring (TxStagingRing, txStagingFrames of them) - a full one refuses. drain() is the link sending them. The stack
    // knows of the ring where a test says so (HostContext::stagesInto).
    bool                  stalled{false};
    TxStagingRing<Traits> staged{};

    bool sink(Packet<Traits>&& frame) {
        if(stalled) { return staged.push(std::move(frame)); }
        record(frame);
        return true;
    }

    void drain() {
        while(!staged.empty()) {
            record(*staged.front());
            staged.pop();
        }
    }

    void record(Packet<Traits> const& frame) {
        auto const bytes = frame.data();
        NetFuzz::requireWellFormed(bytes, stack.host.mac);
        sent.emplace_back(bytes.begin(), bytes.end());
    }

    void receive(std::span<std::byte const> frame) {
        auto const before = stack.host.stats;
        auto       packet = ownBuffer  ? Packet<Traits>{}
                          : wholeSlots ? stack.pool.allocate(Traits::ipReassemblyBytes)
                                       : stack.pool.allocate(frame.size());
        if(packet && wholeSlots) { packet.shrink(frame.size()); }
        if(packet) {
            std::ranges::copy(frame, packet.data().begin());
            stack.onFrame(std::move(packet), FuzzClock::now());
        } else {
            scratch_.assign(frame.begin(), frame.end());
            stack.onFrame(std::span<std::byte>{scratch_}, FuzzClock::now());
        }
        auto const& after = stack.host.stats;
        if(after.framesReceived - before.framesReceived != 1
           || after.outcomeSum() - before.outcomeSum() != 1)
        {
            accounted = false;
        }
    }

    void tick(std::chrono::milliseconds by) {
        FuzzClock::advance(by);
        stack.serviceFast(FuzzClock::now());
        stack.serviceSlow(FuzzClock::now());
    }

    // The free slots a frame - and so an answer - can be built in: small and large, not tiny (PacketPool).
    [[nodiscard]] std::size_t frameSlotsFree() const {
        return stack.pool.availableFor(Traits::ethMtu);
    }

private:
    std::vector<std::byte> scratch_{};
};

// A counter by its name in the table (Counters.hpp fields()): 0 for one this stack does not have, so the suite
// compiles - and fails - against a stack from before the counter.
template<typename Stats>
[[nodiscard]] std::uint32_t counter(Stats const&     stats,
                                    std::string_view name) {
    std::uint32_t found = 0;
    forEachCounter(stats, [&](std::string_view field, std::uint32_t value) {
        if(field == name) { found = value; }
    });
    return found;
}

// ---- frames, spelled from the RFCs -------------------------------------------------------------------------------

// The Ethernet header as RFC 826 draws it - destination, sender, type - then the payload. The type is 0x0800 for
// IP (RFC 894) and 0x0806 for ARP (the EtherType registry, not an RFC).
std::vector<std::byte> ethernet(MacAddress                 to,
                                MacAddress                 from,
                                std::uint16_t              type,
                                std::span<std::byte const> payload) {
    std::vector<std::byte> frame(14 + payload.size());
    std::ranges::copy(to.octets, frame.begin());
    std::ranges::copy(from.octets, frame.begin() + 6);
    storeBigEndian<std::uint16_t>(frame, 12, type);
    std::ranges::copy(payload, frame.begin() + 14);
    return frame;
}

// RFC 791 section 3.1: version 4, a header of five words, TTL 64, the header checksum over its 20 octets.
std::vector<std::byte> ipv4(Ipv4Address                from,
                            Ipv4Address                to,
                            std::uint8_t               protocol,
                            std::span<std::byte const> payload) {
    std::vector<std::byte> packet(20 + payload.size());
    packet[0] = std::byte{0x45};
    storeBigEndian<std::uint16_t>(packet, 2, static_cast<std::uint16_t>(packet.size()));
    packet[8] = std::byte{64};
    packet[9] = static_cast<std::byte>(protocol);
    std::ranges::copy(from.octets, packet.begin() + 12);
    std::ranges::copy(to.octets, packet.begin() + 16);
    storeBigEndian<std::uint16_t>(packet,
                                  10,
                                  ipChecksum(std::span<std::byte const>{packet}.first(20)));
    std::ranges::copy(payload, packet.begin() + 20);
    return packet;
}

// RFC 768: ports, length, the checksum over the pseudo header.
std::vector<std::byte> udpFrame(MacAddress                 toMac,
                                MacAddress                 fromMac,
                                Ipv4Address                from,
                                Ipv4Address                to,
                                std::uint16_t              sourcePort,
                                std::uint16_t              destinationPort,
                                std::span<std::byte const> payload) {
    std::vector<std::byte> udp(8 + payload.size());
    storeBigEndian<std::uint16_t>(udp, 0, sourcePort);
    storeBigEndian<std::uint16_t>(udp, 2, destinationPort);
    storeBigEndian<std::uint16_t>(udp, 4, static_cast<std::uint16_t>(udp.size()));
    std::ranges::copy(payload, udp.begin() + 8);
    storeBigEndian<std::uint16_t>(udp, 6, l4Checksum(from, to, 17, udp));
    return ethernet(toMac, fromMac, 0x0800, ipv4(from, to, 17, udp));
}

// A datagram of `bytes` from the peer to one of our ports, at the address we have.
std::vector<std::byte> datagramTo(std::uint16_t port,
                                  Ipv4Address   to    = ourIp,
                                  std::size_t   bytes = 200) {
    std::vector<std::byte> const payload(bytes);
    return udpFrame(ourMac, peerMac, peerIp, to, 40000, port, payload);
}

// RFC 826: hardware type 1, protocol 0x0800, lengths 6 and 4, the operation, then sender and target addresses.
std::vector<std::byte> arp(std::uint16_t operation,
                           MacAddress    toMac,
                           MacAddress    senderMac,
                           Ipv4Address   sender,
                           MacAddress    targetMac,
                           Ipv4Address   target) {
    std::vector<std::byte> message(28);
    storeBigEndian<std::uint16_t>(message, 0, 1);
    storeBigEndian<std::uint16_t>(message, 2, 0x0800);
    message[4] = std::byte{6};
    message[5] = std::byte{4};
    storeBigEndian<std::uint16_t>(message, 6, operation);
    std::ranges::copy(senderMac.octets, message.begin() + 8);
    std::ranges::copy(sender.octets, message.begin() + 14);
    std::ranges::copy(targetMac.octets, message.begin() + 18);
    std::ranges::copy(target.octets, message.begin() + 24);
    return ethernet(toMac, senderMac, 0x0806, message);
}

// A request of the stranger's: where is our address?
std::vector<std::byte> whoHasUs() {
    return arp(1, broadcastMac, strangerMac, strangerIp, MacAddress{}, ourIp);
}

// An ARP reply that says where `ip` is, to `asker` (RFC 826: operation 2, the sender's protocol address at 14).
[[nodiscard]] bool isArpReply(std::vector<std::byte> const& frame,
                              Ipv4Address                   ip,
                              Ipv4Address                   asker) {
    auto const f = std::span<std::byte const>{frame};
    return f.size() >= 14 + 28 && loadBigEndian<std::uint16_t>(f, 12) == 0x0806
        && loadBigEndian<std::uint16_t>(f, 14 + 6) == 2
        && std::ranges::equal(f.subspan(14 + 14, 4), ip.octets)
        && std::ranges::equal(f.subspan(14 + 24, 4), asker.octets);
}

// The address an ARP request of ours asks for (operation 1, the target's protocol address at 24).
[[nodiscard]] std::optional<Ipv4Address> arpAsked(std::vector<std::byte> const& frame) {
    auto const f = std::span<std::byte const>{frame};
    if(f.size() < 14 + 28 || loadBigEndian<std::uint16_t>(f, 12) != 0x0806
       || loadBigEndian<std::uint16_t>(f, 14 + 6) != 1)
    {
        return std::nullopt;
    }
    Ipv4Address asked{};
    std::ranges::copy(f.subspan(14 + 24, 4), asked.octets.begin());
    return asked;
}

// RFC 9293 section 3.1: ports, sequence and acknowledgement numbers, a header of five words, flags, window and
// the checksum over the pseudo header. From the peer to us.
std::vector<std::byte> tcpFrame(std::uint16_t              sourcePort,
                                std::uint32_t              seq,
                                std::uint32_t              ack,
                                std::uint8_t               flags,
                                std::span<std::byte const> payload = {},
                                Ipv4Address                to      = ourIp) {
    std::vector<std::byte> segment(20 + payload.size());
    storeBigEndian<std::uint16_t>(segment, 0, sourcePort);
    storeBigEndian<std::uint16_t>(segment, 2, configPort);
    storeBigEndian<std::uint32_t>(segment, 4, seq);
    storeBigEndian<std::uint32_t>(segment, 8, ack);
    segment[12] = std::byte{5 << 4};
    segment[13] = static_cast<std::byte>(flags);
    storeBigEndian<std::uint16_t>(segment, 14, 65535);
    std::ranges::copy(payload, segment.begin() + 20);
    storeBigEndian<std::uint16_t>(segment, 16, l4Checksum(peerIp, to, 6, segment));
    return ethernet(ourMac, peerMac, 0x0800, ipv4(peerIp, to, 6, segment));
}

struct Segment {
    std::uint16_t destinationPort{};
    std::uint32_t seq{};
    std::uint32_t ack{};
    std::uint8_t  flags{};
};

// A TCP segment we sent over IPv4 (no IP options: the stack writes none).
[[nodiscard]] std::optional<Segment> tcpOf(std::vector<std::byte> const& frame) {
    auto const f = std::span<std::byte const>{frame};
    if(f.size() < 14 + 20 + 20 || loadBigEndian<std::uint16_t>(f, 12) != 0x0800
       || f[14 + 9] != std::byte{6})
    {
        return std::nullopt;
    }
    auto const t = f.subspan(14 + 20);
    return Segment{.destinationPort = loadBigEndian<std::uint16_t>(t, 2),
                   .seq             = loadBigEndian<std::uint32_t>(t, 4),
                   .ack             = loadBigEndian<std::uint32_t>(t, 8),
                   .flags           = std::to_integer<std::uint8_t>(t[13])};
}

// A connection from the peer's `sourcePort` to configPort, opened as a peer opens one (RFC 9293 section 3.5: SYN,
// SYN-ACK, ACK), our initial sequence number read off the SYN-ACK. Empty when no SYN-ACK came.
template<typename B>
std::optional<std::uint32_t> handshake(B&            board,
                                       std::uint16_t sourcePort,
                                       std::uint32_t peerIss,
                                       Ipv4Address   to = ourIp) {
    board.sent.clear();
    board.receive(tcpFrame(sourcePort, peerIss, 0, tcp_flag::syn, {}, to));
    std::optional<std::uint32_t> ourIss;
    for(auto const& frame : board.sent) {
        auto const segment = tcpOf(frame);
        if(segment && segment->destinationPort == sourcePort
           && segment->flags == (tcp_flag::syn | tcp_flag::ack))
        {
            ourIss = segment->seq;
        }
    }
    if(ourIss) {
        board.receive(tcpFrame(sourcePort, peerIss + 1, *ourIss + 1, tcp_flag::ack, {}, to));
    }
    return ourIss;
}

// ---- DHCP: the server's side, RFC 2131 ---------------------------------------------------------------------------

// What a DHCP message of ours to a server's port says: its transaction id (octets 4-7 of the BOOTP message, RFC
// 2131 section 2, as it was written) and its type (option 53, RFC 2132 section 9.6, behind the magic cookie).
struct DhcpAsked {
    std::array<std::byte, 4> xid{};
    std::uint8_t             type{};
};

[[nodiscard]] std::optional<DhcpAsked> dhcpOf(std::vector<std::byte> const& frame) {
    auto const f = std::span<std::byte const>{frame};
    if(f.size() < 14 + 20 + 8 + 240 || loadBigEndian<std::uint16_t>(f, 12) != 0x0800
       || f[14 + 9] != std::byte{17} || loadBigEndian<std::uint16_t>(f, 14 + 20 + 2) != 67)
    {
        return std::nullopt;
    }
    auto const boot = f.subspan(14 + 20 + 8);
    DhcpAsked  asked{};
    std::ranges::copy(boot.subspan(4, 4), asked.xid.begin());
    auto const options = boot.subspan(240);
    for(std::size_t i = 0; i + 2 < options.size();) {
        auto const code = std::to_integer<std::uint8_t>(options[i]);
        if(code == 255) { break; }
        if(code == 0) {
            ++i;
            continue;
        }
        if(code == 53) {
            asked.type = std::to_integer<std::uint8_t>(options[i + 2]);
            return asked;
        }
        i += 2U + std::to_integer<std::uint8_t>(options[i + 1]);
    }
    return std::nullopt;
}

// A server's OFFER (2) or ACK (5): BOOTREPLY for `xid` with the address offered, the magic cookie 99.130.83.99
// (RFC 2131 section 3), and the options a client needs - type, server identifier, mask, router, a lease of two
// minutes (RFC 2132 sections 9.6, 9.7, 3.3, 3.5, 9.2). From the server's port to the client's, to everybody.
std::vector<std::byte> dhcpReply(std::uint8_t         type,
                                 std::array<std::byte,
                                            4> const& xid) {
    std::vector<std::byte> boot(240);
    boot[0] = std::byte{2};
    boot[1] = std::byte{1};
    boot[2] = std::byte{6};
    std::ranges::copy(xid, boot.begin() + 4);
    std::ranges::copy(leasedIp.octets, boot.begin() + 16);
    std::ranges::copy(ourMac.octets, boot.begin() + 28);
    boot[236]      = std::byte{99};
    boot[237]      = std::byte{130};
    boot[238]      = std::byte{83};
    boot[239]      = std::byte{99};
    auto const put = [&](std::uint8_t code, std::span<std::byte const> value) {
        boot.push_back(static_cast<std::byte>(code));
        boot.push_back(static_cast<std::byte>(value.size()));
        boot.insert(boot.end(), value.begin(), value.end());
    };
    std::array<std::byte, 1> const kind{static_cast<std::byte>(type)};
    put(53, kind);
    put(54, serverIp.octets);
    put(1, Ipv4Address{"255.255.255.0"}.octets);
    put(3, serverIp.octets);
    std::array<std::byte, 4> lease{};
    storeBigEndian<std::uint32_t>(lease, 0, 120);
    put(51, lease);
    boot.push_back(std::byte{255});
    return udpFrame(broadcastMac, serverMac, serverIp, everybody, 67, 68, boot);
}

// The server and the router in one: an OFFER for a DISCOVER, an ACK for a REQUEST, and an ARP reply for a
// question about its address - to whatever the stack sent since the last look. Counts the requests it acked.
template<typename B>
struct Server {
    B&          board;
    std::size_t looked{0};
    std::size_t acked{0};
    // A port that gets a datagram right behind every ACK, in the same pass: 0 for none.
    std::uint16_t behindAck{0};

    void answer() {
        while(looked < board.sent.size()) {
            auto const frame = board.sent[looked++];
            if(auto const asked = dhcpOf(frame)) {
                if(asked->type == 1) { board.receive(dhcpReply(2, asked->xid)); }
                if(asked->type == 3) {
                    board.receive(dhcpReply(5, asked->xid));
                    if(behindAck != 0) {
                        board.receive(datagramTo(behindAck, board.stack.host.ip));
                    }
                    ++acked;
                }
            } else if(arpAsked(frame) == serverIp) {
                board.receive(arp(2, ourMac, serverMac, serverIp, ourMac, board.stack.host.ip));
            }
        }
    }
};

// ---- the application ---------------------------------------------------------------------------------------------

// `sockets` ports the application opens and never reads, each sent `each` datagrams of `bytes`.
template<typename B>
auto openAndFill(B&            board,
                 std::size_t   sockets,
                 std::size_t   each,
                 std::uint16_t first = firstHog,
                 PortClass     which = PortClass::bulk,
                 std::size_t   bytes = 200) {
    std::vector<UdpSocket<typename B::Stack>> held;
    for(std::size_t i = 0; i < sockets; ++i) {
        auto const port = static_cast<std::uint16_t>(first + i);
        held.push_back(board.stack.openUdp(port, which));
        for(std::size_t n = 0; n < each; ++n) {
            board.receive(datagramTo(port, board.stack.host.ip, bytes));
        }
    }
    return held;
}

// ---- a ping larger than a frame ----------------------------------------------------------------------------------

// An echo request (RFC 792: type 8, code 0, the checksum over the message) of `bytes` octets of data, in the
// fragments a link of 1500 octets makes of it: 1480 octets each, their offset in units of eight, more-fragments on
// all but the last (RFC 791 section 3.2).
std::vector<std::vector<std::byte>> pingInFragments(std::uint16_t number,
                                                    std::size_t   bytes) {
    std::vector<std::byte> message(8 + bytes);
    message[0] = std::byte{8};
    storeBigEndian<std::uint16_t>(message, 6, number);
    storeBigEndian<std::uint16_t>(message, 2, ipChecksum(message));
    std::vector<std::vector<std::byte>> frames;
    constexpr std::size_t               each = 1480;
    for(std::size_t at = 0; at < message.size(); at += each) {
        auto const part = std::span<std::byte const>{message}.subspan(at).first(
          std::min(each, message.size() - at));
        auto packet = ipv4(peerIp, ourIp, 1, part);
        storeBigEndian<std::uint16_t>(packet, 4, number);
        storeBigEndian<std::uint16_t>(
          packet,
          6,
          static_cast<std::uint16_t>(at / 8 | (at + each < message.size() ? 0x2000U : 0U)));
        storeBigEndian<std::uint16_t>(packet, 10, 0);
        storeBigEndian<std::uint16_t>(packet,
                                      10,
                                      ipChecksum(std::span<std::byte const>{packet}.first(20)));
        frames.push_back(ethernet(ourMac, peerMac, 0x0800, packet));
    }
    return frames;
}

// The octets of ICMP the board sent since `sent` was cleared, over its fragments: a whole reply is the request's.
template<typename B>
std::size_t echoed(B const& board) {
    std::size_t octets = 0;
    for(auto const& frame : board.sent) {
        auto const f = std::span<std::byte const>{frame};
        if(f.size() > 34 && loadBigEndian<std::uint16_t>(f, 12) == 0x0800
           && f[14 + 9] == std::byte{1})
        {
            octets += loadBigEndian<std::uint16_t>(f, 14 + 2) - 20U;
        }
    }
    return octets;
}

struct TwoLargeSlots : BaseNetTraits {
    static constexpr PacketSizing packets{.count = 36, .largeSlots = 2};
};

// A driver that learns a frame's length only while it reads it asks for a whole slot (Cyw43Raw): what is kept of
// such a frame is kept in a large one. The application answers a request it has read a part of, and closes: nobody
// can read the rest any more, and until TIME-WAIT is over (tcpTimeWait) it held the large slots all the same - the
// reply to a ping larger than a frame found none. The same for a peer that never closes (FIN-WAIT-2, tcpFinWait2),
// and for what a peer sends after our FIN: nobody reads that either.
enum class PeerThen { closes, staysSilent, sendsOn };

void testWhatAClosedConnectionHasNotReadHoldsNoPacket(bool     readAll,
                                                      PeerThen peerThen = PeerThen::closes) {
    std::printf(
      "whole slots for every frame: three segments, %s, closed, the peer %s; a ping of 2000 octets "
      "each second\n",
      readAll ? "all read" : "a part read",
      peerThen == PeerThen::closes        ? "closes too"
      : peerThen == PeerThen::staysSilent ? "stays silent"
                                          : "sends on");
    FuzzClock::reset();
    using B           = Board<StaticConfig<TwoLargeSlots>>;
    auto  board       = std::make_unique<B>();
    auto& stack       = board->stack;
    board->wholeSlots = true;
    stack.arp.insert(peerIp, peerMac, FuzzClock::now());
    (void)stack.tcpListen(configPort);
    auto const ping = [&](std::uint16_t number) {
        board->sent.clear();
        for(auto const& frame : pingInFragments(number, 2000)) { board->receive(frame); }
        return echoed(*board) == 2008;
    };
    check(ping(1), "before: answered");
    auto const                   ourIss = handshake(*board, 41000, 7000);
    std::vector<std::byte> const part(1200);
    if(!ourIss) {
        check(false, "a connection");
        return;
    }
    for(std::uint32_t i = 0; i < 3; ++i) {
        board->receive(tcpFrame(41000, 7001 + i * 1200, *ourIss + 1, tcp_flag::ack, part));
    }
    std::uint32_t finAt = 0;
    {
        auto stream = stack.accept(configPort);
        check(static_cast<bool>(stream) && counter(stack.host.stats, "tcp_rx_segments_kept") > 0,
              "segments kept in their packets");
        for(int i = 0; i < (readAll ? 3 : 1); ++i) { (void)stream.receiveView(); }
        board->sent.clear();
        stream.close();
        board->tick(std::chrono::milliseconds{5});
    }
    for(auto const& frame : board->sent) {
        auto const s = tcpOf(frame);
        if(s && (s->flags & tcp_flag::fin) != 0) { finAt = s->seq; }
    }
    check(finAt != 0, "our FIN is out");
    if(peerThen == PeerThen::closes) {
        board->receive(tcpFrame(41000, 7001 + 3600, finAt + 1, tcp_flag::ack | tcp_flag::fin));
    } else {
        board->receive(tcpFrame(41000, 7001 + 3600, finAt + 1, tcp_flag::ack));
    }
    if(peerThen == PeerThen::sendsOn) {
        for(std::uint32_t i = 3; i < 6; ++i) {
            board->receive(tcpFrame(41000, 7001 + i * 1200, finAt + 1, tcp_flag::ack, part));
        }
    }
    std::string line;
    int         refused = 0;
    for(std::uint16_t second = 0; second < 14; ++second) {
        bool const ok = ping(static_cast<std::uint16_t>(10 + second));
        line += ok ? '+' : '-';
        refused += ok ? 0 : 1;
        for(int i = 0; i < 10; ++i) { board->tick(std::chrono::milliseconds{100}); }
    }
    std::printf("    %s   kept %u, packet_pool_exhausted %u, large slots free %zu\n",
                line.c_str(),
                counter(stack.host.stats, "tcp_rx_segments_kept"),
                counter(stack.host.stats, "packet_pool_exhausted"),
                stack.pool.availableLarge());
    check(refused == 0, "every ping since the close is answered");
}

// ---------------------------------------------------------------------------------------------------------------

// Profile::Sensor, a static address: a configuration connection, then two telemetry ports nobody reads.
void testSocketsNobodyReadsLeaveTheAnswersTheirSlots() {
    std::printf("Profile::Sensor: two UDP sockets the application does not read\n");
    FuzzClock::reset();
    using B     = Board<StaticConfig<Profile::Sensor>>;
    auto  board = std::make_unique<B>();
    auto& stack = board->stack;
    stack.arp.insert(peerIp, peerMac, FuzzClock::now());
    (void)stack.tcpListen(configPort);
    auto const ourIss = handshake(*board, 41000, 7000);
    auto       config = stack.accept(configPort);
    check(ourIss.has_value() && static_cast<bool>(config),
          "the configuration connection is established");
    if(!ourIss) { return; }

    // Sixteen frame slots and one large; two sockets of sixteen. Twenty datagrams each.
    constexpr std::size_t depth  = B::Traits::udpRxDatagrams;
    constexpr std::size_t slots  = B::Traits::packetPoolSize + B::Traits::packetLargeSlots;
    auto                  unread = openAndFill(*board, 2, depth + 4);
    std::printf("    %zu of %zu frame slots free after %zu datagrams\n",
                board->frameSlotsFree(),
                slots,
                2 * (depth + 4));
    check(board->frameSlotsFree() >= answerSlots,
          "datagrams nobody reads leave the pool the two slots an answer needs");
    // What the rule gives, step by step: the first socket keeps 15 of its 20 (17 slots less the 2) and the rest
    // go; each of the second's evicts the first's oldest while the first holds more, until 7 against 8 - then
    // the second's go too. Exact, so that each count stands for its own site.
    check(counter(stack.host.stats, "udp_evicted") == 8,
          "eight queued datagrams gave way to the other socket's (udp_evicted)");
    check(counter(stack.host.stats, "udp_dropped_pool_reserve") == 5 + 12,
          "and seventeen arrivals were dropped at the reserve (udp_dropped_pool_reserve)");

    board->sent.clear();
    board->receive(whoHasUs());
    check(std::ranges::any_of(board->sent,
                              [](auto const& f) { return isArpReply(f, ourIp, strangerIp); }),
          "an ARP request for our address is still answered");

    board->sent.clear();
    std::array<std::byte, 100> const settings{};
    board->receive(tcpFrame(41000, 7001, *ourIss + 1, tcp_flag::ack | tcp_flag::psh, settings));
    for(int i = 0; i < 10; ++i) { board->tick(std::chrono::milliseconds{10}); }
    check(std::ranges::any_of(board->sent,
                              [](auto const& f) {
                                  auto const s = tcpOf(f);
                                  return s && s->destinationPort == 41000
                                      && (s->flags & tcp_flag::ack) != 0 && s->ack == 7001 + 100;
                              }),
          "the configuration connection's data is still acknowledged");

    // A socket that IS read gets its datagrams, whatever the unread ones hold. Two, read only after both came:
    // for the first the second unread socket gives way (8 against 7), for the next the first - 7 against 7, the
    // first in the table holding the most.
    auto read = stack.openUdp(6000);
    board->receive(datagramTo(6000));
    board->receive(datagramTo(6000));
    bool const both = read.receive().has_value() && read.receive().has_value();
    check(both, "datagrams for a socket that is read still arrive");

    // And when the application does read them at last, what each socket kept: the pool shared, 6 and 7.
    std::array<std::size_t, 2> kept{};
    for(std::size_t i = 0; i < unread.size(); ++i) {
        while(unread[i].receive()) { ++kept[i]; }
    }
    std::printf("    the unread sockets kept %zu and %zu\n", kept[0], kept[1]);
    check(kept[0] == 6 && kept[1] == 7,
          "the sockets nobody read share the pool, the one holding the most giving way");
    check(counter(stack.host.stats, "udp_evicted") == 10,
          "two more evictions made room for the read socket's");
    check(board->accounted, "every frame had one outcome");
}

// Profile::Sensor with what no shipped profile has: eight tiny slots, and two service sockets of two datagrams.
struct SensorVariant : Profile::Sensor {
    static constexpr PacketSizing packets{.count = 16, .tinySlots = 8, .largeSlots = 1};
    static constexpr UdpSizing    udp{.sockets          = 6,
                                      .rxDatagrams      = 16,
                                      .serviceSockets   = 2,
                                      .serviceDatagrams = 2};
};

// A link that reads every frame into a buffer of its own: what a socket queues is copied into a packet of its
// own - out of a tiny slot when it fits one, which leaves the frame slots alone.
void testCopiedDatagramsLeaveTheAnswersTheirSlots() {
    std::printf(
      "Profile::Sensor, eight tiny slots more: datagrams copied out of the link's buffer\n");
    FuzzClock::reset();
    using B           = Board<StaticConfig<SensorVariant>>;
    auto board        = std::make_unique<B>();
    board->ownBuffer  = true;
    auto const& stats = board->stack.host.stats;

    // 300 bytes are more than a tiny slot holds (tinyBytes, 256): a frame slot each. Of the 17, 15 copies leave
    // the two, the other five are dropped.
    constexpr std::size_t big  = 300;
    auto const            bulk = openAndFill(*board, 1, 20, firstHog, PortClass::bulk, big);
    check(board->frameSlotsFree() == answerSlots && counter(stats, "udp_dropped_pool_reserve") == 5,
          "copies of 300 bytes stop at the two frame slots: 15 queued, five dropped");

    // 100 bytes fit a tiny slot: all eight are queued at the reserve, nothing given way, the frame slots as they
    // were.
    auto const small = openAndFill(*board, 1, 8, firstHog + 1, PortClass::bulk, 100);
    check(board->stack.pool.availableTiny() == 0 && board->frameSlotsFree() == answerSlots
            && counter(stats, "udp_evicted") == 0
            && counter(stats, "udp_dropped_pool_reserve") == 5,
          "copies that fit a tiny slot are queued, the frame slots untouched");

    // A service socket's two: each takes the 200-byte socket's oldest (it holds the most, in frame slots). Its
    // third finds the queue full - dropped there, and nobody else's given up for it.
    auto const service = openAndFill(*board, 1, 3, 6000, PortClass::service, big);
    check(counter(stats, "udp_evicted") == 2 && stats.udpDroppedNoRoom == 1
            && board->frameSlotsFree() == answerSlots,
          "a full queue takes nobody's datagram: two evicted for the service socket, its third "
          "dropped full");
    check(board->accounted, "every frame had one outcome");
}

// The same profile with DHCP: the lease is renewed while the unread sockets go on receiving.
void testTheLeaseIsRenewedWhileSocketsGoUnread() {
    std::printf("Profile::Sensor over DHCP: the lease, while two sockets go unread\n");
    FuzzClock::reset();
    using B         = Board<DhcpConfig<Profile::Sensor>>;
    auto      board = std::make_unique<B>();
    auto&     stack = board->stack;
    Server<B> server{*board};
    for(int i = 0; i < 40 && !stack.dhcpClient.ready(); ++i) {
        board->tick(std::chrono::milliseconds{100});
        server.answer();
    }
    check(stack.dhcpClient.ready() && stack.host.ip == leasedIp, "bound to the offered address");
    if(stack.host.ip != leasedIp) { return; }
    server.acked = 0;

    // Two minutes of lease: renewed at one (T1, RFC 2131 section 4.4.5). The datagrams keep coming, one a second.
    auto const unread = openAndFill(*board, 2, B::Traits::udpRxDatagrams + 4);
    for(int second = 0; second < 130; ++second) {
        board->receive(datagramTo(firstHog, leasedIp));
        board->receive(datagramTo(firstHog + 1, leasedIp));
        for(int i = 0; i < 10; ++i) {
            board->tick(std::chrono::milliseconds{100});
            server.answer();
        }
    }
    std::printf("    %zu renewals acknowledged, %zu of the pool's frame slots free\n",
                server.acked,
                board->frameSlotsFree());
    check(server.acked >= 2, "a renewal left at T1 both times and its ACK was taken");
    check(stack.dhcpClient.ready() && stack.host.ip == leasedIp,
          "and after 130 s of a 120 s lease the address is still ours");
    check(board->accounted, "every frame had one outcome");
}

// What the application can hold: every connection it does not read sent what its queue keeps in packets, then
// every socket filled. Connections first: with the datagrams in, the old stack had no packet for a SYN-ACK.
template<typename B>
auto holdAll(B&   board,
             bool datagrams) {
    using T     = typename B::Traits;
    auto& stack = board.stack;
    stack.arp.insert(peerIp, peerMac, FuzzClock::now());
    (void)stack.tcpListen(configPort);
    std::vector<std::byte> const chunk(T::tcpRxKeepPacketBytes == 0 ? 600
                                                                    : T::tcpRxKeepPacketBytes);
    for(std::size_t c = 0; c < T::tcpConnections; ++c) {
        auto const          sourcePort = static_cast<std::uint16_t>(42000 + c);
        std::uint32_t const peerIss    = 100000U * static_cast<std::uint32_t>(c + 1);
        auto const          ourIss     = handshake(board, sourcePort, peerIss, stack.host.ip);
        if(!ourIss) { continue; }
        for(std::size_t s = 0; s + 1 < T::tcpRxChunks; ++s) {
            auto const seq = peerIss + 1 + static_cast<std::uint32_t>(s * chunk.size());
            board.receive(
              tcpFrame(sourcePort, seq, *ourIss + 1, tcp_flag::ack, chunk, stack.host.ip));
        }
    }
    std::vector<UdpSocket<typename B::Stack>> sockets;
    if(datagrams) {
        sockets      = openAndFill(board, T::udpSockets, T::udpRxDatagrams + 2);
        auto service = openAndFill(board,
                                   T::udpServiceSockets,
                                   T::udpServiceDatagrams + 2,
                                   6000,
                                   PortClass::service);
        for(auto& socket : service) { sockets.push_back(std::move(socket)); }
    }
    // The caller holds them while it measures: a socket let go gives its datagrams back.
    return sockets;
}

// Profile::Server over DHCP: twenty connections the application does not read hold what their queues keep - and
// the lease is renewed all the same, with a datagram for a socket that is read right behind every ACK. A kept
// segment gives way to no datagram (makeRoom evicts datagrams only), so the frame slots above the answers' two are
// the datagrams' only if TCP stops keeping there: kept down to the two, the ACK was dropped at the reserve; down
// to three, given up for the datagram behind it. TCP keeps what out-of-order parking keeps (oooPoolReserve, 6).
void testTheLeaseIsRenewedWhileConnectionsGoUnread() {
    std::printf("Profile::Server over DHCP: the lease, while twenty connections go unread\n");
    FuzzClock::reset();
    using B         = Board<DhcpConfig<Profile::Server>>;
    auto      board = std::make_unique<B>();
    auto&     stack = board->stack;
    Server<B> server{*board};
    for(int i = 0; i < 40 && !stack.dhcpClient.ready(); ++i) {
        board->tick(std::chrono::milliseconds{100});
        server.answer();
    }
    check(stack.dhcpClient.ready() && stack.host.ip == leasedIp, "bound to the offered address");
    if(stack.host.ip != leasedIp) { return; }
    auto       read = stack.openUdp(6000);
    auto const held = holdAll(*board, false);
    // Accepted and held, never read. Left in the backlog they went with their packets when keepalive gave up on
    // the silent peer (tcpKeepaliveIdle and its probes, 50 s) - before the renewal at T1.
    std::vector<decltype(stack.accept(configPort))> streams;
    while(auto stream = stack.accept(configPort)) { streams.push_back(std::move(stream)); }
    std::printf(
      "    %zu connections accepted, %zu frame slots free, %u segments kept in their packets\n",
      streams.size(),
      board->frameSlotsFree(),
      counter(stack.host.stats, "tcp_rx_segments_kept"));
    // 34 slots, kept while 6 stay free: 28.
    check(streams.size() == B::Traits::tcpConnections
            && counter(stack.host.stats, "tcp_rx_segments_kept") == 28,
          "every connection accepted, its segments kept while six frame slots stay free");
    server.looked    = board->sent.size();
    server.acked     = 0;
    server.behindAck = 6000;
    std::size_t taken{0};
    for(int second = 0; second < 130; ++second) {
        for(int i = 0; i < 10; ++i) {
            board->tick(std::chrono::milliseconds{100});
            while(read.receive()) { ++taken; }
            server.answer();
        }
    }
    while(read.receive()) { ++taken; }
    std::printf(
      "    %zu renewals acknowledged, %zu datagrams behind them read, %zu frame slots free\n",
      server.acked,
      taken,
      board->frameSlotsFree());
    check(server.acked >= 2 && counter(stack.host.stats, "udp_dropped_pool_reserve") == 0
            && counter(stack.host.stats, "udp_evicted") == 0 && taken == server.acked,
          "a renewal left at T1 both times, its ACK and the datagram behind it taken");
    check(stack.dhcpClient.ready() && stack.host.ip == leasedIp,
          "and after 130 s of a 120 s lease the address is still ours");
    check(board->accounted, "every frame had one outcome");
}

// An arena too small for its connections: eight of them hold every block, and the others are open without one.
struct FewBlocks : BaseNetTraits {
    static constexpr TcpSizing     tcp{.connections                = 20,
                                       .listeners                  = 2,
                                       .backlog                    = 16,
                                       .rxBytes                    = 8192,
                                       .txBytes                    = 8192,
                                       .oooBlocks                  = 4,
                                       .arenaBlocks                = 20,
                                       .arenaBlockBytes            = 2048,
                                       .arenaReservedBlocksPerConn = 1,
                                       .arenaReservingConnections  = 8,
                                       .arenaFloorBlocks           = 4};
    static constexpr PacketSizing  packets{.count = 12, .largeSlots = 2};
    static constexpr ServiceSizing services{.txStagingFrames = 4};
};

// The same lease beside eleven connections whose first request found no block and stays in the frame it came in
// (HybridRxQueue::canKeepFirst), the application reading none of them: they leave the frames out-of-order parking
// leaves, and the address, a neighbour's question and an established connection have what they need.
void testTheLeaseIsRenewedWhileFirstRequestsWait() {
    std::printf("over DHCP: the lease, while first requests wait in their frames\n");
    FuzzClock::reset();
    using B         = Board<DhcpConfig<FewBlocks>>;
    auto      board = std::make_unique<B>();
    auto&     stack = board->stack;
    Server<B> server{*board};
    for(int i = 0; i < 40 && !stack.dhcpClient.ready(); ++i) {
        board->tick(std::chrono::milliseconds{100});
        server.answer();
    }
    check(stack.dhcpClient.ready() && stack.host.ip == leasedIp, "bound to the offered address");
    if(stack.host.ip != leasedIp) { return; }
    auto read = stack.openUdp(6000);
    stack.arp.insert(peerIp, peerMac, FuzzClock::now());
    (void)stack.tcpListen(configPort);

    struct Peer {
        std::uint16_t port;
        std::uint32_t seq;
        std::uint32_t ack;
    };

    // The SYNs answered first, while there are blocks.
    std::vector<Peer> peers;
    for(std::uint16_t c = 0; c < 20; ++c) {
        auto const port = static_cast<std::uint16_t>(42000 + c);
        board->sent.clear();
        board->receive(tcpFrame(port, 1000, 0, tcp_flag::syn, {}, leasedIp));
        for(auto const& frame : board->sent) {
            auto const segment = tcpOf(frame);
            if(segment && segment->destinationPort == port) {
                peers.push_back({port, 1001, segment->seq + 1});
            }
        }
        // The first nine complete at once and are the ones that hold the blocks; the last a connection that goes on.
        if(c < 9 && peers.size() == c + 1U) {
            board->receive(tcpFrame(port, 1001, peers.back().ack, tcp_flag::ack, {}, leasedIp));
        }
    }
    check(peers.size() == 20, "twenty SYNs answered");
    if(peers.size() != 20) { return; }
    std::vector<decltype(stack.accept(configPort))> streams;
    auto const                                      accept = [&] {
        while(auto stream = stack.accept(configPort)) { streams.push_back(std::move(stream)); }
    };
    accept();
    std::vector<std::byte> const octets(400);
    for(std::size_t c = 0; c < 9; ++c) {
        for(int n = 0; n < 5; ++n) {
            board->receive(
              tcpFrame(peers[c].port, peers[c].seq, peers[c].ack, tcp_flag::ack, octets, leasedIp));
            peers[c].seq += 400;
        }
        while(streams[c].send(octets) != 0) {}
    }
    auto const full = board->frameSlotsFree();
    for(std::size_t c = 9; c < 20; ++c) {
        board->receive(tcpFrame(peers[c].port, 1001, peers[c].ack, tcp_flag::ack, {}, leasedIp));
        board->receive(
          tcpFrame(peers[c].port, 1001, peers[c].ack, tcp_flag::ack, octets, leasedIp));
    }
    accept();
    std::printf("    %zu connections accepted, %zu frame slots free, %zu before their requests\n",
                streams.size(),
                board->frameSlotsFree(),
                full);
    check(streams.size() == 20 && full == 14 && board->frameSlotsFree() == 6,
          "every connection open, eight first requests held, six frame slots free");

    board->sent.clear();
    board->receive(arp(1, broadcastMac, strangerMac, strangerIp, MacAddress{}, leasedIp));
    check(std::ranges::any_of(board->sent,
                              [](auto const& f) { return isArpReply(f, leasedIp, strangerIp); }),
          "an ARP request for our address is answered");

    // The first of them is read again: it goes on beside the others.
    std::array<std::byte, 2048> into{};
    std::size_t                 moved = 0;
    while(!streams[0].receive(into).empty()) {}
    for(int n = 0; n < 50; ++n) {
        board->receive(
          tcpFrame(peers[0].port, peers[0].seq, peers[0].ack, tcp_flag::ack, octets, leasedIp));
        peers[0].seq += 400;
        for(auto got = streams[0].receive(into); !got.empty(); got = streams[0].receive(into)) {
            moved += got.size();
        }
        board->tick(std::chrono::milliseconds{10});
        server.answer();
    }
    check(moved == std::size_t{50} * 400U,
          "an established connection takes fifty segments, none lost");

    server.looked    = board->sent.size();
    server.acked     = 0;
    server.behindAck = 6000;
    std::size_t taken{0};
    for(int tenth = 0; tenth < 1300; ++tenth) {
        board->tick(std::chrono::milliseconds{100});
        while(read.receive()) { ++taken; }
        server.answer();
    }
    while(read.receive()) { ++taken; }
    check(server.acked >= 2 && counter(stack.host.stats, "udp_dropped_pool_reserve") == 0
            && counter(stack.host.stats, "udp_evicted") == 0 && taken == server.acked,
          "a renewal left at T1 both times, its ACK and the datagram behind it taken");
    check(stack.dhcpClient.ready() && stack.host.ip == leasedIp,
          "and after 130 s of a 120 s lease the address is still ours");
    check(board->accounted, "every frame had one outcome");
    streams.clear();
    board->tick(std::chrono::milliseconds{100});
    check(board->frameSlotsFree() == 14, "the connections let go, every frame is back");
}

// Profile::Server, no UDP at all: twenty connections the application does not read, each sent three segments of
// rxKeepPacketBytes - what its receive queue keeps in their packets (rxChunks - 1, HybridRxQueue).
void testConnectionsNobodyReadsLeaveTheAnswersTheirSlots() {
    std::printf("Profile::Server: TCP connections the application does not read\n");
    FuzzClock::reset();
    using B                     = Board<StaticConfig<Profile::Server>>;
    auto                  board = std::make_unique<B>();
    auto&                 stack = board->stack;
    auto const            held  = holdAll(*board, false);
    constexpr std::size_t slots = B::Traits::packetPoolSize + B::Traits::packetLargeSlots;
    std::printf("    %zu of %zu frame slots free, %u segments kept in their packets\n",
                board->frameSlotsFree(),
                slots,
                counter(stack.host.stats, "tcp_rx_segments_kept"));
    check(board->frameSlotsFree() >= answerSlots,
          "segments nobody reads leave the pool the two slots an answer needs");
    // 34 slots: a segment is kept while that leaves the six out-of-order parking leaves - the answers' two and
    // four for datagrams - so 28 of the 60 are; the other 32 copied into the ring, the queue's own fallback,
    // nothing lost.
    check(board->frameSlotsFree() == 6,
          "and four slots above them, for datagrams: kept segments give way to nobody");
    check(
      counter(stack.host.stats, "tcp_rx_segments_kept") == 28
        && counter(stack.host.stats, "tcp_rx_copied_pool_reserve") == 60 - 28,
      "28 segments kept, the 32 behind them copied at the reserve (tcp_rx_copied_pool_reserve)");
    board->sent.clear();
    board->receive(whoHasUs());
    check(std::ranges::any_of(board->sent,
                              [](auto const& f) { return isArpReply(f, ourIp, strangerIp); }),
          "an ARP request for our address is still answered");
    check(board->accounted, "every frame had one outcome");
}

// Profile::Sensor, two sockets nobody reads, and telemetry for a neighbour that has gone from the link: every
// datagram for it waits in a packet of the pool for an address nobody gives (NeighborCache, arpPending of them,
// until its retries give up) - a holder of packets beside the queues, there for seconds and back at once while the
// application goes on sending. Ten seconds of a reading every 100 ms, and in each step a stranger's question for
// our address and a segment on the configuration connection: each must be answered.
void testFramesForANeighbourThatIsGoneLeaveTheAnswersTheirSlots() {
    std::printf(
      "Profile::Sensor: two unread sockets, and datagrams for a neighbour that is gone\n");
    FuzzClock::reset();
    using B     = Board<StaticConfig<Profile::Sensor>>;
    auto  board = std::make_unique<B>();
    auto& stack = board->stack;
    stack.arp.insert(peerIp, peerMac, FuzzClock::now());
    (void)stack.tcpListen(configPort);
    auto const ourIss = handshake(*board, 41000, 7000);
    auto       config = stack.accept(configPort);
    check(ourIss.has_value() && static_cast<bool>(config),
          "the configuration connection is established");
    if(!ourIss) { return; }
    auto const unread = openAndFill(*board, 2, B::Traits::udpRxDatagrams + 4);
    check(board->frameSlotsFree() == answerSlots,
          "precondition: the unread sockets hold the pool down to the answers' two slots");

    Ipv4Address const               gone{"192.0.2.99"};
    auto                            telemetry = stack.openUdp(7000);
    std::array<std::byte, 64> const reading{};
    std::array<std::byte, 10> const settings{};
    std::uint32_t                   peerSeq = 7001;
    std::size_t                     steps{0};
    std::size_t                     arpAnswered{0};
    std::size_t                     dataAcked{0};
    std::size_t                     fewestFree{board->frameSlotsFree()};
    for(int step = 0; step < 100; ++step) {
        (void)telemetry.sendTo(UdpEndpoint{IpAddr{gone}, 9000},
                               std::span<std::byte const>{reading});
        fewestFree = std::min(fewestFree, board->frameSlotsFree());
        board->sent.clear();
        board->receive(whoHasUs());
        board->receive(
          tcpFrame(41000, peerSeq, *ourIss + 1, tcp_flag::ack | tcp_flag::psh, settings));
        peerSeq += settings.size();
        board->tick(std::chrono::milliseconds{100});
        std::array<std::byte, 64> drained{};
        while(!config.receive(std::span<std::byte>{drained}).empty()) {}
        ++steps;
        if(std::ranges::any_of(board->sent,
                               [](auto const& f) { return isArpReply(f, ourIp, strangerIp); }))
        {
            ++arpAnswered;
        }
        std::uint32_t const expected = peerSeq;
        if(std::ranges::any_of(board->sent,
                               [&](auto const& f) {
                                   auto const segment = tcpOf(f);
                                   return segment && segment->destinationPort == 41000
                                       && segment->ack == expected;
                               }))
        {
            ++dataAcked;
        }
        // The configuration peer is there and answers what is asked of it: a neighbour in use that nothing confirms
        // is probed (RFC 4861 section 7.3.3), and one that does not answer is given up.
        if(std::ranges::any_of(board->sent, [](auto const& f) { return arpAsked(f) == peerIp; })) {
            board->receive(arp(2, ourMac, peerMac, peerIp, ourMac, ourIp));
        }
    }
    std::printf(
      "    %zu of %zu ARP requests answered, %zu of %zu segments acknowledged, at least %zu "
      "frame slots free, %u frames for the neighbour not parked (neighbor_parked_dropped)\n",
      arpAnswered,
      steps,
      dataAcked,
      steps,
      fewestFree,
      counter(stack.host.stats, "neighbor_parked_dropped"));
    check(arpAnswered == steps,
          "every ARP request for our address is answered while datagrams wait for a neighbour that "
          "is gone");
    check(dataAcked == steps, "and every segment of the configuration connection acknowledged");
    check(board->accounted, "every frame had one outcome");
}

// Profile::Sensor, two sockets nobody reads, and the two holders that give their packets back by themselves: a
// link that takes nothing for a while (its staging ring holds what is sent), and an application that reads its
// datagrams and keeps them. The stalled link may take the two slots - what it holds are the answers themselves,
// and with no link no answer leaves either way - but once it has sent them they are the answers' again, not the
// queues'; datagrams the application keeps out of the queues are packets the queues no longer have, and those
// arriving behind them stop at the reserve all the same.
void testTheLinkAndTheApplicationGiveTheAnswersTheirSlotsBack() {
    std::printf(
      "Profile::Sensor: two unread sockets, a stalled link, datagrams the application keeps\n");
    FuzzClock::reset();
    using B     = Board<StaticConfig<Profile::Sensor>>;
    auto  board = std::make_unique<B>();
    auto& stack = board->stack;
    stack.arp.insert(peerIp, peerMac, FuzzClock::now());
    stack.arp.insert(strangerIp, strangerMac, FuzzClock::now());
    (void)stack.tcpListen(configPort);
    auto const ourIss = handshake(*board, 41000, 7000);
    auto       config = stack.accept(configPort);
    check(ourIss.has_value() && static_cast<bool>(config),
          "the configuration connection is established");
    if(!ourIss) { return; }
    auto unread = openAndFill(*board, 2, B::Traits::udpRxDatagrams + 4);
    check(board->frameSlotsFree() == answerSlots,
          "precondition: the unread sockets hold the pool down to the answers' two slots");

    // The link stalls: telemetry and the answers wait in its ring, and the datagrams arriving meanwhile do not
    // take what it gives back.
    auto                            telemetry = stack.openUdp(7000);
    std::array<std::byte, 64> const reading{};
    board->stalled = true;
    for(int i = 0; i < 3; ++i) {
        (void)telemetry.sendTo(UdpEndpoint{IpAddr{peerIp}, 9000},
                               std::span<std::byte const>{reading});
        board->receive(datagramTo(firstHog));
        board->receive(datagramTo(firstHog + 1));
        board->tick(std::chrono::milliseconds{10});
    }
    std::printf("    %zu frames waiting for the stalled link, %zu frame slots free\n",
                board->staged.size(),
                board->frameSlotsFree());
    board->stalled = false;
    board->drain();
    std::printf("    %zu frame slots free once it has sent them\n", board->frameSlotsFree());
    check(board->frameSlotsFree() >= answerSlots,
          "once the link has sent what it held, the two slots are free again");
    board->sent.clear();
    board->receive(whoHasUs());
    std::array<std::byte, 10> const settings{};
    board->receive(tcpFrame(41000, 7001, *ourIss + 1, tcp_flag::ack | tcp_flag::psh, settings));
    board->tick(std::chrono::milliseconds{100});
    check(std::ranges::any_of(board->sent,
                              [](auto const& f) { return isArpReply(f, ourIp, strangerIp); })
            && std::ranges::any_of(board->sent,
                                   [](auto const& f) {
                                       auto const s = tcpOf(f);
                                       return s && s->destinationPort == 41000
                                           && s->ack == 7001 + 10;
                                   }),
          "and the ARP request and the connection's segment are answered");

    // The application reads every datagram the two sockets hold and keeps them all; as many arrive again.
    std::vector<typename UdpSocket<typename B::Stack>::Datagram> kept;
    for(auto& socket : unread) {
        while(auto datagram = socket.receive()) { kept.push_back(std::move(*datagram)); }
    }
    for(std::size_t i = 0; i < 2 * (B::Traits::udpRxDatagrams + 4); ++i) {
        board->receive(datagramTo(static_cast<std::uint16_t>(firstHog + i % 2)));
    }
    std::printf("    the application keeps %zu datagrams, %zu frame slots free\n",
                kept.size(),
                board->frameSlotsFree());
    board->sent.clear();
    board->receive(whoHasUs());
    check(board->frameSlotsFree() >= answerSlots
            && std::ranges::any_of(board->sent,
                                   [](auto const& f) { return isArpReply(f, ourIp, strangerIp); }),
          "datagrams the application keeps leave the two slots, and ARP is answered");
    check(board->accounted, "every frame had one outcome");
}

// ---- a source beside what arrives --------------------------------------------------------------------------------

// A staging ring that can hold most of the pool: twenty-four of the thirty-four frame slots.
struct DeepStaging : BaseNetTraits {
    static constexpr PacketSizing  packets{.count = 32, .largeSlots = 2};
    static constexpr UdpSizing     udp{.sockets          = 6,
                                       .rxDatagrams      = 16,
                                       .serviceSockets   = 2,
                                       .serviceDatagrams = 2};
    static constexpr ServiceSizing services{.txStagingFrames = 24};
};

using SourceBoard = Board<StaticConfig<DeepStaging>>;

// The application's own datagrams from `socket` until one is refused; how many went.
template<typename Socket>
std::size_t sendWhatGoes(Socket& socket) {
    std::size_t went = 0;
    while(went < 100) {
        auto packet = socket.allocate(1000);
        if(!packet) { break; }
        std::ranges::fill(packet.data(), std::byte{0x55});
        if(socket.sendTo(UdpEndpoint{IpAddr{peerIp}, 9000}, std::move(packet))
           != SendResult::queued)
        {
            break;
        }
        ++went;
    }
    return went;
}

// A queue's worth of datagrams and the reserves leave two of these twenty-six slots: the source has a third of the
// staging ring all the same.
struct SmallPool : BaseNetTraits {
    static constexpr PacketSizing  packets{.count = 24, .largeSlots = 2};
    static constexpr UdpSizing     udp{.sockets          = 6,
                                       .rxDatagrams      = 16,
                                       .serviceSockets   = 2,
                                       .serviceDatagrams = 2};
    static constexpr ServiceSizing services{.txStagingFrames = 16};
};

void testASourceHasItsPartOfASmallPool() {
    std::printf("A source beside a pool too small for a queue's worth of datagrams\n");
    FuzzClock::reset();
    auto  board = std::make_unique<Board<StaticConfig<SmallPool>>>();
    auto& stack = board->stack;
    stack.host.stagesInto(board->staged);
    stack.arp.insert(peerIp, peerMac, FuzzClock::now());
    auto source            = stack.openUdp(7000);
    board->stalled         = true;
    std::size_t const went = sendWhatGoes(source);
    check(went == 6,
          "the source has " + std::to_string(went) + " of sixteen places in the staging ring");
    board->stalled = false;
    board->drain();
    check(sendWhatGoes(source) != 0, "and goes on when the link has sent them");
    check(board->accounted, "every frame had one outcome");
}

// A source that sends whenever it may, a link that takes nothing for now: a full queue of datagrams still arrives,
// and what answers them goes out past the source's own.
void testASourceLeavesArrivingDatagramsAQueue() {
    std::printf("A source fills the staging ring, then a queue's worth of datagrams arrives\n");
    FuzzClock::reset();
    auto        board = std::make_unique<SourceBoard>();
    auto&       stack = board->stack;
    auto const& stats = stack.host.stats;
    stack.host.stagesInto(board->staged);
    stack.arp.insert(peerIp, peerMac, FuzzClock::now());
    auto source  = stack.openUdp(7000);
    auto echo    = stack.openUdp(7001);
    auto service = stack.openUdp(7002, PortClass::service);

    board->stalled         = true;
    std::size_t const went = sendWhatGoes(source);
    check(went >= 8, "the source has " + std::to_string(went) + " datagrams on their way");
    for(std::size_t i = 0; i < SourceBoard::Traits::udpRxDatagrams; ++i) {
        board->receive(datagramTo(7001));
    }
    check(counter(stats, "udp_dropped_pool_reserve") == 0 && counter(stats, "udp_evicted") == 0
            && stats.udpDroppedNoRoom == 0,
          "sixteen datagrams that arrive behind them are all queued");

    using Pool             = PacketPool<SourceBoard::Traits>;
    std::size_t const free = board->frameSlotsFree();
    check(free == Pool::receiveReserve + Pool::tcpParkReserve,
          std::to_string(free)
            + " frame slots are left, for the next frame, its answer and what TCP parks");

    check(sendWhatGoes(source) == 0, "the source gets no further until the link has sent some");
    std::array<std::byte, 64> const answer{};
    auto const                      request = echo.receive();
    check(request.has_value()
            && echo.reply(*request, std::span<std::byte const>{answer}) == SendResult::queued,
          "an answer goes out all the same");
    check(service.sendTo(UdpEndpoint{IpAddr{peerIp}, 9000}, std::span<std::byte const>{answer})
            == SendResult::queued,
          "and so does a service's datagram");
    check(board->accounted, "every frame had one outcome");
}

// A datagram the application took may be answered with sendTo as well, beside a source that keeps its part of the
// staging ring full: the one it took last, once. What it takes and does not answer is no licence to send as many of its
// own: a peer that sends to a source's port would switch the bound off.
void testAnAnswerWithSendToIsNoSource() {
    std::printf("Answers with sendTo beside a source\n");
    for(bool const copied : {false, true}) {
        FuzzClock::reset();
        auto  board = std::make_unique<SourceBoard>();
        auto& stack = board->stack;
        stack.host.stagesInto(board->staged);
        stack.arp.insert(peerIp, peerMac, FuzzClock::now());
        auto          source = stack.openUdp(7000);
        std::optional echo{stack.openUdp(7001)};

        board->stalled = true;
        static_cast<void>(sendWhatGoes(source));
        for(int i = 0; i < 5; ++i) { board->receive(datagramTo(7001)); }
        std::array<std::byte, 64> buffer{};
        int                       queued = 0;
        auto const                answer = [&] {
            return copied ? echo->receive(std::span<std::byte>{buffer}).has_value()
                          : echo->receive().has_value();
        };
        while(answer()) {
            queued
              += echo->sendTo(UdpEndpoint{IpAddr{peerIp}, 9000}, std::span<std::byte const>{buffer})
                  == SendResult::queued
                 ? 1
                 : 0;
        }
        check(queued == 5,
              std::string{copied ? "copied out, five of five are answered"
                                 : "five of five are answered"}
                + ", " + std::to_string(queued) + " left");
        check(echo->sendTo(UdpEndpoint{IpAddr{peerIp}, 9000}, std::span<std::byte const>{buffer})
                == SendResult::refused,
              "  ... and a sixth, that answers nothing, is refused");

        for(int i = 0; i < 5; ++i) { board->receive(datagramTo(7001)); }
        while(answer()) {}
        std::size_t const past = sendWhatGoes(*echo);
        check(past == 1,
              "  ... five taken and none answered: " + std::to_string(past)
                + " goes past the bound");

        board->drain();
        board->receive(datagramTo(7001));
        static_cast<void>(echo->receive());
        echo.reset();
        auto next = stack.openUdp(7001);
        static_cast<void>(sendWhatGoes(source));
        check(next.sendTo(UdpEndpoint{IpAddr{peerIp}, 9000}, std::span<std::byte const>{buffer})
                == SendResult::refused,
              "  ... what the port took before it was closed is no matter of the next one's");
        check(board->accounted, "every frame had one outcome");
    }
}

// What others hold of the pool, and for good, does not stop a source: datagrams the application took and keeps, a queue
// it takes one from as one comes in, a queue nobody reads.
void testASourceGoesOnBesideWhatOthersHold() {
    std::printf("A source beside a pool others hold most of\n");
    enum class Holds { theApplication, aStandingQueue, aPortNobodyReads };
    for(auto const holds : {Holds::theApplication, Holds::aStandingQueue, Holds::aPortNobodyReads})
    {
        FuzzClock::reset();
        auto  board = std::make_unique<SourceBoard>();
        auto& stack = board->stack;
        stack.host.stagesInto(board->staged);
        stack.arp.insert(peerIp, peerMac, FuzzClock::now());
        auto source = stack.openUdp(7000);
        auto held   = openAndFill(*board, 1, SourceBoard::Traits::udpRxDatagrams);
        std::vector<typename UdpSocket<SourceBoard::Stack>::Datagram> kept;
        if(holds == Holds::theApplication) {
            while(auto datagram = held.front().receive()) { kept.push_back(std::move(*datagram)); }
        }
        std::size_t went = 0;
        for(int pass = 0; pass < 20; ++pass) {
            board->stalled = true;
            if(holds == Holds::aStandingQueue && held.front().receive()) {
                board->receive(datagramTo(firstHog));
            }
            went += sendWhatGoes(source);
            board->stalled = false;
            board->drain();
        }
        std::string const who = holds == Holds::theApplication
                                ? "sixteen datagrams the application keeps"
                              : holds == Holds::aStandingQueue ? "a queue that stands"
                                                               : "a port nobody reads";
        check(went >= 100,
              who + ": twenty passes send " + std::to_string(went) + " of the source's");
        check(board->accounted, "every frame had one outcome");
    }
}

// The demand table. Per profile, the worst case of each holder of pool packets and who gives them back:
//   udp      every socket's queue full (udpSockets x udpRxDatagrams + the service sockets') - the application
//   kept     every connection's segments kept in their packets (rxChunks - 1, at most rxBytes / rxKeepPacketBytes)
//            - the application
//   ooo      out-of-order segments (oooBlocks; parked only above TcpOutOfOrder's reserve of 6) - the peer
//   parked   frames waiting for a neighbour's address (arpPending + ndpPending) - resolution or its timeout
//   staging  frames waiting for the link (txStagingFrames) - the link
//   dns      the reply of a lookup over TCP (one, dnsOverTcp) - the lookup's end
// against the frame slots (small and large; a tiny one holds no frame). "app" is what the application alone can
// pin for ever; "left" is measured: the frame slots free once it pinned all it could (holdAll), and whether an ARP
// request is answered then. A profile whose "app" is above its slots less two can be starved; one whose "left" is
// below two is.
template<typename Profile>
void demandRow(char const* name) {
    using T                 = ResolvedTraits<Profile>;
    std::size_t const slots = T::packetPoolSize + T::packetLargeSlots;
    std::size_t const udp
      = T::udpSockets * T::udpRxDatagrams + T::udpServiceSockets * T::udpServiceDatagrams;
    std::size_t const keptEach
      = T::tcpRxKeepPacketBytes == 0 || T::tcpRxChunks == 0
        ? 0
        : std::min(T::tcpRxChunks - 1, T::tcpRxBytes / T::tcpRxKeepPacketBytes);
    std::size_t const kept     = T::tcpConnections * keptEach;
    std::size_t const ooo      = T::tcpOooBlocks;
    std::size_t const parked   = T::arpPending + T::ndpPending;
    std::size_t const staging  = T::txStagingFrames;
    std::size_t const dns      = T::dnsOverTcp ? 1 : 0;
    std::size_t const byTheApp = udp + kept;

    FuzzClock::reset();
    auto       board = std::make_unique<Board<StaticConfig<Profile>>>();
    auto const held  = holdAll(*board, true);
    auto const left  = board->frameSlotsFree();
    board->sent.clear();
    board->receive(whoHasUs());
    bool const answered = std::ranges::any_of(board->sent, [](auto const& f) {
        return isArpReply(f, ourIp, strangerIp);
    });
    std::printf("  %-10s %5zu %5zu %5zu %5zu %6zu %7zu %4zu %5zu %3zu.%zux %5zu  %s\n",
                name,
                slots,
                udp,
                kept,
                ooo,
                parked,
                staging,
                dns,
                byTheApp,
                byTheApp / slots,
                byTheApp * 10 / slots % 10,
                left,
                answered ? "yes" : "no");
    check(left >= answerSlots && answered,
          std::string{name}
            + ": all the application can hold leaves two frame slots, and ARP is answered");
}

void printDemandTable() {
    std::printf("The pool's worst-case demand, by holder (packets)\n");
    std::printf("  %-10s %5s %5s %5s %5s %6s %7s %4s %5s %5s %5s  %s\n",
                "profile",
                "slots",
                "udp",
                "kept",
                "ooo",
                "parked",
                "staging",
                "dns",
                "app",
                "over",
                "left",
                "ARP");
    demandRow<Profile::Minimal>("Minimal");
    demandRow<Profile::Sensor>("Sensor");
    demandRow<Profile::Server>("Server");
    demandRow<Profile::Streaming>("Streaming");
    demandRow<BaseNetTraits>("defaults");
}

}   // namespace

int main() {
    // Provoked on purpose: twenty held connections whose peers stay silent, their keepalives going out for 50 s with
    // nothing coming in before the renewal - what the silence watch is for.
    UcLogShim::allow("net: frames out and nothing in");
    testWhatAClosedConnectionHasNotReadHoldsNoPacket(true);
    testWhatAClosedConnectionHasNotReadHoldsNoPacket(false);
    testWhatAClosedConnectionHasNotReadHoldsNoPacket(false, PeerThen::staysSilent);
    testWhatAClosedConnectionHasNotReadHoldsNoPacket(false, PeerThen::sendsOn);
    testWhatAClosedConnectionHasNotReadHoldsNoPacket(true, PeerThen::sendsOn);
    testSocketsNobodyReadsLeaveTheAnswersTheirSlots();
    testCopiedDatagramsLeaveTheAnswersTheirSlots();
    testTheLeaseIsRenewedWhileSocketsGoUnread();
    testConnectionsNobodyReadsLeaveTheAnswersTheirSlots();
    testTheLeaseIsRenewedWhileConnectionsGoUnread();
    testTheLeaseIsRenewedWhileFirstRequestsWait();
    testFramesForANeighbourThatIsGoneLeaveTheAnswersTheirSlots();
    testTheLinkAndTheApplicationGiveTheAnswersTheirSlotsBack();
    testASourceLeavesArrivingDatagramsAQueue();
    testASourceHasItsPartOfASmallPool();
    testAnAnswerWithSendToIsNoSource();
    testASourceGoesOnBesideWhatOthersHold();
    printDemandTable();
    std::printf(failures ? "\nFAILED: %d check(s)\n" : "\nall checks passed\n", failures);
    return failures == 0 ? 0 : 1;
}

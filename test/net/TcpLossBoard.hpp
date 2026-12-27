#pragma once
// A board and the peer of its one connection, for tests of loss recovery: the peer is the test. It offers selective
// acknowledgement (unless told not to) and a segment size of 300, so that the segments in flight and their numbers
// are easy to follow; what the board sends is kept in order, and the clock moves a millisecond at a time.
//
// `Sizing` is the stack's: which mechanisms are switched on is the test's choice.

#include "TcpTestHelpers.hpp"
#include "kvasir/Net/TxStagingRing.hpp"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <initializer_list>
#include <span>
#include <string_view>
#include <utility>
#include <vector>

namespace KvasirTcpTest {

using namespace Kvasir::Net;
using namespace std::chrono_literals;
using NetFuzz::FuzzClock;

template<typename Sizing>
struct LossConfig {
    using Traits = ResolvedTraits<Sizing>;

    static constexpr MacAddress       mac      = "02:00:00:00:00:01"_mac;
    static constexpr std::string_view hostname = "probe";
    static constexpr StaticIpConfig   ipConfig{"192.0.2.50"_ip,
                                               "192.0.2.1"_gateway,
                                               "255.255.255.0"_subnet_mask};
};

inline constexpr std::uint16_t listening = 8080;
inline constexpr std::uint16_t peerPort  = 40000;
inline constexpr std::uint32_t segment_  = 300;   // what the peer's SYN allows
// The path's round trip: the handshake's (accepted) and the first exchange's (measured). The handshake is the
// connection's first RTT sample (RFC 6298 section 2.2), so it takes the path's time too - with none, the estimate
// a test asks of measured() would be 7/8 of nothing.
inline constexpr std::chrono::milliseconds roundTrip_{20};

// The retransmission timeout behind it once the deviation has decayed: SRTT + tcpRtoMin (Congestion::rtoFromEstimate).
inline constexpr std::chrono::milliseconds rto_{220};

// That many full segments, as a count of octets.
[[nodiscard]] constexpr std::size_t segments(std::size_t count) { return count * segment_; }

struct Sent {
    std::uint32_t seq{};
    std::size_t   payload{};
    std::uint8_t  flags{};
    unsigned      hops{};   // TTL or hop limit
    // What it acknowledges, as an octet of the peer's stream (0: its first data octet), with ACK set.
    std::uint32_t ack{};
    // The SACK blocks it carries, in order: as octets of the peer's stream.
    std::vector<std::pair<std::uint32_t, std::uint32_t>> blocks{};
    std::uint16_t
      window{};   // the field as sent: octets, as the peer's SYN here offers no window scale
};

template<typename Sizing>
struct LossBoard {
    using Config = LossConfig<Sizing>;
    using Traits = typename Config::Traits;
    using Stack  = NetStack<FuzzClock, Config>;

    Stack             stack;
    std::vector<Sent> sent;   // the TCP segments put on the wire, in order
    // With timestamps (RFC 7323 section 3.2): the peer's clock, and the last value of ours it has seen - what it
    // echoes.
    bool          timestamps{false};
    std::uint32_t peerClock{5000};
    std::uint32_t ourLastValue{0};
    // The peer's SND.NXT, as an octet of its stream: one past the furthest it has sent (data). Its acknowledgements
    // go out with it, as a peer's do (RFC 9293 section 3.10.7.4 refuses a segment outside the receive window, its
    // acknowledgement with it - one numbered at the peer's first octet once octets past it were taken is one).
    std::uint32_t peerNext{0};
    // Whether the peer hears the stack's questions for its hardware address and answers them (neighbors).
    // forgetTheNeighbour clears it - what goes to the peer then waits in the neighbour cache (Dispatch::parked) -
    // and theNeighbourAnswers lets it go.
    bool neighbourKnown{true};
    // The peer answers the stack's ARP requests and Neighbor Solicitations for its address: a case that runs
    // longer than unreachability detection waits (RFC 4861 section 7.3.3) - keepalives, retransmissions running
    // out - keeps its peer.
    NetFuzz::NeighborResponder neighbors{};
    // What the stack claims to have sent against what this sink took (SendAccount, HostEnvironment.hpp): the
    // retransmissions of loss recovery - SACK, rescue, RACK, loss probes, timeout repair, the timer - are counted
    // here and nowhere else.
    NetFuzz::SendAccount<Stack> account{};
    // Every frame the sink took, of any kind, when a test asks for them (a UDP datagram, an ARP request).
    bool                                keepFrames{false};
    std::vector<std::vector<std::byte>> frames{};
    // With the fault injector compiled in, every frame passes a staging ring of one slot on its way to the wire, as a
    // driver's frames do (TxStagingRing.hpp): an armed stage_overflow refuses it there, and the sink says "not sent".
    TxStagingRing<Traits, 1> staging{};

    LossBoard() : stack{NetFuzz::testKey(0x7a11 + keySalt)} {
        FuzzClock::reset();
        stack.host.packetSink    = PacketSink<Traits>::template bind<&LossBoard::sink>(*this);
        stack.host.ip            = Config::ipConfig.ownIp;
        stack.host.gateway       = Config::ipConfig.gateway;
        stack.host.subnet        = Config::ipConfig.subnetMask;
        stack.host.mac           = Config::mac;
        stack.host.v6LinkLocal   = linkLocalFromMac(stack.host.mac);
        stack.dhcpClient.enabled = false;
        stack.dhcpv6.enabled     = false;
        meetAnswering(*this);
        (void)stack.tcpListen(listening);
    }

    LossBoard(LossBoard const&)            = delete;
    LossBoard& operator=(LossBoard const&) = delete;

    bool sink(Packet<Traits>&& frame) {
        if constexpr(Traits::faultInjection) {
            if(!staging.push(std::move(frame))) { return false; }
            frame = std::move(*staging.front());
            staging.pop();
        }
        auto const             data = frame.data();
        std::vector<std::byte> copy(data.begin(), data.end());
        NetFuzz::requireWellFormed(std::span<std::byte const>{copy}, stack.host.mac);
        account.saw(std::span<std::byte const>{copy});
        if(neighbourKnown) { neighbors.look(std::span<std::byte const>{copy}); }
        if(keepFrames) { frames.push_back(copy); }
        if(auto const wire = lastTcpSegment(copy)) {
            bool const v6 = copy[12] == std::byte{0x86};
            // Behind the ports, the two numbers and the flags (RFC 9293 section 3.1).
            std::size_t const tcpHeader = copy.size() - wire->payloadSize - wire->dataOffset;
            auto const        window
              = loadBigEndian<std::uint16_t>(std::span<std::byte const>{copy}, tcpHeader + 14);
            sent.push_back(Sent{wire->seq,
                                wire->payloadSize,
                                wire->flags,
                                std::to_integer<unsigned>(copy[v6 ? 21U : 22U]),
                                wire->ack - 1001U,
                                {},
                                window});
            // Our timestamp, where the segment carries one: two NOPs, kind 8, length 10, then the value - or, in
            // a SYN-ACK, behind the four octets of the MSS option.
            std::size_t const options = copy.size() - wire->payloadSize - (wire->dataOffset - 20U);
            for(std::size_t at = options; at + 10 <= options + (wire->dataOffset - 20U);) {
                auto const kind = std::to_integer<unsigned>(copy[at]);
                if(kind == 0) { break; }
                if(kind == 1) {
                    ++at;
                    continue;
                }
                if(kind == 5) {
                    auto const size = std::to_integer<std::size_t>(copy[at + 1]);
                    for(std::size_t edge = 2; edge + 8 <= size; edge += 8) {
                        std::span<std::byte const> const bytes{copy};
                        sent.back().blocks.emplace_back(
                          loadBigEndian<std::uint32_t>(bytes, at + edge) - peerShift - 1001U,
                          loadBigEndian<std::uint32_t>(bytes, at + edge + 4) - peerShift - 1001U);
                    }
                }
                if(kind == 8) {
                    ourLastValue
                      = loadBigEndian<std::uint32_t>(std::span<std::byte const>{copy}, at + 2);
                }
                at += std::to_integer<unsigned>(copy[at + 1]);
            }
        }
        return true;
    }

    [[nodiscard]] auto const& stats() const { return stack.host.stats; }

    // The peer's hardware address gone from the neighbour cache, and kept so.
    void forgetTheNeighbour() {
        neighbourKnown = false;
        if(peerOverIpv6) {
            stack.ndp.clear();
        } else {
            stack.arp.clear();
        }
    }

    // Its answer: what waited for it leaves, in order.
    void theNeighbourAnswers() {
        neighbourKnown = true;
        if(peerOverIpv6) {
            stack.ndp.learn(inFamily(peerIp).v6(), peerMac, FuzzClock::now());
        } else {
            stack.arp.learn(peerIp, peerMac, FuzzClock::now());
        }
    }

    // How many frames wait for the peer's hardware address.
    [[nodiscard]] std::size_t parked() const {
        std::size_t n = 0;
        for(auto const& waiting : stack.arp.pending) { n += waiting.used ? 1U : 0U; }
        for(auto const& waiting : stack.ndp.pending) { n += waiting.used ? 1U : 0U; }
        return n;
    }

    // One millisecond at a time, the timers run after each; what the peer answers arrives before.
    void run(std::chrono::milliseconds time) {
        for(auto left = time; left.count() > 0; left -= 1ms) {
            neighbors.answer(stack);
            FuzzClock::advance(1ms);
            stack.serviceFast(FuzzClock::now());
            stack.serviceSlow(FuzzClock::now());
            account.check(stack);
        }
    }

    // The peer opens a connection; `sack` says whether its SYN permits selective acknowledgement, `mss` what it
    // takes (300 unless a test needs room below it), `roundTrip` how long after our SYN-ACK the third step comes:
    // the handshake is the connection's first RTT sample (RFC 6298 section 2.2: RTO = R + max(2R, tcpRtoMin)).
    [[nodiscard]] auto* accepted(bool                      sack           = true,
                                 bool                      withTimestamps = false,
                                 std::uint16_t             mss            = segment_,
                                 std::chrono::milliseconds roundTrip      = roundTrip_) {
        timestamps = withTimestamps;
        // The MSS (RFC 9293 section 3.7.1: kind 2, length 4), SACK permitted (RFC 2018 section 2: kind 4, length 2).
        std::vector<std::byte> offer{std::byte{2},
                                     std::byte{4},
                                     static_cast<std::byte>(mss >> 8),
                                     static_cast<std::byte>(mss & 0xff)};
        if(sack) { offer.insert(offer.end(), {std::byte{4}, std::byte{2}}); }
        stamp(offer);
        auto syn = segmentWithOptions(peerPort, listening, 1000, 0, tcp_flag::syn, 65535, offer);
        deliver(stack, syn);
        auto const next = NetFuzz::halfOpenAck(stack, peerPort);
        if(!next) { return findConn(stack, peerPort, listening); }
        std::vector<std::byte> none;
        stamp(none);
        FuzzClock::advance(roundTrip);
        auto third
          = segmentWithOptions(peerPort, listening, 1001, *next, tcp_flag::ack, 65535, none);
        deliver(stack, third);
        return findConn(stack, peerPort, listening);
    }

    // The peer's timestamp option behind `options`, when the connection uses them: its clock, and the echo of
    // the last value of ours it has seen (RFC 7323 section 3.2: kind 8, length 10, TSval, TSecr).
    void stamp(std::vector<std::byte>& options) {
        if(!timestamps) { return; }
        // One insertion: NOPs up to where the ten octets end on a word, then kind, length, TSval, TSecr.
        std::vector<std::byte> more((2 + 4 - options.size() % 4) % 4, std::byte{1});
        more.push_back(std::byte{8});
        more.push_back(std::byte{10});
        ++peerClock;
        for(std::uint32_t const value : {peerClock, ourLastValue}) {
            for(int shift = 24; shift >= 0; shift -= 8) {
                more.push_back(static_cast<std::byte>((value >> shift) & 0xff));
            }
        }
        options.insert(options.end(), more.begin(), more.end());
    }

    // Queue `count` octets and let the engine send what it may.
    template<typename Connection>
    void send(Connection* connection,
              std::size_t count) {
        std::vector<std::byte> data(count, std::byte{0x61});
        (void)connection->send(std::span<std::byte const>{data});
        stack.tcp.service(FuzzClock::now());
        account.check(stack);
    }

    // The peer acknowledges up to `ack`, with what it holds beyond as SACK blocks (RFC 2018 section 3: kind 5,
    // length 2 + 8 a block, the left edge and the one past the right).
    void acknowledge(std::uint32_t                                   ack,
                     std::initializer_list<std::pair<std::uint32_t,
                                                     std::uint32_t>> blocks = {},
                     std::uint16_t                                   window = 65535) {
        acknowledge(
          ack,
          std::span<std::pair<std::uint32_t, std::uint32_t> const>{blocks.begin(), blocks.size()},
          window);
    }

    void acknowledge(std::uint32_t                             ack,
                     std::span<std::pair<std::uint32_t,
                                         std::uint32_t> const> blocks,
                     std::uint16_t                             window = 65535) {
        std::vector<std::byte> option;
        if(!blocks.empty()) {
            option = {std::byte{5}, static_cast<std::byte>(2 + 8 * blocks.size())};
            for(auto const& [left, right] : blocks) {
                for(std::uint32_t const edge : {left, right}) {
                    for(int shift = 24; shift >= 0; shift -= 8) {
                        option.push_back(static_cast<std::byte>((edge >> shift) & 0xff));
                    }
                }
            }
        }
        stamp(option);
        auto reply = segmentWithOptions(peerPort,
                                        listening,
                                        1001 + peerNext,
                                        ack,
                                        tcp_flag::ack,
                                        window,
                                        option);
        deliver(stack, reply);
        stack.tcp.service(FuzzClock::now());
        account.check(stack);
    }

    // The peer sends `size` octets, the first of them `at` octets into its stream.
    void data(std::uint32_t at,
              std::size_t   size,
              std::uint32_t ack) {
        std::vector<std::byte> const payload(size, std::byte{0x62});
        peerNext      = std::max(peerNext, at + static_cast<std::uint32_t>(size));
        auto arriving = segment(peerPort, listening, 1001 + at, ack, tcp_flag::ack, 65535, payload);
        deliver(stack, arriving);
        stack.tcp.service(FuzzClock::now());
        account.check(stack);
    }

    // A first exchange, so that the connection has a round-trip estimate: one segment, acknowledged twenty
    // milliseconds later (roundTrip_, as the handshake was). Returns SND.UNA afterwards.
    template<typename Connection>
    [[nodiscard]] std::uint32_t measured(Connection* connection) {
        send(connection, segment_);
        run(roundTrip_);
        acknowledge(connection->sndNxt.value());
        sent.clear();
        return connection->sndUna.value();
    }
};

}   // namespace KvasirTcpTest

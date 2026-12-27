// Who sends first when the link takes less than every connection has (Tcp::service).
//
// The driver's staging ring holds a few frames, and what one connection stages in a pass the next one finds taken. A
// pass that began with the same connection every time gave the first ones in the table what the link let go and the
// last ones nothing, for as long as the first had something to send: of four downloads two moved, and an upload's
// acknowledgement behind them waited as long.
//
// The link is the test: a staging ring of eight frames, of which so many leave a pass; the peer acknowledges each
// segment as it leaves, and every sender's queue is full again before the next pass.

#include "TcpLossBoard.hpp"
#include "kvasir/Net/TxStagingRing.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <span>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

using namespace Kvasir::Net;
using namespace KvasirTcpTest;
using namespace std::chrono_literals;

namespace {

int failures = 0;
int checks   = 0;

void check(bool               ok,
           std::string const& what) {
    ++checks;
    std::printf("  %-104s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

constexpr std::size_t   slots     = 6;
constexpr std::uint16_t firstPeer = 41000;   // connection k is the peer's port firstPeer + k

struct SixConnections : NetFuzz::FuzzSizing {
    static constexpr TcpSizing     tcp{.connections = slots,
                                       .listeners   = 2,
                                       .rxBytes     = 2048,
                                       .txBytes     = 8192,
                                       .oooBlocks   = 4};
    static constexpr PacketSizing  packets{.count = 32, .largeSlots = 1};
    static constexpr ServiceSizing services{.txStagingFrames = 8};
};

// The same, two frames of the ring kept from new data (ServiceSizing::txStagingReserve).
struct SixAndAReserve : SixConnections {
    static constexpr ServiceSizing services{.txStagingFrames = 8, .txStagingReserve = 2};
};

template<typename Sizing>
class Link {
public:
    using Config     = LossConfig<Sizing>;
    using Traits     = typename Config::Traits;
    using Stack      = NetStack<FuzzClock, Config>;
    using Connection = std::remove_cvref_t<decltype(std::declval<Stack&>().tcp.conns.front())>;

    Link() : stack{NetFuzz::testKey(0x7a11 + keySalt)} {
        FuzzClock::reset();
        stack.host.packetSink    = PacketSink<Traits>::template bind<&Link::sink>(*this);
        stack.host.ip            = Config::ipConfig.ownIp;
        stack.host.gateway       = Config::ipConfig.gateway;
        stack.host.subnet        = Config::ipConfig.subnetMask;
        stack.host.mac           = Config::mac;
        stack.host.v6LinkLocal   = linkLocalFromMac(stack.host.mac);
        stack.dhcpClient.enabled = false;
        stack.dhcpv6.enabled     = false;
        stack.host.stagesInto(ring_);
        meetAnswering(*this);
        (void)stack.tcpListen(listening);
        for(std::size_t k = 0; k < slots; ++k) {
            connections[k] = establish(stack, listening, port(k));
            while(ring_.front() != nullptr) { ring_.pop(); }
        }
    }

    Link(Link const&)            = delete;
    Link& operator=(Link const&) = delete;

    Stack                          stack;
    NetFuzz::NeighborResponder     neighbors{};
    std::array<Connection*, slots> connections{};
    std::array<bool, slots>        sends{};          // its queue is kept full
    std::array<std::size_t, slots> segments{};       // with octets, that left the ring
    std::array<std::size_t, slots> acknowledged{};   // acknowledgements without octets that left

    [[nodiscard]] static std::uint16_t port(std::size_t k) {
        return static_cast<std::uint16_t>(firstPeer + k);
    }

    // `leaving` frames leave the ring, the peer's answers come, the senders queue, the stack has its pass.
    void pass(std::size_t leaving) {
        std::vector<std::pair<std::size_t, std::uint32_t>> arrived;
        for(; leaving != 0 && ring_.front() != nullptr; --leaving) {
            auto const                   bytes = ring_.front()->data();
            std::vector<std::byte> const frame(bytes.begin(), bytes.end());
            ring_.pop();
            neighbors.look(std::span<std::byte const>{frame});
            auto const wire = lastTcpSegment(frame);
            if(!wire || wire->dport < firstPeer || wire->dport >= firstPeer + slots) { continue; }
            std::size_t const k = wire->dport - firstPeer;
            if(wire->payloadSize == 0) {
                ++acknowledged[k];
                continue;
            }
            ++segments[k];
            arrived.emplace_back(k, wire->seq + static_cast<std::uint32_t>(wire->payloadSize));
        }
        for(auto const& [k, upTo] : arrived) {
            auto answer = segment(port(k), listening, 1001, upTo, tcp_flag::ack, 65535);
            deliver(stack, answer);
        }
        neighbors.answer(stack);
        std::array<std::byte, 1024> const chunk{};
        for(std::size_t k = 0; k < slots; ++k) {
            while(sends[k] && connections[k]->send(std::span{chunk}) == chunk.size()) {}
        }
        FuzzClock::advance(1ms);
        stack.serviceFast(FuzzClock::now());
        stack.serviceSlow(FuzzClock::now());
    }

    // Passes until every sender's window has opened, then `count` of them counted.
    void passes(std::size_t count,
                std::size_t leaving) {
        for(std::size_t i = 0; i < 100; ++i) { pass(leaving); }
        segments = {};
        for(std::size_t i = 0; i < count; ++i) { pass(leaving); }
    }

    [[nodiscard]] std::string shares() const {
        std::string text;
        for(auto const count : segments) {
            text += (text.empty() ? "" : " ") + std::to_string(count);
        }
        return text;
    }

private:
    bool sink(Packet<Traits>&& frame) {
        NetFuzz::requireWellFormed(frame.data(), stack.host.mac);
        return ring_.push(std::move(frame));
    }

    TxStagingRing<Traits> ring_{};
};

// As many frames leave a pass as the link takes: one, three (so that a turn ends within a connection's window), the
// whole ring. Each sender has its part of them - of what the ring takes of new data, where frames of it are kept.
template<typename Sizing>
void everySenderHasItsPart(char const* with) {
    for(std::size_t const leaving : {1U, 3U, 8U}) {
        for(std::size_t const senders : {2U, 4U, 6U}) {
            Link<Sizing> link;
            for(std::size_t k = 0; k < senders; ++k) { link.sends[k] = true; }
            link.passes(240, leaving);
            std::size_t const taken = std::min<std::size_t>(leaving,
                                                            Sizing::services.txStagingFrames
                                                              - Sizing::services.txStagingReserve);
            std::size_t const even  = 240 * taken / senders;
            auto const        first = std::span{link.segments}.first(senders);
            check(std::ranges::min(first) * 10 >= even * 9,
                  std::string{with} + std::to_string(senders) + " senders, "
                    + std::to_string(leaving) + " frames a pass: each its part (" + link.shares()
                    + ")");
        }
    }
}

// The two at the ends of the table, four between them with nothing to send: those take no turn.
void theOnesWithNothingToSendTakeNoTurn() {
    Link<SixConnections> link;
    link.sends.front() = true;
    link.sends.back()  = true;
    link.passes(240, 3);
    check(link.segments.front() * 10 >= 360 * 9 && link.segments.back() * 10 >= 360 * 9,
          "two senders with four idle connections between them: half each (" + link.shares() + ")");
}

// One sender alone, wherever it stands in the table, has all the link takes.
void aLoneSenderHasTheLink() {
    for(std::size_t const at : {std::size_t{0}, slots / 2, slots - 1}) {
        Link<SixConnections> link;
        link.sends[at] = true;
        link.passes(100, 3);
        check(link.segments[at] == 300,
              "a lone sender at place " + std::to_string(at) + " has every frame (" + link.shares()
                + ")");
    }
}

// Beside three senders one that receives: what it owes leaves, though the ring is full whenever a segment comes.
void anAcknowledgementHasItsTurn() {
    Link<SixConnections> link;
    for(std::size_t k = 0; k < 3; ++k) { link.sends[k] = true; }
    link.passes(10, 3);
    std::size_t const receiver = 4;
    std::size_t       longest  = 0;
    std::uint32_t     at       = 1001;
    for(std::size_t round = 0; round < 20; ++round) {
        // Two full segments ask for an acknowledgement at once (RFC 9293 section 3.8.6.3).
        std::vector<std::byte> const octets(536, std::byte{0x62});
        auto const                   ours = link.connections[receiver]->sndNxt.value();
        for(int k = 0; k < 2; ++k) {
            auto data
              = segment(link.port(receiver), listening, at, ours, tcp_flag::ack, 65535, octets);
            deliver(link.stack, data);
            at += static_cast<std::uint32_t>(octets.size());
        }
        (void)link.connections[receiver]->receiveView();
        auto const  before = link.acknowledged[receiver];
        std::size_t waited = 0;
        while(link.acknowledged[receiver] == before && waited < 100) {
            link.pass(3);
            ++waited;
        }
        longest = std::max(longest, waited);
        while(!link.connections[receiver]->rx.empty()) {
            (void)link.connections[receiver]->receiveView();
        }
        for(int k = 0; k < 5; ++k) { link.pass(3); }
    }
    // The ring's eight frames, three a pass, and the passes of the senders before its own.
    check(longest <= 7,
          "an acknowledgement beside three senders is out within 7 passes ("
            + std::to_string(longest) + ")");
}

}   // namespace

int main() {
    std::printf("TCP: who sends first when the link takes less than all have\n");
    forEachPeerShift([] {
        everySenderHasItsPart<SixConnections>("");
        everySenderHasItsPart<SixAndAReserve>("frames kept: ");
        theOnesWithNothingToSendTakeNoTurn();
        aLoneSenderHasTheLink();
        anAcknowledgementHasItsTurn();
    });
    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

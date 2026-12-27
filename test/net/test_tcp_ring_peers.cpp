// The turns of a shared link ring (Tcp::giveTurns) against several peers that keep to Linux's sender rules, a frame a
// millisecond on the line: a segment goes whole or waits (v6.12 tcp_output.c tcp_snd_wnd_test), none is larger than
// half the largest window offered (tcp.h tcp_bound_to_half_wnd), and what fits goes with the probe timer
// (tcp_write_wakeup).
//
//   * receive queues shorter than a full segment: a turn asked for room that no queue had, two uploads stood still;
//   * an application that reads a request once it is whole: what its queue has left took no turn and was offered to
//     nobody, and the request never got whole.
#include "TcpLossBoard.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <span>
#include <string>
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
    if(!ok) { ++failures; }
    std::printf("  %-110s %s\n", what.c_str(), ok ? "ok" : "FAILED");
}

// Two frames in the link's ring; Rx octets in a receive queue.
template<std::size_t Rx>
struct TwoFrames : NetFuzz::FuzzSizing {
    static constexpr TcpSizing tcp{.connections = 8,
                                   .listeners   = 2,
                                   .rxBytes     = Rx,
                                   .txBytes     = 1024,
                                   .oooBlocks   = 4,
                                   .linkRxBytes = 2 * 1448,
                                   .linkRxFills = std::chrono::microseconds{2458}};
};

struct Peer {
    std::uint32_t             mss{1448};
    std::size_t               message{};   // 0: always more to send
    std::chrono::milliseconds every{};
    std::size_t               record{};   // the device's application waits for that many

    std::uint16_t             port{};
    std::uint32_t             next{};    // octets sent
    std::uint32_t             acked{};   // and acknowledged
    std::uint32_t             edge{};    // acknowledged and the window
    std::uint64_t             queued{};
    std::uint64_t             taken{};   // by the device's application
    FuzzClock::time_point     nextAt{};
    FuzzClock::time_point     timerAt{};   // of retransmission, or of the next probe
    std::chrono::milliseconds backoff{200};
};

template<std::size_t Rx>
struct Line {
    LossBoard<TwoFrames<Rx>> board{};
    std::vector<Peer>        peers{};
    std::size_t              first{};

    bool open(Peer peer) {
        peer.port = static_cast<std::uint16_t>(peerPort + peers.size());
        std::array<std::byte, 4> const announced{std::byte{2},
                                                 std::byte{4},
                                                 static_cast<std::byte>(peer.mss >> 8U),
                                                 static_cast<std::byte>(peer.mss & 0xffU)};
        auto                           syn
          = segmentWithOptions(peer.port, listening, 1000, 0, tcp_flag::syn, 65535, announced);
        deliver(board.stack, syn);
        auto const next = NetFuzz::halfOpenAck(board.stack, peer.port);
        if(!next) { return false; }
        FuzzClock::advance(2ms);
        auto third = segment(peer.port, listening, 1001, *next, tcp_flag::ack, 65535);
        deliver(board.stack, third);
        auto const* const c = findConn(board.stack, peer.port, listening);
        if(c == nullptr) { return false; }
        peer.edge = c->rcvAdv - c->rcvNxt;
        if(peer.edge > 536) { peer.mss = std::min(peer.mss, peer.edge / 2); }
        peers.push_back(peer);
        return true;
    }

    void hear() {
        for(auto const& frame : board.frames) {
            auto const wire = lastTcpSegment(frame);
            if(!wire || (wire->flags & tcp_flag::syn) != 0) { continue; }
            for(auto& peer : peers) {
                if(peer.port != wire->dport) { continue; }
                std::uint32_t const acked = wire->ack - 1001U;
                if(acked > peer.acked) {
                    peer.backoff = 200ms;
                    peer.timerAt = FuzzClock::now() + peer.backoff;
                }
                peer.acked = std::max(peer.acked, acked);
                peer.edge  = std::max(peer.edge, acked + wire->window);
            }
        }
        board.frames.clear();
    }

    void put(Peer&       peer,
             std::size_t octets) {
        auto const* const c = findConn(board.stack, peer.port, listening);
        if(c == nullptr) { return; }
        std::vector<std::byte> const payload(octets, std::byte{0x62});
        auto                         arriving = segment(peer.port,
                                                        listening,
                                                        1001 + peer.next,
                                                        c->sndNxt.value(),
                                                        tcp_flag::ack,
                                                        65535,
                                                        payload);
        deliver(board.stack, arriving);
        peer.next += static_cast<std::uint32_t>(octets);
    }

    // Whether it put a frame of octets on the line.
    bool speaks(Peer& peer) {
        auto const now = FuzzClock::now();
        if(peer.message == 0) {
            peer.queued = peer.acked + 100'000ULL;
        } else if(now >= peer.nextAt) {
            peer.queued += peer.message;
            peer.nextAt = now + peer.every;
        }
        bool const timer = now >= peer.timerAt;
        if(timer && peer.next > peer.acked) { peer.next = peer.acked; }
        auto const octets
          = static_cast<std::uint32_t>(std::min<std::uint64_t>(peer.queued - peer.next, peer.mss));
        if(octets == 0) {
            peer.timerAt = now + peer.backoff;
            return false;
        }
        std::uint32_t const room = peer.edge > peer.next ? peer.edge - peer.next : 0U;
        if(octets <= room) {
            if(peer.next == peer.acked) { peer.timerAt = now + peer.backoff; }
            put(peer, octets);
            return true;
        }
        if(!timer || peer.next != peer.acked) { return false; }
        peer.backoff = std::min<std::chrono::milliseconds>(peer.backoff * 2, 120s);
        peer.timerAt = now + peer.backoff;
        if(room != 0) {
            put(peer, room);
            return true;
        }
        --peer.next;   // the probe: nothing, below the window
        put(peer, 0);
        ++peer.next;
        return false;
    }

    void read() {
        std::array<std::byte, 4096> chunk{};
        for(auto& peer : peers) {
            auto* const c = findConn(board.stack, peer.port, listening);
            if(c == nullptr || (peer.record != 0 && c->available() < peer.record)) { continue; }
            std::size_t want = peer.record != 0 ? peer.record : ~std::size_t{0};
            while(want != 0) {
                auto const got
                  = c->receive(std::span{chunk}.first(std::min(want, chunk.size()))).size();
                if(got == 0) { break; }
                want -= got;
                peer.taken += got;
            }
        }
    }

    // What each application was handed, in Mbit/s; the first `settling` are not counted.
    std::vector<double> run(std::chrono::milliseconds settling,
                            std::chrono::milliseconds lasting) {
        board.keepFrames = true;
        auto const pass  = [&](std::chrono::milliseconds by) {
            for(auto left = by; left > 0ms; left -= 1ms) {
                hear();
                for(std::size_t i = 0; i < peers.size(); ++i) {
                    if(speaks(peers[(first + i) % peers.size()])) {
                        first = (first + i + 1) % peers.size();
                        break;
                    }
                }
                read();
                board.run(1ms);
                board.sent.clear();
            }
        };
        pass(settling);
        std::vector<double> rates;
        for(auto& peer : peers) { peer.taken = 0; }
        pass(lasting);
        rates.reserve(peers.size());
        for(auto const& peer : peers) {
            rates.push_back(static_cast<double>(peer.taken) * 8e-3
                            / static_cast<double>(lasting.count()));
        }
        return rates;
    }
};

[[nodiscard]] std::string text(std::vector<double> const& rates) {
    std::string all;
    for(double const rate : rates) {
        std::array<char, 16> one{};
        auto const           length = std::snprintf(one.data(), one.size(), " %.3f", rate);
        all.append(one.data(), static_cast<std::size_t>(length));
    }
    return all;
}

template<std::size_t Rx>
[[nodiscard]] std::vector<double> rates(std::vector<Peer> const& peers) {
    auto line = std::make_unique<Line<Rx>>();
    for(auto const& peer : peers) {
        if(!line->open(peer)) {
            check(false, "precondition: a connection");
            return {0.0};
        }
    }
    return line->run(2s, 10s);
}

void testQueuesShorterThanASegment() {
    std::printf("receive queues of 1024 octets\n");
    for(std::size_t const uploads : {2U, 3U}) {
        auto const moved = rates<1024>(std::vector<Peer>(uploads));
        check(std::ranges::min(moved) * static_cast<double>(uploads) > 3.0,
              std::to_string(uploads) + " uploads:" + text(moved) + " Mbit/s");
    }
    // A full segment with the timestamp option, 12 octets short of one without, as these peers send.
    auto const moved = rates<1448>(std::vector<Peer>(3));
    check(std::ranges::min(moved) * 3.0 > 3.0,
          "3 without timestamps into queues of 1448 octets:" + text(moved) + " Mbit/s");
}

void testARequestReadOnceItIsWhole() {
    std::printf("requests of 3000 octets, read once they are whole, into a queue of 4096\n");
    Peer const request{.message = 3000, .every = 100ms, .record = 3000};
    for(std::size_t const uploads : {0U, 2U, 3U, 6U}) {
        std::vector<Peer> peers(uploads + 1);
        peers.front()    = request;
        auto const moved = rates<4096>(peers);
        check(moved.front() > 0.2,
              "beside " + std::to_string(uploads) + " uploads:" + text(moved) + " Mbit/s");
    }
}

}   // namespace

int main() {
    testQueuesShorterThanASegment();
    testARequestReadOnceItIsWhole();
    std::printf("\n%d checks\n", checks);
    if(failures != 0) { std::printf("\nFAILED: %d check(s)\n", failures); }
    return failures == 0 ? 0 : 1;
}

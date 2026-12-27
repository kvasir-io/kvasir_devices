// Tests for the shared ring arena and the segmented queue built on it.
//
// The arena exists so that twenty mostly-idle connections do not each hold
// sixteen kilobytes for their whole life. What it must not do is change what
// TCP means: a queue is still a byte queue, `free_space()` is still a promise
// the receive window is built on, and blocks must come back.
//
// The failure modes worth testing are all about the boundaries: data that
// spans blocks, a queue that drains and regrows, and an arena that runs out.

#include "HostEnvironment.hpp"
#include "TcpPeerShift.hpp"
#include "kvasir/Net/ArenaRing.hpp"
#include "kvasir/Net/BufferArena.hpp"
#include "kvasir/Net/ByteRing.hpp"
#include "kvasir/Net/HybridRxQueue.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <numeric>
#include <span>
#include <utility>
#include <vector>

using namespace Kvasir::Net;
using NetFuzz::FuzzClock;

namespace {

int failures = 0;

void check(bool        ok,
           char const* what) {
    std::printf("  %-62s %s\n", what, ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

std::vector<std::byte> pattern(std::size_t  n,
                               std::uint8_t seed = 0) {
    std::vector<std::byte> v(n);
    for(std::size_t i = 0; i < n; ++i) { v[i] = static_cast<std::byte>((i * 7 + seed) & 0xff); }
    return v;
}

// Every check of this suite; main() runs it once for each place the peer's sequence numbers may lie.
// free_space() is the receive window, and TCP stores on its word: in every state of the arena - how many blocks are
// spare, how many the ring holds already and how full they are, the floor - push_back takes exactly what free_space()
// promised. A ring holding no block was promised one block more than grow() handed out once more than the floor was
// spare: grow() asks again after every block it takes, and the one it has just taken is no longer spare. On a board's
// sizing under load that was a short accept a few hundred times a run - and rcvNxt inside data a SACK block had
// reported, the peer's reason to send everything again.
// The same for a ring whose first take is `First` blocks (ResolvedTraits::tcpArenaRxFirst), and for one bounded to
// new blocks for its first `growUntil` octets (TcpConnection::sendGrowth; none: the whole ring).
// And for an arena that owes `Promised` blocks to reservations (BufferArena::owed), this ring's among them.
template<std::size_t Floor,
         std::size_t First    = 1,
         std::size_t Promised = 0>
[[nodiscard]] bool everyStateKeepsItsPromise() {
    using Slab = BufferArena<64, 8, false, Promised>;
    bool kept  = true;
    for(std::size_t taken = 0; taken <= 8; ++taken) {
        for(std::size_t reserved = 0; reserved <= 3; ++reserved) {
            for(std::size_t filled = 0; filled <= 2 * 64; filled += 32) {
                for(std::size_t growUntil = 0; growUntil <= 9 * 64; growUntil += 48) {
                    Slab a{};
                    for(std::size_t block = 0; block < taken; ++block) { (void)a.acquire(); }
                    ArenaRing<Slab, 8 * 64, 1, Floor, First> ring{};
                    ring.bind(a);
                    ring.setReserved(reserved);
                    ring.reserve();
                    auto const first = pattern(filled);
                    (void)ring.push_back(std::span<std::byte const>{first});
                    bool const bounded  = growUntil < 9 * 64;
                    auto const promised = bounded ? ring.freeSpace(growUntil) : ring.freeSpace();
                    auto const fill     = pattern(8 * 64, 3);
                    auto const accepted
                      = bounded ? ring.push_back(std::span<std::byte const>{fill}, growUntil)
                                : ring.push_back(std::span<std::byte const>{fill});
                    if(accepted != promised) {
                        std::printf(
                          "    floor %zu, first %zu, %zu blocks taken, %zu reserved, %zu in it, "
                          "growing "
                          "until %zu: promised %zu, took %zu\n",
                          Floor,
                          First,
                          taken,
                          reserved,
                          filled,
                          growUntil,
                          promised,
                          accepted);
                        kept = false;
                    }
                }
            }
        }
    }
    return kept;
}

void everyCheck() {
    using Arena = BufferArena<64, 16>;   // deliberately tiny: boundaries everywhere

    // ------------------------------------------------------------- the arena
    {
        Arena a{};
        check(a.available() == 16, "a fresh arena has every block free");
        auto const b1 = a.acquire();
        auto const b2 = a.acquire();
        check(b1 != Arena::invalid && b2 != Arena::invalid && b1 != b2,
              "acquire hands out distinct blocks");
        check(a.available() == 14, "and accounts for them");
        a.release(b1);
        a.release(b2);
        check(a.available() == 16, "release gives them back");

        // ---- the two functions where a mistake is memory corruption --------
        //
        // Everywhere else in this stack a wrong answer costs a packet. Here it
        // writes outside the arena's arrays, and since the arena is one static
        // allocation what it lands in is another connection's queue - visible
        // only as corrupt bytes on the wire, with nothing to trace them to.
        {
            // A block returned twice would push the free count past the end of
            // the free list. Worse than the write itself: the arena would then
            // hand the same block out to two connections at once.
            auto const b = a.acquire();
            a.release(b);
            auto const afterFirst = a.available();
            a.release(b);
            check(a.available() == afterFirst, "a block released twice is not counted twice");
            check(a.available() <= Arena::blockCount,
                  "and the free count never exceeds the number of blocks");

            // An index the arena does not own - the shape a corrupted or
            // uninitialised handle has.
            a.release(9999);
            check(a.available() == afterFirst, "a release of a foreign index is ignored");
            check(a.available() == 16, "and the arena is still whole afterwards");
        }
        {
            // Invalid is what acquire() returns on an empty arena. A caller that
            // forgets to check it and passes it straight to block_bytes_of would
            // otherwise read tens of kilobytes past the storage array.
            check(a.blockBytesOf(Arena::invalid).empty(),
                  "block_bytes_of(Invalid) is empty rather than a wild pointer");
            check(a.blockBytesOf(Arena::blockCount).empty(),
                  "so is the index one past the last block");
            auto const b = a.acquire();
            check(a.blockBytesOf(b).size() == Arena::blockBytes,
                  "while a real block still yields its full storage");
            a.release(b);
        }

        std::vector<std::uint16_t> all;
        while(true) {
            auto const b = a.acquire();
            if(b == Arena::invalid) { break; }
            all.push_back(b);
        }
        check(all.size() == 16, "the arena hands out exactly its capacity");
        check(a.acquire() == Arena::invalid, "and then reports exhaustion rather than failing");
        for(auto const b : all) { a.release(b); }
        check(a.available() == 16, "everything comes back");
    }

    // ------------------------------------------------- a queue across blocks
    {
        Arena                    a{};
        ArenaRing<Arena, 512, 1> r{};
        r.bind(a);

        check(r.empty(), "a new queue is empty");
        check(r.freeSpace() > 0, "and can accept data");

        // Deliberately not a multiple of the block size: every operation
        // straddles a boundary.
        auto const data = pattern(200);
        check(r.push_back(std::span<std::byte const>{data}) == 200,
              "a write spanning several blocks is accepted whole");
        check(r.size() == 200, "and is all there");

        std::array<std::byte, 200> out{};
        check(r.peek(0, std::span<std::byte>{out}) == 200, "peek returns everything");
        check(std::equal(out.begin(), out.end(), data.begin()),
              "and the bytes survive the block boundaries in order");

        // Partial peek from an offset that lands mid-block.
        std::array<std::byte, 50> mid{};
        check(r.peek(70, std::span<std::byte>{mid}) == 50, "peek from an offset works");
        check(std::equal(mid.begin(), mid.end(), data.begin() + 70), "and returns the right bytes");

        r.consume(100);
        check(r.size() == 100, "consume removes exactly what it was asked to");
        std::array<std::byte, 100> rest{};
        (void)r.peek(0, std::span<std::byte>{rest});
        check(std::equal(rest.begin(), rest.end(), data.begin() + 100),
              "what remains is the tail, still in order");
    }

    // -------------------------------------------------- blocks come back
    {
        Arena                    a{};
        ArenaRing<Arena, 512, 1> r{};
        r.bind(a);
        auto const before = a.available();

        auto const data = pattern(400);
        (void)r.push_back(std::span<std::byte const>{data});
        check(a.available() < before, "filling the queue takes blocks from the arena");

        r.consume(400);
        check(r.empty(), "the queue is empty again");
        check(a.available() == before - 1,
              "and gives its blocks back, keeping only the reservation");

        r.releaseAll();
        check(a.available() == before, "release_all returns even the reservation");
    }

    // ------------------------------------------------- an exhausted arena
    // Running dry must look like a full queue - backpressure - and never like
    // corruption or a lost byte.
    {
        Arena                     a{};
        ArenaRing<Arena, 4096, 0> big{};
        ArenaRing<Arena, 4096, 0> other{};
        big.bind(a);
        other.bind(a);

        auto const data = pattern(1024);
        auto const took = big.push_back(std::span<std::byte const>{data});
        check(took == 1024, "the first queue takes what it asked for");
        check(a.available() == 0, "which empties the arena");

        check(other.freeSpace() == 0, "a second queue reports no room, rather than lying");
        auto const denied = other.push_back(std::span<std::byte const>{data});
        check(denied == 0, "and accepts nothing");

        // What the first queue holds must be untouched by the failed write.
        std::array<std::byte, 1024> out{};
        check(big.peek(0, std::span<std::byte>{out}) == 1024, "the full queue still reads back");
        check(std::equal(out.begin(), out.end(), data.begin()), "with its data intact");

        big.consume(512);
        check(other.freeSpace() > 0, "draining one queue frees room for the other");
        check(other.push_back(std::span<std::byte const>{data}) > 0, "which can now accept data");
    }

    // ---------------------------------------------- the configured maximum
    // A queue must never advertise more than its window, however much arena
    // there is.
    {
        Arena                    a{};
        ArenaRing<Arena, 128, 0> small{};
        small.bind(a);
        check(small.freeSpace() == 128, "free space is capped at the configured maximum");
        auto const data = pattern(400);
        check(small.push_back(std::span<std::byte const>{data}) == 128,
              "and a larger write is truncated to it");
        check(small.freeSpace() == 0, "a full queue reports no room");
    }

    // --------------------------------- free_space must never over-promise
    // The bug this catches corrupted a TCP stream on hardware while every
    // other test passed. `head_` is the offset of the oldest byte inside the
    // first block; counting the bytes before it as free over-reports the room,
    // and TCP believes the number - it advances rcv_nxt by what it was told it
    // could store. The missing bytes come out of the middle of the stream.
    //
    // So: after every partial consume, whatever free_space() promises must be
    // exactly what push_back accepts.
    {
        Arena                    a{};
        ArenaRing<Arena, 512, 1> r{};
        r.bind(a);

        auto const filler = pattern(400, 1);
        for(int step = 0; step < 40; ++step) {
            // Leave the queue at an awkward offset inside its first block.
            (void)r.push_back(std::span<std::byte const>{filler});
            r.consume(37);   // never a multiple of the block size

            std::size_t const promised = r.freeSpace();
            auto const        probe    = pattern(promised + 64, 2);
            std::size_t const accepted
              = r.push_back(std::span<std::byte const>{probe.data(), promised});
            if(accepted != promised) {
                check(false, "free_space promised more than push_back accepted");
                break;
            }
            r.consume(r.size());
        }
        check(true, "free_space is exact after partial consumes at every offset");
    }

    // -------------------------------- the block index array is bounded twice
    // Each ring holds a static array of the block indices it owns, two bytes
    // per block. Sizing it by the window alone charges every connection for
    // blocks it could never obtain: no queue can hold more than the arena has,
    // because acquire() runs out first. A window far larger than the slab -
    // exactly what window scaling invites - would otherwise pay for hundreds of
    // unreachable entries per ring.
    {
        // Window smaller than the slab: the window is what binds.
        static_assert(ArenaRing<Arena, 512, 1>::maxBlocks == 8,
                      "a small window is bounded by the window");
        // Window larger than the slab: the arena is what binds. 4096/64 would
        // be 64 entries; the arena only has 16.
        static_assert(ArenaRing<Arena, 4096, 0>::maxBlocks == 16,
                      "a window larger than the arena is bounded by the arena");
        // Which shows up where it matters: past the slab size, raising the
        // window costs nothing at all.
        static_assert(sizeof(ArenaRing<Arena, 65536, 0>) == sizeof(ArenaRing<Arena, 4096, 0>),
                      "beyond the arena size the window must stop costing memory");
        check(true, "the block index array is bounded by the arena as well as the window");

        // And the bound must not cost capacity: a ring whose window exceeds the
        // arena must still be able to take the whole arena.
        Arena                     a{};
        ArenaRing<Arena, 4096, 0> r{};
        r.bind(a);
        auto const data = pattern(1024, 5);
        check(r.push_back(std::span<std::byte const>{data}) == 1024,
              "and a window-over-arena ring still fills the entire slab");
        std::array<std::byte, 1024> back{};
        check(r.peek(0, std::span<std::byte>{back}) == 1024
                && std::equal(back.begin(), back.end(), data.begin()),
              "with every byte readable through the wrapped index array");
        r.consume(1024);
        check(a.available() == 16, "and every block returned");
    }

    // ------------------------------------------------- churn, for leaks
    // The failure mode of an arena is gradual: a block that is not returned on
    // some path is invisible until the pool is dry. Cycle hard and check.
    {
        Arena      a{};
        auto const before = a.available();
        for(int round = 0; round < 200; ++round) {
            ArenaRing<Arena, 512, 1> r{};
            r.bind(a);
            auto const data = pattern(300, static_cast<std::uint8_t>(round));
            (void)r.push_back(std::span<std::byte const>{data});
            r.consume(150);
            (void)r.push_back(std::span<std::byte const>{data});
            r.clear();
            r.releaseAll();
        }
        check(a.available() == before, "200 fill/drain/destroy cycles leak no blocks");
    }

    // ============================================================ through TCP
    // The arena is only interesting if TCP is unaware of it. Same traffic, same
    // assertions as the contiguous rings - the connection must not be able to
    // tell which storage it has.
    {
        using NetFuzz::FuzzArenaTraits;
        using NetFuzz::FuzzClock;
        FuzzClock::reset();
        NetFuzz::ArenaLink link{};
        auto&              stack = link.stack;
        stack.host.secret        = NetFuzz::testKey(0x5eed + KvasirTcpTest::keySalt);
        (void)stack.tcpListen(8080);
        stack.arp.insert(Ipv4Address{"192.0.2.60"},
                         MacAddress{"02:00:00:00:00:02"},
                         FuzzClock::now());

        auto const deliver = [&](std::uint16_t              sport,
                                 std::uint32_t              seq,
                                 std::uint32_t              ack,
                                 std::uint8_t               flags,
                                 std::span<std::byte const> payload) {
            std::vector<std::byte> seg(20 + payload.size());
            storeBigEndian<std::uint16_t>(seg, 0, sport);
            storeBigEndian<std::uint16_t>(seg, 2, 8080);
            storeBigEndian<std::uint32_t>(seg, 4, seq + KvasirTcpTest::peerShift);
            storeBigEndian<std::uint32_t>(seg, 8, ack);
            seg[12] = static_cast<std::byte>(5 << 4);
            seg[13] = static_cast<std::byte>(flags);
            storeBigEndian<std::uint16_t>(seg, 14, 4096);
            storeBigEndian<std::uint16_t>(seg, 16, 0);
            storeBigEndian<std::uint16_t>(seg, 18, 0);
            if(!payload.empty()) { std::memcpy(seg.data() + 20, payload.data(), payload.size()); }
            IpAddr const               src{Ipv4Address{"192.0.2.60"}};
            IpAddr const               dst{Ipv4Address{"192.0.2.50"}};
            std::span<std::byte> const view{seg.data(), seg.size()};
            storeBigEndian<std::uint16_t>(seg,
                                          16,
                                          l4ChecksumIp(src,
                                                       dst,
                                                       std::to_underlying(IpProto::tcp),
                                                       std::span<std::byte const>{view}));
            stack.tcp.onSegment(L4In{src, dst, std::to_underlying(IpProto::tcp), view},
                                FuzzClock::now());
        };

        auto const find = [&](std::uint16_t sport) -> decltype(stack.tcp.conns.data()) {
            for(auto& c : stack.tcp.conns) {
                if(c.state != TcpState::closed && c.remotePort == sport) { return &c; }
            }
            return nullptr;
        };

        // Establish, then push data through and read it back out.
        deliver(40000, 1000, 0, tcp_flag::syn, {});
        deliver(40000, 1001, NetFuzz::halfOpenAck(stack, 40000).value_or(0), tcp_flag::ack, {});
        auto* c = find(40000);
        check(c != nullptr, "a connection is established on the arena-backed stack");
        if(c != nullptr) {
            check(c->state == TcpState::established, "and reaches Established");

            // More than one block's worth, deliberately not block-aligned.
            auto const payload = pattern(600, 3);
            deliver(40000,
                    1001,
                    c->sndNxt.value(),
                    tcp_flag::ack | tcp_flag::psh,
                    std::span<std::byte const>{payload});
            check(c->available() == 600, "data spanning blocks arrives intact");

            std::array<std::byte, 600> got{};
            auto const                 n = c->receive(std::span<std::byte>{got});
            check(n.size() == 600, "and the application reads all of it");
            check(std::equal(got.begin(), got.end(), payload.begin()), "byte for byte, in order");

            // Send in the other direction: the tx queue is arena-backed too.
            auto const out = pattern(700, 9);
            check(c->send(std::span<std::byte const>{out}) > 0,
                  "the send queue accepts data from an arena");
            auto const before = link.transmitted;
            stack.tcp.service(FuzzClock::now());
            check(link.transmitted > before, "and it goes out on the wire");
        }
    }

    // ------------------------------------- blocks return when connections do
    // The leak that matters: a connection that closes without giving its
    // blocks back starves every future connection.
    {
        using NetFuzz::FuzzClock;
        FuzzClock::reset();
        NetFuzz::ArenaLink link{};
        auto&              stack = link.stack;
        stack.host.secret        = NetFuzz::testKey(0x5eed2 + KvasirTcpTest::keySalt);
        (void)stack.tcpListen(8080);
        stack.arp.insert(Ipv4Address{"192.0.2.60"},
                         MacAddress{"02:00:00:00:00:02"},
                         FuzzClock::now());

        auto const handshake = [&](std::uint16_t sport) {
            std::vector<std::byte> seg(20);
            storeBigEndian<std::uint16_t>(seg, 0, sport);
            storeBigEndian<std::uint16_t>(seg, 2, 8080);
            storeBigEndian<std::uint32_t>(seg, 4, 2000 + KvasirTcpTest::peerShift);
            storeBigEndian<std::uint32_t>(seg, 8, 0);
            seg[12] = static_cast<std::byte>(5 << 4);
            seg[13] = static_cast<std::byte>(tcp_flag::syn);
            storeBigEndian<std::uint16_t>(seg, 14, 4096);
            storeBigEndian<std::uint16_t>(seg, 16, 0);
            IpAddr const               src{Ipv4Address{"192.0.2.60"}};
            IpAddr const               dst{Ipv4Address{"192.0.2.50"}};
            std::span<std::byte> const view{seg.data(), seg.size()};
            storeBigEndian<std::uint16_t>(seg,
                                          16,
                                          l4ChecksumIp(src,
                                                       dst,
                                                       std::to_underlying(IpProto::tcp),
                                                       std::span<std::byte const>{view}));
            stack.tcp.onSegment(L4In{src, dst, std::to_underlying(IpProto::tcp), view},
                                FuzzClock::now());
        };

        // Many more connections than the pool holds, each abandoned. If blocks
        // were not returned, later ones would find the arena empty.
        for(int round = 0; round < 40; ++round) {
            handshake(static_cast<std::uint16_t>(45000 + round));
            for(int i = 0; i < 40; ++i) { link.tick(std::chrono::milliseconds{500}); }
        }
        // A fresh connection must still work after all that churn: its
        // handshake completes, and the connection it becomes has room.
        handshake(46000);
        auto const next = NetFuzz::halfOpenAck(stack, 46000);
        if(next) {
            std::vector<std::byte> ack(20);
            storeBigEndian<std::uint16_t>(ack, 0, 46000);
            storeBigEndian<std::uint16_t>(ack, 2, 8080);
            storeBigEndian<std::uint32_t>(ack, 4, 2001 + KvasirTcpTest::peerShift);
            storeBigEndian<std::uint32_t>(ack, 8, *next);
            ack[12] = static_cast<std::byte>(5 << 4);
            ack[13] = static_cast<std::byte>(tcp_flag::ack);
            storeBigEndian<std::uint16_t>(ack, 14, 4096);
            IpAddr const               src{Ipv4Address{"192.0.2.60"}};
            IpAddr const               dst{Ipv4Address{"192.0.2.50"}};
            std::span<std::byte> const view{ack.data(), ack.size()};
            storeBigEndian<std::uint16_t>(ack,
                                          16,
                                          l4ChecksumIp(src,
                                                       dst,
                                                       std::to_underlying(IpProto::tcp),
                                                       std::span<std::byte const>{view}));
            stack.tcp.onSegment(L4In{src, dst, std::to_underlying(IpProto::tcp), view},
                                FuzzClock::now());
        }
        bool alive = false;
        for(auto const& c : stack.tcp.conns) {
            if(c.state == TcpState::established && c.remotePort == 46000 && c.receiveSpace() > 0) {
                alive = true;
            }
        }
        check(alive, "after 40 abandoned connections the arena still has room for a new one");
    }

    // ====================================================== borrowing views
    // The point of these is that no byte is copied between the application and
    // the queue. What they must not do is lose or duplicate data, and the
    // commit rules have to hold even when the queue is segmented.
    {
        using NetFuzz::FuzzClock;
        FuzzClock::reset();
        NetFuzz::ArenaLink link{};
        auto&              stack = link.stack;
        stack.host.secret        = NetFuzz::testKey(0xb0110 + KvasirTcpTest::keySalt);
        (void)stack.tcpListen(8080);
        stack.arp.insert(Ipv4Address{"192.0.2.60"},
                         MacAddress{"02:00:00:00:00:02"},
                         FuzzClock::now());

        auto const deliver = [&](std::uint16_t              sport,
                                 std::uint32_t              seq,
                                 std::uint32_t              ack,
                                 std::uint8_t               flags,
                                 std::span<std::byte const> payload) {
            std::vector<std::byte> seg(20 + payload.size());
            storeBigEndian<std::uint16_t>(seg, 0, sport);
            storeBigEndian<std::uint16_t>(seg, 2, 8080);
            storeBigEndian<std::uint32_t>(seg, 4, seq + KvasirTcpTest::peerShift);
            storeBigEndian<std::uint32_t>(seg, 8, ack);
            seg[12] = static_cast<std::byte>(5 << 4);
            seg[13] = static_cast<std::byte>(flags);
            storeBigEndian<std::uint16_t>(seg, 14, 4096);
            storeBigEndian<std::uint16_t>(seg, 16, 0);
            if(!payload.empty()) { std::memcpy(seg.data() + 20, payload.data(), payload.size()); }
            IpAddr const               src{Ipv4Address{"192.0.2.60"}};
            IpAddr const               dst{Ipv4Address{"192.0.2.50"}};
            std::span<std::byte> const view{seg.data(), seg.size()};
            storeBigEndian<std::uint16_t>(seg,
                                          16,
                                          l4ChecksumIp(src,
                                                       dst,
                                                       std::to_underlying(IpProto::tcp),
                                                       std::span<std::byte const>{view}));
            stack.tcp.onSegment(L4In{src, dst, std::to_underlying(IpProto::tcp), view},
                                FuzzClock::now());
        };

        deliver(40100, 5000, 0, tcp_flag::syn, {});
        deliver(40100, 5001, NetFuzz::halfOpenAck(stack, 40100).value_or(0), tcp_flag::ack, {});
        decltype(stack.tcp.conns.data()) c = nullptr;
        for(auto& x : stack.tcp.conns) {
            if(x.remotePort == 40100) { c = &x; }
        }
        check(c != nullptr, "connection for the view tests is up");
        if(c != nullptr) {
            // A payload that certainly spans several 128-byte arena blocks.
            auto const payload = pattern(500, 11);
            deliver(40100,
                    5001,
                    c->sndNxt.value(),
                    tcp_flag::ack | tcp_flag::psh,
                    std::span<std::byte const>{payload});

            // Read it back through views, looping over the contiguous runs.
            std::vector<std::byte> gathered;
            while(auto in = c->receiveView()) {
                gathered.insert(gathered.end(), in.bytes().begin(), in.bytes().end());
                in.commit();
            }
            check(gathered.size() == payload.size(),
                  "views hand back every received byte across block boundaries");
            check(std::equal(gathered.begin(), gathered.end(), payload.begin()),
                  "and in the order they arrived");
            check(c->available() == 0, "committing a view consumes the bytes");

            // A read view consumes what it handed out when it dies. That is
            // what makes `while(auto in = ...)` terminate: a view that needed
            // an explicit commit would re-offer the same bytes forever if the
            // caller forgot, which hangs rather than stalls.
            deliver(40100,
                    5001 + 500,
                    c->sndNxt.value(),
                    tcp_flag::ack | tcp_flag::psh,
                    std::span<std::byte const>{payload});
            auto const  before  = c->available();
            std::size_t offered = 0;
            {
                auto const in = c->receiveView();
                check(static_cast<bool>(in), "a view is offered");
                offered = in.size();
                // no explicit commit
            }
            check(c->available() == before - offered,
                  "a read view consumes what it offered, with no explicit commit");

            // Partial commit takes exactly that much and re-offers the rest.
            {
                auto const remaining = c->available();
                {
                    auto in = c->receiveView();
                    in.commit(10);
                }
                check(c->available() == remaining - 10,
                      "a partial commit consumes exactly that much");
            }

            // keep() puts everything back, for a reader that cannot deal with
            // the data yet.
            {
                auto const remaining = c->available();
                {
                    auto in = c->receiveView();
                    in.keep();
                }
                check(c->available() == remaining, "keep() consumes nothing");
            }

            // Drain the rest so the send tests start clean.
            while(auto in = c->receiveView()) { in.commit(); }

            // The hazard that auto-commit creates, and the discipline that
            // avoids it. A read view abandoned mid-loop takes its bytes with
            // it - which is right for "I read them" and wrong for "I could not
            // send them". Acquiring the write view FIRST makes every exit safe,
            // because a write view queues nothing unless committed.
            {
                deliver(40100,
                        5001 + 1000,
                        c->sndNxt.value(),
                        tcp_flag::ack | tcp_flag::psh,
                        std::span<std::byte const>{payload});
                auto const queued = c->available();

                // Wrong order: bail out with a live read view.
                {
                    auto const in = c->receiveView();
                    // pretend the send queue was full and we gave up here
                }
                check(c->available() < queued,
                      "abandoning a read view consumes its bytes - this is the hazard");

                // Right order, or an explicit keep(): nothing is lost.
                auto const left = c->available();
                {
                    auto in = c->receiveView();
                    in.keep();
                }
                check(c->available() == left, "keep() on the bail-out path loses nothing");
                while(auto in = c->receiveView()) { in.commit(); }
            }

            // ---- write views -------------------------------------------
            auto const beforeTx = c->sendSpace();
            {
                auto out = c->sendView();
                check(static_cast<bool>(out), "a write view offers space");
                auto const bytes = out.bytes();
                for(std::size_t i = 0; i < bytes.size(); ++i) {
                    bytes[i] = static_cast<std::byte>(i & 0xff);
                }
                out.commit(bytes.size());
            }
            check(c->sendSpace() < beforeTx, "committed bytes are queued for sending");

            auto const             queued = beforeTx - c->sendSpace();
            std::vector<std::byte> readback(queued);
            (void)c->tx.peek(0, std::span<std::byte>{readback});
            bool ok = true;
            for(std::size_t i = 0; i < queued; ++i) {
                if(readback[i] != static_cast<std::byte>(i & 0xff)) { ok = false; }
            }
            check(ok, "what the application wrote in place is what is queued");

            {
                auto const out = c->sendView();
                (void)out;   // no commit
            }
            check(beforeTx - c->sendSpace() == queued, "an uncommitted write view queues nothing");
        }
    }

    // ==================================================== hybrid receive queue
    // Large segments are kept in the packet they arrived in; small ones are
    // copied into the ring. What must hold either way is that the stream reads
    // back byte for byte, in order, across the boundary between the two.
    {
        using Ring  = Kvasir::Net::ByteRing<4096>;
        using Queue = Kvasir::Net::HybridRxQueue<Ring, NetFuzz::FuzzTraits, 4096, 4, 512>;

        NetFuzz::NullLink const link{};   // for its pool
        auto&                   pool = *link.stack.host.pool;

        Queue q{};
        check(q.empty() && q.freeSpace() == 4096, "a new queue is empty and open");

        // A small run: copied.
        auto const small = pattern(100, 1);
        check(q.push_back(std::span<std::byte const>{small}) == 100, "small data is accepted");
        check(q.retained() == 0, "and is copied, not kept");

        // A large run in a packet: kept.
        auto const large = pattern(1000, 2);
        auto       pkt   = pool.allocate(large.size());
        check(static_cast<bool>(pkt), "a packet is available");
        std::ranges::copy(large, pkt.data().begin());
        check(q.tryPushPacket(std::move(pkt), large.size()), "large data is kept");
        check(q.retained() == 1, "the packet is held, not copied");

        // More small data after it.
        auto const tail = pattern(50, 3);
        check(q.push_back(std::span<std::byte const>{tail}) == 50, "more small data is accepted");

        check(q.size() == 1150, "the queue totals every run");

        // The whole stream must read back in arrival order.
        std::vector<std::byte> got(1150);
        check(q.peek(0, std::span<std::byte>{got}) == 1150, "peek returns the whole stream");
        bool const order = std::equal(small.begin(), small.end(), got.begin())
                        && std::equal(large.begin(), large.end(), got.begin() + 100)
                        && std::equal(tail.begin(), tail.end(), got.begin() + 1100);
        check(order, "copied and kept runs read back in the order they arrived");

        // And through the borrowing interface, one contiguous run at a time.
        std::vector<std::byte> walked;
        while(true) {
            auto const run = q.readable();
            if(run.empty()) { break; }
            walked.insert(walked.end(), run.begin(), run.end());
            q.consume(run.size());
        }
        check(walked.size() == 1150, "readable() walks the whole stream");
        check(std::equal(walked.begin(), walked.end(), got.begin()),
              "and yields the same bytes as peek");
        check(q.retained() == 0, "consuming a kept run hands its packet back");

        // A segment below the threshold is refused by the zero-copy path, so
        // the caller copies it - the fallback must not lose data.
        auto smallPkt = pool.allocate(64);
        check(!q.tryPushPacket(std::move(smallPkt), 64),
              "a segment below the threshold is not kept");

        // Budget: kept bytes count against the same window as copied ones.
        Queue q2{};
        auto  big = pool.allocate(1000);
        check(q2.tryPushPacket(std::move(big), 1000), "a packet is kept");
        check(q2.freeSpace() == 4096 - 1000, "kept bytes count against the advertised window");
    }

    // ------------------------------------------------- the starvation floor
    //
    // The arena is first-come without this: a queue that grows to its window
    // takes every block, and the next connection to establish finds an empty
    // slab. It is not merely slowed - `reserve()` gives up silently, and
    // `free_space()` on a queue holding no block IS what the arena has spare,
    // so it can never accept a single byte however long it waits. On hardware
    // that was a download the device accepted and never sourced.
    {
        using Slab = BufferArena<64, 8>;
        Slab a{};

        // Floor 2: a queue holding storage may not take the last two blocks.
        ArenaRing<Slab, 8 * 64, 1, 2> greedy{};
        greedy.bind(a);
        greedy.setReserved(1);
        greedy.reserve();

        auto const fill = pattern(8 * 64);
        auto const took = greedy.push_back(std::span<std::byte const>{fill});
        check(took == 6 * 64, "a queue stops growing at the floor rather than at the last block");
        check(a.available() == 2, "so the floor is still there afterwards");
        check(greedy.freeSpace() == 0, "and the greedy queue is told it is full");

        // The newcomer: no blocks at all, which is the case that cannot wait.
        ArenaRing<Slab, 8 * 64, 1, 2> newcomer{};
        newcomer.bind(a);
        newcomer.setReserved(1);
        newcomer.reserve();
        check(newcomer.freeSpace() >= 64, "a queue holding nothing can still take its first block");
        auto const some = pattern(64, 9);
        check(newcomer.push_back(std::span<std::byte const>{some}) == 64,
              "and can therefore accept data while the arena is under pressure");

        // free_space() is the receive window: it must never promise room that
        // grow() would then refuse.
        ArenaRing<Slab, 8 * 64, 1, 2> third{};
        third.bind(a);
        auto const promised = third.freeSpace();
        auto const accepted = third.push_back(std::span<std::byte const>{fill});
        check(accepted == promised,
              "free_space() promises exactly what the floor lets the queue take");

        // Floor 0 keeps the old behaviour for anyone who has not set one.
        Slab                          b{};
        ArenaRing<Slab, 8 * 64, 1, 0> unbounded{};
        unbounded.bind(b);
        check(unbounded.push_back(std::span<std::byte const>{fill}) == 8 * 64,
              "with no floor a queue may still take the whole arena");
    }
    check(everyStateKeepsItsPromise<0>() && everyStateKeepsItsPromise<1>()
            && everyStateKeepsItsPromise<2>() && everyStateKeepsItsPromise<3>(),
          "in every state of the arena push_back takes what free_space() said");
    check(everyStateKeepsItsPromise<0, 2>() && everyStateKeepsItsPromise<2, 2>()
            && everyStateKeepsItsPromise<3, 2>() && everyStateKeepsItsPromise<4, 2>()
            && everyStateKeepsItsPromise<1, 3>() && everyStateKeepsItsPromise<4, 3>()
            && everyStateKeepsItsPromise<6, 5>(),
          "and so it does for a first take of two, three or five blocks");

    check(everyStateKeepsItsPromise<0, 1, 3>() && everyStateKeepsItsPromise<1, 1, 4>()
            && everyStateKeepsItsPromise<2, 1, 3>() && everyStateKeepsItsPromise<2, 2, 4>()
            && everyStateKeepsItsPromise<2, 3, 5>() && everyStateKeepsItsPromise<0, 2, 8>(),
          "and beside blocks owed to reservations");

    // ------------------------------------- what is promised stays for whom it was promised to
    // Two connections' rings reserve a block each: four blocks promised of twelve, over a floor of two.
    {
        using Slab      = BufferArena<64, 12, false, 4>;
        using Ring      = ArenaRing<Slab, 12 * 64, 0, 2>;
        auto const fill = pattern(12 * 64, 11);
        auto const take = [&](Ring& ring, std::size_t octets) {
            return ring.push_back(std::span<std::byte const>{fill}.first(octets));
        };
        auto const reserving = [](Ring& ring, Slab& slab, std::size_t blocks) {
            ring.bind(slab);
            ring.setReserved(blocks);
            ring.reserve();
        };

        Slab a{};
        check(a.owed() == 4, "nobody holds a promised block: all of them are owed");
        Ring unread{};
        reserving(unread, a, 1);
        check(a.owed() == 3 && a.available() == 11, "a reservation taken is owed no more");
        check(unread.freeSpace() == 7 * 64 && take(unread, 12 * 64) == 7 * 64 && a.available() == 5
                && a.owed() == 3,
              "a ring that grows for as long as it may leaves the floor and what is owed");
        check(unread.freeSpace() == 0, "and offers no more");

        // Two that hold nothing and have no reservation spend the floor.
        std::array<Ring, 2> late{};
        for(auto& ring : late) {
            ring.bind(a);
            check(ring.freeSpace() == 64 && Ring::freshFreeSpace(a) == 64 && take(ring, 200) == 64,
                  "a ring holding nothing gets a block, and no second");
        }
        check(a.available() == 3 && a.owed() == 3,
              "the floor is spent, the promised blocks are there");
        Ring third{};
        third.bind(a);
        check(third.freeSpace() == 0 && take(third, 1) == 0,
              "for those they are promised to: a third that has no reservation waits");
        check(Ring::freshFreeSpace(a) == 64, "a connection that is let in is offered its block");

        std::array<Ring, 3> promised{};
        for(auto& ring : promised) {
            reserving(ring, a, 1);
            check(ring.blocksHeld() == 1, "a ring with a reservation finds its block");
        }
        check(a.available() == 0 && a.owed() == 0, "all of them taken, nothing is owed");
        check(Ring::freshFreeSpace(a) == 0, "and with none spare nothing is promised");

        // Whatever way a reserved block goes back, it is owed again - or no longer promised to that ring.
        check(take(promised[0], 64) == 64, "a reserved block filled");
        promised[0].consume(64);
        check(promised[0].blocksHeld() == 0 && a.available() == 1 && a.owed() == 1
                && unread.freeSpace() == 0,
              "read out and gone back: owed again, and no grown ring's");
        promised[0].reserve();
        check(promised[0].blocksHeld() == 1 && a.owed() == 0, "until the ring takes it again");
        promised[1].releaseAll();
        check(a.available() == 1 && a.owed() == 1,
              "a ring that gives everything back is owed its block");
        promised[2].setReserved(0);
        check(a.available() == 2 && a.owed() == 2, "a reservation given up is the next ring's");
        unread.setReserved(0);
        check(unread.blocksHeld() == 7 && a.owed() == 3,
              "given up by a full ring, its block is one it borrowed");
        unread.setReserved(1);
        check(a.owed() == 2, "and reserved again, its own");

        // Past the promised blocks and the floor everything is lent, as before.
        unread.consume(7 * 64);
        for(auto& ring : late) { ring.releaseAll(); }
        check(
          a.available() == 11 && a.owed() == 3 && unread.freeSpace() == 7 * 64,
          "read out, it may take its own block again, and six above the floor and the other two");
    }
    // A pair kept beside the promised ones, for one connection.
    {
        using Slab      = BufferArena<64, 12, false, 4>;
        using Ring      = ArenaRing<Slab, 12 * 64, 0, 2>;
        auto const fill = pattern(12 * 64, 12);
        Slab       a{};
        check(a.kept() == 0, "nothing is kept unless it is asked for");
        a.keepPair();
        check(a.kept() == 2 && a.owed() == 4, "the pair is kept beside what is owed");
        Ring unread{};
        unread.bind(a);
        unread.setReserved(1);
        check(unread.push_back(std::span<std::byte const>{fill}) == 7 * 64 && a.available() == 5,
              "a ring grows down to the floor: the pair is of it");
        Ring late{};
        late.bind(a);
        check(late.freeSpace() == 0, "a ring without a reservation gets no block of the pair");
        std::array<Ring, 2> session{};
        for(auto& ring : session) {
            ring.bind(a);
            ring.setReserved(1, true);
            ring.reserve();
        }
        check(session[0].blocksHeld() == 1 && session[1].blocksHeld() == 1 && a.kept() == 0
                && a.owed() == 3,
              "the connection it is for holds it, and what the others are owed stays");
        session[0].releaseAll();
        check(a.kept() == 1 && late.freeSpace() == 0, "a block given back is kept again");
        session[0].setReserved(0);
        session[1].setReserved(0);
        check(a.kept() == 2 && a.owed() == 3 && a.available() == 5,
              "and once the connection has ended, both are");
        Ring other{};
        other.bind(a);
        other.setReserved(1);
        other.reserve();
        check(a.owed() == 2 && a.kept() == 2, "a promised block taken is none of the pair");
        other.setReserved(1, true);
        check(a.owed() == 3 && a.kept() == 1, "until it is reserved as one");
    }
    // Its own block and what is lent beside it, counted as they are taken: with one more spare than is owed a ring that
    // holds nothing gets its own.
    {
        using Slab = BufferArena<64, 12, false, 4>;
        Slab                           a{};
        ArenaRing<Slab, 12 * 64, 0, 2> ring{};
        ring.bind(a);
        ring.setReserved(1);
        for(int i = 0; i < 7; ++i) { (void)a.acquire(); }
        check(a.available() == 5 && a.owed() == 4 && ring.freeSpace() == 64
                && ring.push_back(std::span<std::byte const>{pattern(200, 13)}) == 64,
              "a ring that has not taken its block yet is offered that one and none of the floor");
    }
    // One of the pair is not among the owed: a ring of the service class that has not taken its own yet is offered
    // what grow() gives, whatever is spare. Counted as one fewer owed it was offered a block more, and an
    // acknowledgement stopped inside data a SACK block had reported (fuzz_tcp_service).
    {
        using Slab      = BufferArena<64, 16, false, 4>;
        using Ring      = ArenaRing<Slab, 16 * 64, 0, 2, 2>;
        auto const fill = pattern(16 * 64, 14);
        bool       same = true;
        for(int taken = 0; taken <= 16; ++taken) {
            for(bool const ofPair : {false, true}) {
                Slab a{};
                a.keepPair();
                for(int i = 0; i < taken; ++i) { (void)a.acquire(); }
                Ring ring{};
                ring.bind(a);
                ring.setReserved(1, ofPair);
                std::size_t const promised = ring.freeSpace();
                same = same && ring.push_back(std::span<std::byte const>{fill}) == promised;
            }
        }
        check(same, "a ring that has not taken its block of the pair is offered what it gets");
    }
    // A reservation of two blocks, half taken: the second is there below the floor as well.
    {
        using Slab = BufferArena<64, 8, false, 4>;
        Slab                          a{};
        ArenaRing<Slab, 8 * 64, 0, 2> ring{};
        ring.bind(a);
        ring.setReserved(2);
        std::array<std::uint16_t, 7> others{};
        for(auto& block : others) { block = a.acquire(); }
        ring.reserve();
        check(ring.blocksHeld() == 1 && a.owed() == 3 && ring.freeSpace() == 64,
              "one block spare: half of a reservation of two");
        a.release(others[0]);
        check(ring.freeSpace() == 2 * 64, "the next one is the other half, whatever the floor");
        ring.reserve();
        check(ring.blocksHeld() == 2 && a.owed() == 2 && a.available() == 0, "and is taken");
        a.release(others[1]);
        check(ring.freeSpace() == 2 * 64, "a third is not");
    }

    // ------------------------------------- the first take rounded up to a segment
    // A receive ring whose block is smaller than a segment takes the blocks of one from the floor
    // (ResolvedTraits::tcpArenaRxFirst): one block of 1 KiB backs no segment of 1448 octets. The floor's last two stay
    // for rings holding nothing (ArenaRing::newcomerBlocks). Here a first take of two over a floor of four.
    {
        using Slab         = BufferArena<64, 8>;
        using Segment      = ArenaRing<Slab, 8 * 64, 0, 4, 2>;
        auto const takeAll = [](Slab& slab, std::size_t left) {
            while(slab.available() > left) { (void)slab.acquire(); }
        };
        auto const fill = pattern(8 * 64, 5);

        Slab a{};
        takeAll(a, 4);
        Segment empty{};
        empty.bind(a);
        check(empty.freeSpace() == 2 * 64 && Segment::freshFreeSpace(a) == 2 * 64,
              "at the floor, an empty ring may take its first two blocks");
        check(empty.push_back(std::span<std::byte const>{fill}) == 2 * 64 && a.available() == 2,
              "and takes them, and no third");

        Slab b{};
        takeAll(b, 5);
        Segment half{};
        half.bind(b);
        half.setReserved(1);
        half.reserve();
        check(b.available() == 4 && half.freeSpace() == 2 * 64,
              "a ring holding one of its two may take the second from the floor");
        takeAll(b, 3);
        check(half.freeSpace() == 2 * 64, "with three left as well");
        takeAll(b, 2);
        check(half.freeSpace() == 64, "but not one of the last two");
        check(half.push_back(std::span<std::byte const>{fill}) == 64 && b.available() == 2,
              "and does not take one");
        Segment late{};
        late.bind(b);
        check(late.freeSpace() == 64 && Segment::freshFreeSpace(b) == 64,
              "an empty ring may take one of the last two");
        takeAll(b, 1);
        check(late.freeSpace() == 64 && Segment::freshFreeSpace(b) == 64, "and the last");
        takeAll(b, 0);
        check(Segment::freshFreeSpace(b) == 0, "with none spare, it is promised nothing");

        Slab c{};
        takeAll(c, 4);
        ArenaRing<Slab, 8 * 64, 0, 4> one{};
        one.bind(c);
        check(one.freeSpace() == 64, "a first take of one block: one from the floor");

        Slab d{};
        takeAll(d, 5);
        Segment above{};
        above.bind(d);
        check(above.freeSpace() == 2 * 64,
              "one block above the floor, an empty ring may still take two: the more of the rules");
        takeAll(d, 3);
        check(ArenaRing<Slab, 8 * 64, 0, 1, 3>::freshFreeSpace(d) == 2 * 64,
              "over a floor of one, a first take of three leaves that one");
    }

    // ------------------------------------- a grown ring leaves the rest of a first take
    // A connection takes a block for either ring before its receive ring asks for the rest of a segment. Rings grown
    // down to a floor of four left it two, the ones an empty ring alone takes: its receive ring stayed at one block.
    // So a ring holding two first takes stops one block higher (ArenaRing::grownFloor).
    {
        using Slab      = BufferArena<64, 16>;
        using Segment   = ArenaRing<Slab, 16 * 64, 0, 4, 2>;
        auto const fill = pattern(16 * 64, 9);

        Slab    a{};
        Segment unread{};
        unread.bind(a);
        check(unread.push_back(std::span<std::byte const>{fill}) == 11 * 64 && a.available() == 5,
              "a ring that grows for as long as it may leaves the floor and one block");

        ArenaRing<Slab, 16 * 64, 0, 4> sending{};
        sending.bind(a);
        sending.setReserved(1);
        sending.reserve();
        Segment receiving{};
        receiving.bind(a);
        receiving.setReserved(1);
        receiving.reserve();
        check(a.available() == 3 && receiving.freeSpace() == 2 * 64,
              "a connection that comes then: a block for either ring, and the rest of a segment");
        check(receiving.push_back(std::span<std::byte const>{fill}) == 2 * 64
                && a.available() == ArenaRing<Slab, 16 * 64>::newcomerBlocks,
              "which leaves the next one its two blocks");

        // Eight blocks spare: a ring holding nothing takes four, down to the floor, and stops.
        Slab                         b{};
        std::array<std::uint16_t, 8> others{};
        for(auto& block : others) { block = b.acquire(); }
        Segment small{};
        small.bind(b);
        check(small.push_back(std::span<std::byte const>{fill}) == 4 * 64 && b.available() == 4,
              "a ring holding less than two first takes grows to the floor");
        b.release(others[0]);
        check(b.available() == 5 && small.freeSpace() == 0, "holding two, not from one above it");
        b.release(others[1]);
        check(small.freeSpace() == 64, "but from two above it");

        // Without a floor there is none to stop above, and a first take of one block stops at the floor.
        Slab                              c{};
        ArenaRing<Slab, 16 * 64, 0, 0, 2> noFloor{};
        noFloor.bind(c);
        check(noFloor.push_back(std::span<std::byte const>{fill}) == 16 * 64,
              "no floor: every block");
        Slab                           d{};
        ArenaRing<Slab, 16 * 64, 0, 4> one{};
        one.bind(d);
        check(one.push_back(std::span<std::byte const>{fill}) == 12 * 64 && d.available() == 4,
              "a first take of one block: down to the floor");
    }

    // ---------------------------------- growth bounded to the queue's first octets
    // A send ring takes new blocks only for octets up to a segment past the peer's right edge
    // (TcpConnection::sendGrowth); past that it fills what it holds.
    {
        Arena                       a{};
        ArenaRing<Arena, 8 * 64, 1> ring{};
        ring.bind(a);
        ring.reserve();
        check(ring.freeSpace(100) == 2 * 64,
              "new blocks for the first 100 octets: two blocks of room");
        auto const fill = pattern(8 * 64, 7);
        check(ring.push_back(std::span<std::byte const>{fill}, 100) == 2 * 64
                && ring.blocksHeld() == 2,
              "and two blocks taken, the queue full up to them");
        check(ring.freeSpace(0) == 0 && ring.writable(0).empty(),
              "bounded below what it holds: no new block, no room past the last");
        ring.consume(64 + 10);   // the first block goes back; 54 octets left, from 10 into the next
        check(
          ring.blocksHeld() == 1 && ring.freeSpace(50) == 0,
          "the bound counts from the queue's head: 50 octets past it lie in the block it holds");
        check(ring.freeSpace(64) == 64, "64 octets past it reach a second block");
        check(ring.writable(64).size() == 64 && ring.blocksHeld() == 2, "which writable() takes");
        check(ring.freeSpace() == 64 + 6 * 64, "unbounded, every block the window allows");
    }

    // ---------------------------------- a reservation that goes while octets are unread
    // The blocks go back that no octet lies in; those the queue lies in stay until it is read. One block a ring is
    // the case where there is never such a block.
    {
        Arena                       a{};
        ArenaRing<Arena, 8 * 64, 1> ring{};
        ring.bind(a);
        ring.setReserved(3);
        ring.reserve();
        auto const octets = pattern(64 + 20, 3);
        ring.push_back(octets);
        ring.consume(30);   // from octet 30 of the first block to octet 20 of the second
        ring.setReserved(3);
        check(ring.blocksHeld() == 3 && a.available() == 13,
              "a reservation that stays keeps its empty block");
        ring.setReserved(0);
        check(ring.blocksHeld() == 2 && a.available() == 14,
              "one that goes gives back the block nothing lies in, and only that");
        std::vector<std::byte> rest(54);
        check(ring.peek(0, rest) == 54 && std::ranges::equal(rest, std::span{octets}.subspan(30)),
              "what is unread is whole");
        ring.consume(34);
        check(ring.blocksHeld() == 1, "the first block goes as it is read");
        ring.consume(20);
        check(ring.blocksHeld() == 0 && a.available() == 16,
              "and the last one with the last octet");
    }
}

}   // namespace

int main() {
    std::printf("buffer arena tests\n");
    KvasirTcpTest::forEachPeerShift(everyCheck);

    std::printf(failures ? "\nFAILED: %d check(s)\n" : "\nall checks passed\n", failures);
    return failures == 0 ? 0 : 1;
}

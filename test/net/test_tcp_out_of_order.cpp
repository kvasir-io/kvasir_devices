// The out-of-order receive cache and the SACK blocks it reports.
//
// Untested, and it is the part of TCP where a bug is both hard to see and
// expensive. Every rule in it is a resource decision made against an adversary
// who chooses the sequence numbers:
//
//   * the blocks are POOLED across every connection, so one connection that
//     parks freely starves the others - and the transmit path, which needs
//     packets more than a held-back segment does;
//   * the cache is finite, so something has to be evicted, and evicting the
//     wrong thing turns one loss into a stall;
//   * what it holds is reported to the peer as SACK, and a wrong block asks
//     for the wrong retransmission.
//
// None of that fails loudly. It shows up as throughput that is fine on a clean
// bench and collapses on a lossy link, which is exactly the condition the code
// exists for and the hardest one to reproduce deliberately.
//
// The cache is driven directly against a stub connection rather than through
// the TCP engine. It only needs two things from a connection - `rcv_nxt` and a
// receive queue - and a stub makes the sequence arithmetic explicit instead of
// something to be arranged by getting a real handshake into the right state.
#include "HostEnvironment.hpp"
#include "kvasir/Net/TcpOutOfOrder.hpp"

#include <cstdio>
#include <span>
#include <string>
#include <vector>

namespace {

int failures = 0;
int checks   = 0;

void check(bool               ok,
           std::string const& what) {
    ++checks;
    if(!ok) {
        std::printf("    [FAIL] %s\n", what.c_str());
        ++failures;
    }
}

void checkEqual(long               got,
                long               want,
                std::string const& what) {
    ++checks;
    if(got != want) {
        std::printf("    [FAIL] %s (got %ld, want %ld)\n", what.c_str(), got, want);
        ++failures;
    }
}

using namespace Kvasir::Net;

// The cache refuses to park with fewer than OooPoolReserve packets left, so a
// pool must be big enough to fill the cache BEFORE that reserve bites -
// otherwise the eviction policy is unreachable and a test of it silently
// measures the reserve instead. FuzzTraits has 8 packets against a reserve of
// 6, which is two blocks.
struct OooSizing : Kvasir::Net::BaseNetTraits {
    static constexpr Kvasir::Net::TcpSizing    tcp{.connections = 4,
                                                   .listeners   = 2,
                                                   .rxBytes     = 1024,
                                                   .txBytes     = 1024,
                                                   .oooBlocks   = 8};
    static constexpr Kvasir::Net::PacketSizing packets{.count = 32, .largeSlots = 1};
};

using FuzzTraits = Kvasir::Net::ResolvedTraits<OooSizing>;

// The receive queue, reduced to what the cache actually uses: how much room is
// left, and how much it really took. The gap between those two is the bug the
// `drain` comment describes at length, so the stub can be told to take less
// than it promised.
struct StubQueue {
    std::vector<std::byte> stored;
    std::size_t            capacity{4096};
    std::size_t            acceptAtMost{~std::size_t{0}};

    [[nodiscard]] std::size_t freeSpace() const {
        return capacity > stored.size() ? capacity - stored.size() : 0;
    }

    std::size_t push_back(std::span<std::byte const> data) {
        std::size_t const take = std::min({data.size(), freeSpace(), acceptAtMost});
        stored.insert(stored.end(), data.begin(), data.begin() + static_cast<long>(take));
        return take;
    }
};

struct StubConn {
    Seq       rcvNxt{1000};
    StubQueue rx{};

    std::size_t queueReceived(std::span<std::byte const> octets) { return rx.push_back(octets); }
};

using Cache = TcpOutOfOrder<FuzzTraits, StubConn, 4>;

// A fixture owning the pool the cache borrows from.
struct Fixture {
    // PacketPool's defaulted constructor leaves the slot storage uninitialized and this fixture has a
    // constructor: only `{}` zero-fills it.
    // value-initialization is not redundant here
    PacketPool<FuzzTraits>  pool{};
    HostContext<FuzzTraits> host{NetFuzz::testKey()};
    Cache                   cache{};

    Fixture() { host.pool = &pool; }

    Fixture(Fixture const&)            = delete;
    Fixture& operator=(Fixture const&) = delete;

    // `length` bytes whose first byte is `tag`, so a delivered stream can be
    // traced back to the segment it came from.
    [[nodiscard]] static std::vector<std::byte> segment(std::size_t length,
                                                        std::byte   tag) {
        std::vector<std::byte> data(length, tag);
        return data;
    }

    void park(StubConn&     connection,
              std::uint32_t seq,
              std::size_t   length,
              std::byte     tag) {
        auto const data = segment(length, tag);
        cache.park(host, connection, Seq{seq}, std::span<std::byte const>{data});
    }

    // Hold packets so the pool is left with exactly `remaining` free.
    std::vector<Packet<FuzzTraits>> drainPoolTo(std::size_t remaining) {
        std::vector<Packet<FuzzTraits>> held;
        while(pool.available() > remaining) {
            auto packet = pool.allocate(64);
            if(!packet) { break; }
            held.push_back(std::move(packet));
        }
        return held;
    }
};

// ---------------------------------------------------------------------------

void testParkingAndDrainingInOrder() {
    Fixture  f;
    StubConn c;

    // A hole at 1000, then the two segments after it.
    f.park(c, 1100, 100, std::byte{0xbb});
    f.park(c, 1200, 100, std::byte{0xcc});
    f.cache.drain(f.host, c);
    check(c.rx.stored.empty(), "nothing is delivered while the hole is still open");

    // The hole is filled by the in-order path, which the engine would do; then
    // the parked blocks become deliverable.
    c.rcvNxt = Seq{1100};
    f.cache.drain(f.host, c);
    checkEqual(static_cast<long>(c.rx.stored.size()),
               200,
               "both parked segments are delivered once the hole closes");
    checkEqual(static_cast<long>(c.rcvNxt.value()), 1300, "and rcv_nxt advances over them");
    check(c.rx.stored.front() == std::byte{0xbb} && c.rx.stored.back() == std::byte{0xcc},
          "in sequence order, not arrival order");
}

void testADuplicateIsNotParkedTwice() {
    Fixture    f;
    StubConn   c;
    auto const before = f.pool.available();

    f.park(c, 1100, 100, std::byte{0xbb});
    auto const afterFirst = f.pool.available();
    f.park(c, 1100, 100, std::byte{0xbb});

    checkEqual(static_cast<long>(f.pool.available()),
               static_cast<long>(afterFirst),
               "re-parking the same segment consumes no second packet");
    check(afterFirst < before, "the first one did take a packet");
}

void testStaleBlocksAreDiscardedOnDrain() {
    Fixture  f;
    StubConn c;
    f.park(c, 1100, 100, std::byte{0xbb});
    auto const parked = f.pool.available();

    // The in-order path overtook this block entirely - a retransmission that
    // arrived after the original.
    c.rcvNxt = Seq{1300};
    f.cache.drain(f.host, c);
    check(f.pool.available() > parked,
          "a block wholly below rcv_nxt is discarded and its packet returned");
    check(c.rx.stored.empty(), "and nothing stale is delivered");
}

void testAPartiallyStaleBlockDeliversOnlyTheNewPart() {
    Fixture  f;
    StubConn c;
    f.park(c, 1100, 100, std::byte{0xbb});

    // rcv_nxt lands in the middle of the parked block: 40 bytes already seen.
    c.rcvNxt = Seq{1140};
    f.cache.drain(f.host, c);
    checkEqual(static_cast<long>(c.rx.stored.size()),
               60,
               "only the bytes past rcv_nxt are delivered");
    checkEqual(static_cast<long>(c.rcvNxt.value()), 1200, "and rcv_nxt advances by exactly those");
}

void testAFullReceiveQueueLeavesTheBlockParked() {
    Fixture  f;
    StubConn c;
    c.rx.capacity = 40;   // room for less than the block

    f.park(c, 1100, 100, std::byte{0xbb});
    c.rcvNxt = Seq{1100};
    f.cache.drain(f.host, c);

    checkEqual(static_cast<long>(c.rx.stored.size()), 40, "the queue takes what it can");
    checkEqual(static_cast<long>(c.rcvNxt.value()),
               1140,
               "rcv_nxt advances by what was STORED, not by what was offered");

    // The rest must still be held: acknowledging bytes that were never stored
    // is a hole in the delivered stream that neither end can see.
    c.rx.capacity = 4096;
    f.cache.drain(f.host, c);
    checkEqual(static_cast<long>(c.rx.stored.size()), 100, "and the remainder follows later");
    checkEqual(static_cast<long>(c.rcvNxt.value()),
               1200,
               "with rcv_nxt reaching the end of the block");
}

void testAQueueThatTakesLessThanItPromisedIsSurvived() {
    Fixture  f;
    StubConn c;
    // free_space() says 4096 but push_back stores 30. This is the arena-backed
    // case the drain comment warns about, where another connection wins the
    // race for the last block between the question and the answer.
    c.rx.acceptAtMost = 30;

    f.park(c, 1100, 100, std::byte{0xbb});
    c.rcvNxt = Seq{1100};
    f.cache.drain(f.host, c);

    // `drain` retries, so the block does eventually go in whole. The property
    // is not how far it gets in one pass - it is that rcv_nxt never runs ahead
    // of what was actually stored. Acknowledging a byte that was never stored
    // is a hole in the delivered stream that neither end can see, because the
    // peer considers it delivered and never resends.
    checkEqual(static_cast<long>(c.rx.stored.size()),
               static_cast<long>((c.rcvNxt - 1100).value()),
               "every acknowledged byte was actually stored");
    check(f.host.stats.tcpRxShortAccept > 0,
          "and the queue taking less than it promised was noticed");
}

// ---------------------------------------------------------------------------
// Resource policy
// ---------------------------------------------------------------------------

void testParkingNeverTakesTheLastPackets() {
    Fixture  f;
    StubConn c;

    // Leave exactly the reserve free. Transmit needs those more than a
    // held-back receive segment does.
    auto const held = f.drainPoolTo(Cache::oooPoolReserve);
    checkEqual(static_cast<long>(f.pool.available()),
               static_cast<long>(Cache::oooPoolReserve),
               "pool is down to the reserve");

    f.park(c, 1100, 100, std::byte{0xbb});
    checkEqual(static_cast<long>(f.pool.available()),
               static_cast<long>(Cache::oooPoolReserve),
               "parking refuses to dip into the reserve");
    check(f.host.stats.tcpOutOfOrderDropped > 0, "and the drop is counted");
}

void testEvictionPrefersTheBlockFurthestAhead() {
    Fixture  f;
    StubConn c;

    // Fill every block, at increasing distance ahead of rcv_nxt.
    for(std::size_t i = 0; i < FuzzTraits::tcpOooBlocks; ++i) {
        f.park(c,
               1100 + static_cast<std::uint32_t>(i) * 100,
               100,
               static_cast<std::byte>(0x10 + i));
    }
    // One nearer the hole than the furthest-ahead block. It must be admitted,
    // by evicting the block whose delivery depends on the most others.
    f.park(c, 1050, 50, std::byte{0xee});

    std::array<TcpSackBlock, 4> blocks{};
    auto const                  count    = f.cache.collectSackBlocks(c, blocks);
    bool                        holdsNew = false;
    for(std::size_t i = 0; i < count; ++i) {
        if(blocks[i].left.value() == 1050) { holdsNew = true; }
    }
    check(holdsNew, "a block nearer the hole displaces one further ahead");

    // And the reverse: something even further ahead than every resident is not
    // worth evicting anything for.
    auto const dropped = f.host.stats.tcpOutOfOrderDropped;
    f.park(c, 9000, 100, std::byte{0xff});
    check(f.host.stats.tcpOutOfOrderDropped > dropped,
          "a block further ahead than every resident is dropped instead");
}

// Is a block parked at `at`? Delivering it is the plainest way to see; the blocks a test asks about stand apart.
[[nodiscard]] bool parkedAt(Fixture&      f,
                            StubConn&     c,
                            std::uint32_t at) {
    c.rcvNxt                = Seq{at};
    auto const deliveredYet = c.rx.stored.size();
    f.cache.drain(f.host, c);
    return c.rx.stored.size() > deliveredYet;
}

// Fewer than the eight ranges below, or the test has nothing that was left unreported.
static_assert(Cache::sackBlocksThatFit >= 3 && Cache::sackBlocksThatFit < FuzzTraits::tcpOooBlocks);

// What a SACK block has reported is not given up (RFC 2018 section 8): the peer counts it as arrived. Only what
// the option had no room for may still make way - eight separate ranges, the newest reported.
void testWhatWasReportedIsNotGivenUp() {
    Fixture  f;
    StubConn c;
    // The furthest arrives first, so it is the oldest - and not among the newest the option carries.
    f.park(c, 9000, 100, std::byte{0x90});
    for(std::uint32_t at = 2000; at <= 8000; at += 1000) { f.park(c, at, 100, std::byte{0x20}); }
    std::array<TcpSackBlock, 4> blocks{};
    auto const                  reported = f.cache.collectSackBlocks(c, blocks);
    check(reported == Cache::sackBlocksThatFit && blocks[0].left.value() == 8000,
          "precondition: the cache is full and only the newest ranges are reported");

    // Two nearer segments: they take the places of the furthest the peer was NOT told about - 9000, then the
    // oldest-but-one unreported range - never of 6000 to 8000, which are further than that but reported.
    f.park(c, 1500, 100, std::byte{0x15});
    f.park(c, 1600, 100, std::byte{0x16});
    std::uint32_t const second = Cache::sackBlocksThatFit == 4 ? 4000 : 5000;
    // Looked at in ascending order: each look delivers what it finds and lets go of everything below it.
    bool const secondKept = parkedAt(f, c, second);
    bool const kept6000   = parkedAt(f, c, 6000);
    bool const kept7000   = parkedAt(f, c, 7000);
    bool const kept8000   = parkedAt(f, c, 8000);
    bool const kept9000   = parkedAt(f, c, 9000);
    check(!secondKept && !kept9000,
          "what made way were the furthest blocks the peer had not been told about");
    check(kept6000 && kept7000 && kept8000, "the reported ones stay");
}

// A slot handed back forgets what was reported about its old block: a new block there has been reported only when
// a SACK block says so.
void testAFreedSlotForgetsItWasReported() {
    Fixture  f;
    StubConn c;
    // Every slot, one range: one SACK block reports them all.
    for(std::uint32_t at = 1100; at < 1100 + 100 * FuzzTraits::tcpOooBlocks; at += 100) {
        f.park(c, at, 100, std::byte{0x11});
    }
    std::array<TcpSackBlock, 4> blocks{};
    check(f.cache.collectSackBlocks(c, blocks) == 1,
          "precondition: every slot is reported, in one block");
    // Every block is delivered: the hole closed far ahead.
    c.rcvNxt = Seq{100'000};
    f.cache.drain(f.host, c);
    // The slots fill again, none of it reported; a nearer segment then takes the place of the furthest.
    for(std::uint32_t index = 0; index < FuzzTraits::tcpOooBlocks; ++index) {
        f.park(c, 100'100 + index * 200, 100, std::byte{0x22});
    }
    auto const evicted = f.host.stats.tcpOutOfOrderEvicted;
    f.park(c, 100'050, 50, std::byte{0x33});
    check(f.host.stats.tcpOutOfOrderEvicted == evicted + 1,
          "a block in a reused slot that no SACK block reported may make way");
}

void testReleaseReturnsEveryPacket() {
    Fixture    f;
    StubConn   c;
    auto const before = f.pool.available();

    for(std::size_t i = 0; i < FuzzTraits::tcpOooBlocks; ++i) {
        f.park(c,
               1100 + static_cast<std::uint32_t>(i) * 100,
               100,
               static_cast<std::byte>(0x10 + i));
    }
    check(f.pool.available() < before, "parking holds packets");

    f.cache.release(c);
    checkEqual(static_cast<long>(f.pool.available()),
               static_cast<long>(before),
               "releasing a connection hands every one of them back");
}

void testOneConnectionCannotStarveAnotherPermanently() {
    Fixture  f;
    StubConn greedy;
    StubConn quiet;

    for(std::size_t i = 0; i < FuzzTraits::tcpOooBlocks; ++i) {
        f.park(greedy,
               1100 + static_cast<std::uint32_t>(i) * 100,
               100,
               static_cast<std::byte>(0x10 + i));
    }
    // The quiet connection's segment is only just ahead of its own hole, so it
    // is more useful than the greedy one's furthest block and must get in.
    f.park(quiet, (quiet.rcvNxt + 1).value(), 100, std::byte{0xaa});

    std::array<TcpSackBlock, 4> blocks{};
    auto const                  count = f.cache.collectSackBlocks(quiet, blocks);
    check(count > 0, "a connection with an urgent block gets one even when the cache is full");
}

// ---------------------------------------------------------------------------
// What the peer is told
// ---------------------------------------------------------------------------

// Whether anything is parked is a count (TcpOutOfOrder::holdsAny), and with none the drain and the in-order path do not
// look at the table: a count too low leaves a block undelivered for good. It follows every way a block comes and goes,
// also with sequence numbers that wrap.
void testTheCountFollowsTheTable() {
    Fixture    f;
    StubConn   a;
    StubConn   b;
    auto const held = [&] {
        return std::ranges::count_if(f.cache.blocks(),
                                     [](auto const& block) { return block.owner != nullptr; });
    };
    auto const agrees = [&](long blocks, char const* what) {
        checkEqual(static_cast<long>(held()), blocks, what);
        check(f.cache.holdsAny() == (blocks != 0), what);
    };
    a.rcvNxt = Seq{0xffff'ff00};
    agrees(0, "an empty table holds nothing");
    f.park(a, 0xffff'ff40, 100, std::byte{1});
    f.park(a, 0xffff'ff40, 100, std::byte{1});
    agrees(1, "a segment parked and its repeat are one block");
    f.park(a, 0x0000'0010, 100, std::byte{2});   // past the wrap
    f.park(b, 1100, 100, std::byte{3});
    f.park(b, 1300, 100, std::byte{4});
    agrees(4, "four blocks of two connections");
    auto const all = static_cast<std::uint32_t>(f.cache.blocks().size());
    for(std::uint32_t further = 1; held() != static_cast<long>(all) && further <= all; ++further) {
        f.park(b, 1300 + 200 * further, 100, std::byte{4});
    }
    agrees(static_cast<long>(all), "a full table");
    f.park(b, 1000 + 50, 50, std::byte{5});
    checkEqual(static_cast<long>(f.host.stats.tcpOutOfOrderEvicted), 1, "one is given up");
    agrees(static_cast<long>(all), "for a nearer one: as many as before");

    a.rcvNxt = Seq{0xffff'ff40};
    f.cache.drain(f.host, a);
    checkEqual(static_cast<long>(a.rcvNxt.value()), 0xffff'ffa4L, "the first is delivered");
    long const left = static_cast<long>(held());
    agrees(left, "after a delivery");
    a.rcvNxt = Seq{0x0000'0100};   // the segment in order went past what was parked
    f.cache.drain(f.host, a);
    agrees(static_cast<long>(held()), "after stale blocks were let go of");
    check(
      std::ranges::none_of(f.cache.blocks(), [&](auto const& block) { return block.owner == &a; }),
      "none of the first connection is left");
    (void)f.cache.release(b);
    agrees(0, "after the connection that held the rest ended");
    f.park(a, 0x0000'0200, 100, std::byte{6});
    agrees(1, "and a slot used before counts again");
    a.rcvNxt = Seq{0x0000'0200};
    f.cache.drain(f.host, a);
    checkEqual(static_cast<long>(a.rcvNxt.value()), 0x264, "it is delivered");
    agrees(0, "and nothing is left");
}

void testSackReportsNewestFirst() {
    Fixture  f;
    StubConn c;

    f.park(c, 1100, 100, std::byte{0xaa});   // oldest arrival
    f.park(c, 1400, 100, std::byte{0xbb});
    f.park(c, 1700, 100, std::byte{0xcc});   // newest arrival

    std::array<TcpSackBlock, 4> blocks{};
    auto const                  count = f.cache.collectSackBlocks(c, blocks);
    check(count >= 1, "some blocks are reported");
    // RFC 2018 section 4: the most recently received block goes first, so a
    // peer that reads only one learns something new every time.
    checkEqual(static_cast<long>(blocks[0].left.value()),
               1700,
               "the most recently received block is reported first");
}

// The arrival stamp is a wrapping counter: after 2^32 parked segments it
// starts again at 0. "Newest first" must still hold across that wrap.
void testSackNewestFirstAcrossTheClockWrap() {
    Fixture  f;
    StubConn c;
    f.cache.oooClock = Seq{0xFFFF'FFFEU};

    f.park(c, 1100, 100, std::byte{0xaa});   // stamp 0xFFFFFFFE, oldest
    f.park(c, 1400, 100, std::byte{0xbb});   // stamp 0xFFFFFFFF
    f.park(c, 1700, 100, std::byte{0xcc});   // stamp 0 after the wrap, newest

    std::array<TcpSackBlock, 4> blocks{};
    auto const                  count = f.cache.collectSackBlocks(c, blocks);
    check(count >= 2, "the blocks are reported across the clock wrap");
    checkEqual(static_cast<long>(blocks[0].left.value()),
               1700,
               "the block stamped after the wrap is still the newest");
    checkEqual(static_cast<long>(blocks[1].left.value()), 1400, "and the one before it comes next");
}

// Coalescing keeps the newest stamp of the merged blocks, across the wrap too.
void testSackMergeKeepsTheNewestStampAcrossTheWrap() {
    Fixture  f;
    StubConn c;
    f.cache.oooClock = Seq{0xFFFF'FFFEU};

    f.park(c, 1100, 100, std::byte{0xaa});   // stamp 0xFFFFFFFE
    f.park(c, 1400, 100, std::byte{0xbb});   // stamp 0xFFFFFFFF
    f.park(c, 1200, 100, std::byte{0xcc});   // stamp 0: touches 1100..1200

    std::array<TcpSackBlock, 4> blocks{};
    auto const                  count = f.cache.collectSackBlocks(c, blocks);
    checkEqual(static_cast<long>(count), 2, "two ranges after coalescing");
    checkEqual(static_cast<long>(blocks[0].left.value()),
               1100,
               "the merged range carries its newest stamp (0) and goes first");
}

void testSackCoalescesAndRespectsTheOptionArea() {
    Fixture  f;
    StubConn c;

    // Two blocks that touch: 1100..1200 and 1200..1300 are one range.
    f.park(c, 1100, 100, std::byte{0xaa});
    f.park(c, 1200, 100, std::byte{0xbb});

    std::array<TcpSackBlock, 4> blocks{};
    auto const                  count = f.cache.collectSackBlocks(c, blocks);
    checkEqual(static_cast<long>(count), 1, "adjacent blocks are reported as one range");
    checkEqual(static_cast<long>(blocks[0].left.value()), 1100, "starting at the first");
    checkEqual(static_cast<long>(blocks[0].right.value()), 1300, "and ending at the last");

    // The option area cannot carry more than SackBlocksThatFit, whatever is
    // parked - a longer list would overflow the 40-byte option space.
    Fixture  g;
    StubConn d;
    for(std::size_t i = 0; i < FuzzTraits::tcpOooBlocks; ++i) {
        g.park(d,
               1100 + static_cast<std::uint32_t>(i) * 200,
               100,
               static_cast<std::byte>(0x10 + i));
    }
    std::array<TcpSackBlock, 4> many{};
    auto const                  reported = g.cache.collectSackBlocks(d, many);
    check(reported <= Cache::sackBlocksThatFit,
          "no more blocks are reported than the option area can carry");
}

void testDeliveredRangesAreNotReported() {
    Fixture  f;
    StubConn c;
    f.park(c, 1100, 100, std::byte{0xaa});

    c.rcvNxt = Seq{1200};   // the hole closed and this range is now delivered
    std::array<TcpSackBlock, 4> blocks{};
    auto const                  count = f.cache.collectSackBlocks(c, blocks);
    checkEqual(static_cast<long>(count),
               0,
               "a range the receiver has already delivered is not SACKed");
}

// A block given up for a nearer one was counted as parked - its data has to come again, and nothing said so.
// And the same segment twice is a duplicate like one of data already delivered.
void testWhatTheCacheGivesUpIsCounted() {
    Fixture     f;
    StubConn    c;
    auto const& stats = f.host.stats;
    // As many blocks as the cache has, all far ahead of what is missing: it is full.
    constexpr std::uint32_t blocks = FuzzTraits::tcpOooBlocks;
    for(std::uint32_t i = 0; i < blocks; ++i) { f.park(c, 5000 + i * 1000, 100, std::byte{0x11}); }
    check(stats.tcpOutOfOrderParked == blocks && stats.tcpOutOfOrderEvicted == 0,
          "as many segments as it has blocks fill the cache; nothing is given up yet");
    f.park(c, 2000, 100, std::byte{0x22});
    check(stats.tcpOutOfOrderParked == blocks + 1 && stats.tcpOutOfOrderEvicted == 1
            && stats.tcpOutOfOrderDropped == 0,
          "a nearer one takes the place of the furthest: one parked, one given up, counted");
    f.park(c, 900'000, 100, std::byte{0x33});
    check(stats.tcpOutOfOrderEvicted == 1 && stats.tcpOutOfOrderDropped == 1,
          "one further away than all of them is not parked: dropped, and nothing given up for it");
    auto const duplicates = stats.tcpRxDuplicateSegments;
    f.park(c, 2000, 100, std::byte{0x22});
    check(stats.tcpRxDuplicateSegments == duplicates + 1 && stats.tcpOutOfOrderParked == blocks + 1,
          "a segment that is parked already: a duplicate, counted, not parked again");
}

}   // namespace

int main() {
    std::printf("parking and draining\n");
    testParkingAndDrainingInOrder();
    testADuplicateIsNotParkedTwice();
    testStaleBlocksAreDiscardedOnDrain();
    testAPartiallyStaleBlockDeliversOnlyTheNewPart();
    testAFullReceiveQueueLeavesTheBlockParked();
    testAQueueThatTakesLessThanItPromisedIsSurvived();

    std::printf("resource policy\n");
    testParkingNeverTakesTheLastPackets();
    testEvictionPrefersTheBlockFurthestAhead();
    testWhatWasReportedIsNotGivenUp();
    testAFreedSlotForgetsItWasReported();
    testReleaseReturnsEveryPacket();
    testOneConnectionCannotStarveAnotherPermanently();

    testWhatTheCacheGivesUpIsCounted();

    std::printf("what the peer is told\n");
    testTheCountFollowsTheTable();
    testSackReportsNewestFirst();
    testSackNewestFirstAcrossTheClockWrap();
    testSackMergeKeepsTheNewestStampAcrossTheWrap();
    testSackCoalescesAndRespectsTheOptionArea();
    testDeliveredRangesAreNotReported();

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

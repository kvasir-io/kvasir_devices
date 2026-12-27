// Small exhaustive loss grids for the sender's loss recovery, and RFC 6675 as a reference beside it.
//
// The peer is the test (TcpLossBoard.hpp): segments of 300 octets (288 with timestamps), a round trip of 20 ms.
// Between the two lies a wire that delivers each segment and each acknowledgement 10 ms after it left - or loses it,
// as the cell says. The peer is a receiver as RFC 2018 section 4 has it: one acknowledgement for every segment that
// arrives, SACK blocks for what it holds above, the block of the segment that drew it first, then the most recently
// reported ones (four blocks, three beside timestamps).
//
//   * The grid: flights of 1 .. N segments; each segment arrives, is lost once, or is lost with its first
//     retransmission; up to two of the flight's acknowledgements lost; SACK on and off, timestamps on and off, the
//     loss probe and RACK (features.lossProbe) on and off. Each cell is judged without a model: every octet
//     arrives; no octet that arrived is sent again unless an acknowledgement was lost; the timer runs out only where
//     nothing else can find the loss (no retransmission lost: at most once a flight; where fast recovery applies -
//     DupThresh segments delivered above the first loss, the tail at most one segment, SACK - never); a cell with
//     no loss moves no repair counter.
//   * The reference: RFC 6675's own algorithm (Rfc6675Reference.hpp, written from the RFC alone) sees the same
//     acknowledgements as the engine, and after each the two must send the same segments - so a hole is repaired
//     in the round the RFC repairs it, not one later (the escape this was written for: the second of two holes went
//     a round trip late while `pipe` counted every hole as still in the network). Step (C) as the engine does it:
//     a segment while `pipe` is below cwnd, the last fraction rounded up (Rfc6675Reference::Room::roundedUp).
//
// N is 5 here (`--flight N` for a longer run: net_long_run uses 7).

#include "Rfc6675Reference.hpp"
#include "TcpLossBoard.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <string>
#include <utility>
#include <vector>

using namespace Kvasir::Net;
using namespace KvasirTcpTest;
using namespace std::chrono_literals;

namespace {

int failures = 0;
int checks   = 0;
// `--trace`: every segment and acknowledgement of the cells run, the engine's and the reference's.
bool tracing = false;

void check(bool               ok,
           std::string const& what) {
    ++checks;
    if(!ok) {
        std::printf("  %-104s FAILED\n", what.c_str());
        ++failures;
    }
}

// Room for a flight of eight segments and the window for it.
struct Grid : NetFuzz::FuzzSizing {
    static constexpr TcpSizing    tcp{.connections = 4,
                                      .listeners   = 2,
                                      .rxBytes     = 8192,
                                      .txBytes     = 16384,
                                      .oooBlocks   = 8};
    static constexpr PacketSizing packets{.count = 64, .largeSlots = 2};
};

struct GridRack : Grid {
    static constexpr TcpFeatures features{.lossProbe = true};
};

static_assert(!ResolvedTraits<Grid>::tcpLossProbe && ResolvedTraits<GridRack>::tcpLossProbe);

using Blocks = std::vector<std::pair<std::uint32_t, std::uint32_t>>;

// RFC 2018 section 4, the receiver: "The first SACK block ... MUST specify the contiguous block of data containing
// the segment which triggered this ACK", and the rest "repeating the most recently reported SACK blocks". Octets
// are counted from the start of the flight.
struct Receiver {
    std::vector<bool> held;
    std::uint32_t     next{0};
    std::size_t       maxBlocks{4};
    // The runs above `next`, most recently reported first, each named by an octet in it.
    std::vector<std::uint32_t> recency;

    explicit Receiver(std::uint32_t total,
                      std::size_t   blocks)
      : held(total,
             false)
      , maxBlocks{blocks} {}

    [[nodiscard]] std::pair<std::uint32_t,
                            std::uint32_t>
    runOf(std::uint32_t octet) const {
        std::uint32_t left  = octet;
        std::uint32_t right = octet + 1U;
        while(left > next && held[left - 1U]) { --left; }
        while(right < held.size() && held[right]) { ++right; }
        return {left, right};
    }

    // A segment arrives: the acknowledgement it draws.
    [[nodiscard]] std::pair<std::uint32_t,
                            Blocks>
    arrive(std::uint32_t start,
           std::uint32_t length) {
        for(std::uint32_t octet = start; octet < start + length && octet < held.size(); ++octet) {
            held[octet] = true;
        }
        while(next < held.size() && held[next]) { ++next; }
        if(start + length > next && length != 0) {
            recency.insert(recency.begin(), std::max(start, next));
        }
        // Forget what the acknowledgement covers, and runs named twice (merged since).
        Blocks                     blocks;
        std::vector<std::uint32_t> kept;
        for(auto const octet : recency) {
            if(octet < next) { continue; }
            auto const run = runOf(octet);
            if(std::ranges::find(blocks, run) != blocks.end()) { continue; }
            blocks.push_back(run);
            kept.push_back(octet);
        }
        recency = std::move(kept);
        if(blocks.size() > maxBlocks) { blocks.resize(maxBlocks); }
        return {next, blocks};
    }
};

// One cell: `lost[i]` of segment i's transmissions are lost (0: it arrives; 1: its first sending; 2: its
// retransmission too); `ackLost` the acknowledgements of the flight that are lost (bit j: the j-th one the peer sends).
struct Cell {
    std::vector<unsigned> lost;
    std::uint32_t         ackLost{0};
    bool                  sack{true};
    bool                  timestamps{false};
};

struct Outcome {
    bool          completed{false};
    std::uint32_t timeouts{0};
    std::uint32_t retransmissions{
      0};   // segments sent more than once, each sending after the first
    std::uint32_t resentDelivered{0};   // of those, sendings of a segment the peer held already
    std::uint32_t repairs{0};           // what moved the repair counters
    // For each segment, when the copy that reached the peer left (ms after the flight); -1: none did.
    std::vector<std::int64_t> deliveredBy;
    std::string               failed{};   // a precondition that did not hold
};

std::string describe(Cell const& cell) {
    std::string text = "flight " + std::to_string(cell.lost.size()) + " lost [";
    for(auto const l : cell.lost) { text += std::to_string(l); }
    text += "] acks lost 0x" + std::to_string(cell.ackLost) + (cell.sack ? " sack" : " no-sack")
          + (cell.timestamps ? " ts" : "");
    return text;
}

// The wire between the two ends: what is on it, and when it arrives.
struct InFlight {
    std::int64_t  at{};
    bool          data{};
    std::uint32_t start{};
    std::uint32_t length{};
    std::uint32_t ack{};
    Blocks        blocks{};
};

constexpr std::int64_t oneWay = 10;   // ms

// The cell, run until everything is acknowledged or 30 s have passed.
template<typename Sizing>
Outcome run(Cell const& cell) {
    LossBoard<Sizing> board;
    auto*             c = board.accepted(cell.sack, cell.timestamps);
    Outcome           outcome;
    if(c == nullptr) { return outcome; }
    auto const carried = static_cast<std::uint32_t>(segment_ - (cell.timestamps ? 12U : 0U));
    // A first exchange of one segment, so that the round trip (20 ms) is known; then the flight in one window,
    // in congestion avoidance.
    board.send(c, carried);
    board.run(roundTrip_);
    board.acknowledge(c->sndNxt.value());
    board.sent.clear();
    auto const una   = c->sndUna.value();
    auto const count = static_cast<std::uint32_t>(cell.lost.size());
    auto const total = count * carried;
    c->cwnd          = total;
    c->ssthresh      = total;
    board.send(c, total);
    if(board.sent.size() != count) {
        outcome.failed = "precondition: the flight leaves in one window";
        return outcome;
    }

    Receiver              receiver{total, cell.timestamps ? 3U : 4U};
    std::deque<InFlight>  wire;
    std::vector<unsigned> sendings(count, 0);
    outcome.deliveredBy.assign(count, -1);
    std::uint32_t acksSent = 0;
    std::int64_t  now      = 0;
    std::size_t   taken    = 0;
    auto const    before   = board.stats();

    // What the engine put on the wire since last asked: onto it, or lost as the cell says.
    auto const takeSent = [&] {
        for(; taken < board.sent.size(); ++taken) {
            auto const& s = board.sent[taken];
            if(s.payload == 0) { continue; }
            std::uint32_t const start  = s.seq - una;
            auto const          length = static_cast<std::uint32_t>(s.payload);
            std::uint32_t const index  = start / carried;
            if(index >= count) { continue; }
            if(sendings[index] != 0) {
                ++outcome.retransmissions;
                if(receiver.held[start]) { ++outcome.resentDelivered; }
            }
            bool const lostHere = sendings[index] < cell.lost[index];
            ++sendings[index];
            if(tracing) {
                std::printf("    engine %5lld ms: sends %u+%u%s\n",
                            static_cast<long long>(now),
                            static_cast<unsigned>(start),
                            static_cast<unsigned>(length),
                            lostHere ? " (lost)" : "");
            }
            if(!lostHere) {
                if(outcome.deliveredBy[index] < 0) { outcome.deliveredBy[index] = now; }
                wire.push_back({now + oneWay, true, start, length, 0, {}});
            }
        }
    };
    takeSent();

    for(; now < 30'000; ++now) {
        if(now != 0) {
            board.run(1ms);
            takeSent();
        }
        // What arrives now, in the order it left.
        std::stable_sort(wire.begin(), wire.end(), [](auto const& a, auto const& b) {
            return a.at < b.at;
        });
        while(!wire.empty() && wire.front().at <= now) {
            auto const item = wire.front();
            wire.pop_front();
            if(item.data) {
                auto [ack, blocks]     = receiver.arrive(item.start, item.length);
                bool const ackLostHere = acksSent < count && ((cell.ackLost >> acksSent) & 1U) != 0;
                ++acksSent;
                if(!ackLostHere) { wire.push_back({now + oneWay, false, 0, 0, ack, blocks}); }
                continue;
            }
            Blocks absolute;
            for(auto const& [left, right] : item.blocks) {
                absolute.emplace_back(una + left, una + right);
            }
            if(tracing) {
                std::printf("    engine %5lld ms: ack %u",
                            static_cast<long long>(now),
                            static_cast<unsigned>(item.ack));
                for(auto const& [left, right] : item.blocks) {
                    std::printf(" [%u,%u)",
                                static_cast<unsigned>(left),
                                static_cast<unsigned>(right));
                }
                std::printf("\n");
            }
            switch(absolute.size()) {
            case 0: board.acknowledge(una + item.ack); break;
            case 1: board.acknowledge(una + item.ack, {absolute[0]}); break;
            case 2: board.acknowledge(una + item.ack, {absolute[0], absolute[1]}); break;
            case 3:
                board.acknowledge(una + item.ack, {absolute[0], absolute[1], absolute[2]});
                break;
            default:
                board.acknowledge(una + item.ack,
                                  {absolute[0], absolute[1], absolute[2], absolute[3]});
                break;
            }
            takeSent();
        }
        if(receiver.next == total && c->sndUna.value() == una + total && wire.empty()) {
            outcome.completed = true;
            break;
        }
    }
    auto const& after = board.stats();
    outcome.timeouts  = after.tcpRetransmitTimeouts - before.tcpRetransmitTimeouts;
    outcome.repairs   = (after.tcpSackRetransmits - before.tcpSackRetransmits)
                      + (after.tcpTimeoutRepairs - before.tcpTimeoutRepairs)
                      + (after.tcpFastRetransmits - before.tcpFastRetransmits) + outcome.timeouts;
    return outcome;
}

// Whether RFC 6675 alone repairs the cell without the timer: no retransmission and no acknowledgement lost,
// DupThresh segments delivered above the first loss (three duplicates, or IsLost at once), and above the highest
// segment delivered at most one lost - the rescue (NextSeg rule 4) sends one segment, and nothing reports a second.
[[nodiscard]] bool fastRecoveryApplies(Cell const& cell) {
    if(!cell.sack || cell.ackLost != 0) { return false; }
    std::size_t const n     = cell.lost.size();
    std::size_t       first = n;
    std::size_t       top   = n;
    for(std::size_t i = 0; i < n; ++i) {
        if(cell.lost[i] > 1) { return false; }
        if(cell.lost[i] != 0 && first == n) { first = i; }
        if(cell.lost[i] == 0) { top = i; }
    }
    if(first == n) { return true; }
    std::size_t above = 0;
    for(std::size_t i = first + 1; i < n; ++i) { above += cell.lost[i] == 0 ? 1U : 0U; }
    std::size_t const tail = top == n ? n : n - 1U - top;
    return above >= Rfc6675Reference::dupThresh && tail <= 1;
}

// Whether RFC 8985 repairs the cell without the timer, whatever the length of the tail: no retransmission and no
// acknowledgement lost, and one segment delivered above the first loss. Its report begins the recovery a reordering
// window later, and the repair's acknowledgement shows the rest of the flight lost (section 6.2, step 5).
[[nodiscard]] bool rackApplies(Cell const& cell) {
    if(!cell.sack || cell.ackLost != 0) { return false; }
    if(std::ranges::any_of(cell.lost, [](std::uint32_t times) { return times > 1; })) {
        return false;
    }
    auto const first
      = std::ranges::find_if(cell.lost, [](std::uint32_t times) { return times != 0; });
    return std::find(first, cell.lost.end(), 0U) != cell.lost.end();
}

template<typename Sizing>
void grid(char const*   name,
          std::uint32_t maxFlight) {
    std::printf("the grid, %s: flights of 1 .. %u segments\n",
                name,
                static_cast<unsigned>(maxFlight));
    unsigned cells       = 0;
    unsigned timeouts    = 0;
    unsigned resentHeld  = 0;
    unsigned cellsFailed = 0;
    for(bool const sack : {true, false}) {
        for(bool const timestamps : {false, true}) {
            for(std::uint32_t n = 1; n <= maxFlight; ++n) {
                std::uint32_t patterns = 1;
                for(std::uint32_t i = 0; i < n; ++i) { patterns *= 3U; }
                for(std::uint32_t pattern = 0; pattern < patterns; ++pattern) {
                    Cell          cell{{}, 0, sack, timestamps};
                    std::uint32_t code   = pattern;
                    unsigned      losses = 0;
                    bool          again  = false;
                    for(std::uint32_t i = 0; i < n; ++i) {
                        cell.lost.push_back(code % 3U);
                        losses += code % 3U;
                        again = again || code % 3U == 2U;
                        code /= 3U;
                    }
                    // Up to two of the flight's acknowledgements lost.
                    for(std::uint32_t acks = 0; acks < (1U << n); ++acks) {
                        if(std::popcount(acks) > 2) { continue; }
                        cell.ackLost = acks;
                        ++cells;
                        int const         failedBefore = failures;
                        auto const        out          = run<Sizing>(cell);
                        std::string const what         = std::string{name} + ", " + describe(cell);
                        check(out.failed.empty() && out.completed,
                              what + ": every octet arrives " + out.failed);
                        if(sack && acks == 0) {
                            check(out.resentDelivered == 0,
                                  what + ": nothing the peer held is sent again ("
                                    + std::to_string(out.resentDelivered) + ")");
                            check(out.retransmissions == losses,
                                  what + ": one retransmission for each loss ("
                                    + std::to_string(out.retransmissions) + " for "
                                    + std::to_string(losses) + ")");
                        }
                        if(!again && acks == 0) {
                            check(out.timeouts <= 1,
                                  what + ": at most one timeout (" + std::to_string(out.timeouts)
                                    + ")");
                        }
                        if(fastRecoveryApplies(cell)) {
                            check(out.timeouts == 0,
                                  what + ": fast recovery, no timeout ("
                                    + std::to_string(out.timeouts) + ")");
                        }
                        if(ResolvedTraits<Sizing>::tcpLossProbe && rackApplies(cell)) {
                            check(out.timeouts == 0,
                                  what + ": RACK, no timeout (" + std::to_string(out.timeouts)
                                    + ")");
                        }
                        if(losses == 0 && acks == 0) {
                            check(out.repairs == 0 && out.retransmissions == 0,
                                  what + ": no loss, nothing repaired");
                        }
                        timeouts += out.timeouts;
                        resentHeld += out.resentDelivered;
                        if(failures != failedBefore) { ++cellsFailed; }
                    }
                }
            }
        }
    }
    std::printf("  %u cells, %u timeouts, %u sendings of data the peer held, %u cells failed\n",
                cells,
                timeouts,
                resentHeld,
                cellsFailed);
}

// RFC 6675 alone on the same wire, the same losses, the same receiver: for each segment, when the copy that reached
// the peer left (-1: none did - the reference stalls where only a timeout goes on, section 5.1).
struct ReferenceRun {
    std::vector<std::int64_t> deliveredBy;
    bool                      recovered{false};   // every octet arrived without a timeout
};

// Its sending side: a segment onto the wire, or lost as the cell says.
struct ReferenceWire {
    Cell const&           cell;
    std::uint32_t         carried;
    std::vector<InFlight> wire{};
    std::vector<unsigned> sendings{};
    ReferenceRun          out{};

    void put(std::int64_t  now,
             std::uint32_t start,
             std::uint32_t length) {
        std::uint32_t const index    = start / carried;
        bool const          lostHere = sendings[index] < cell.lost[index];
        ++sendings[index];
        if(tracing) {
            std::printf("    rfc    %5lld ms: sends %u+%u%s\n",
                        static_cast<long long>(now),
                        static_cast<unsigned>(start),
                        static_cast<unsigned>(length),
                        lostHere ? " (lost)" : "");
        }
        if(lostHere) { return; }
        if(out.deliveredBy[index] < 0) { out.deliveredBy[index] = now; }
        wire.push_back({now + oneWay, true, start, length, 0, {}});
    }
};

ReferenceRun referenceRun(Cell const& cell) {
    auto const       carried = static_cast<std::uint32_t>(segment_ - (cell.timestamps ? 12U : 0U));
    auto const       count   = static_cast<std::uint32_t>(cell.lost.size());
    auto const       total   = count * carried;
    Rfc6675Reference model{carried, total, total, Rfc6675Reference::Room::roundedUp};
    Receiver         receiver{total, cell.timestamps ? 3U : 4U};
    ReferenceWire    w{cell, carried};
    w.sendings.assign(count, 0);
    w.out.deliveredBy.assign(count, -1);
    std::uint32_t acksSent = 0;
    for(std::uint32_t i = 0; i < count; ++i) { w.put(0, i * carried, carried); }
    while(!w.wire.empty()) {
        // The earliest, and of those the one that left first.
        std::size_t first = 0;
        for(std::size_t k = 1; k < w.wire.size(); ++k) {
            if(w.wire[k].at < w.wire[first].at) { first = k; }
        }
        InFlight const item = w.wire[first];
        w.wire.erase(w.wire.begin() + static_cast<std::ptrdiff_t>(first));
        if(item.data) {
            auto [ack, blocks]     = receiver.arrive(item.start, item.length);
            bool const ackLostHere = acksSent < count && ((cell.ackLost >> acksSent) & 1U) != 0;
            ++acksSent;
            if(!ackLostHere) { w.wire.push_back({item.at + oneWay, false, 0, 0, ack, blocks}); }
            continue;
        }
        for(auto const& range : model.onAck(item.ack, item.blocks)) {
            w.put(item.at, range.start, range.length);
        }
    }
    w.out.recovered = receiver.next == total;
    return w.out;
}

// The reference beside the engine: every pattern of first sendings lost in flights of 1 .. 8, SACK, nothing else
// lost. Every segment the reference repairs, the engine repairs in the same round trip - not one later (the
// escape), and not one earlier either: earlier is a guess the RFC does not make (a rescue sent before the hole's
// repair is acknowledged, step 4.3). Step (C) rounded up, as the engine sends: held to a whole segment's room, a
// hole that the window's last fraction can buy goes a round trip later.
void againstTheReference() {
    std::printf("RFC 6675 beside the engine: flights of 1 .. 8, every pattern of losses\n");
    unsigned cells     = 0;
    unsigned recovered = 0;
    unsigned late      = 0;
    unsigned early     = 0;
    for(bool const timestamps : {false, true}) {
        for(std::uint32_t n = 1; n <= 8; ++n) {
            for(std::uint32_t pattern = 0; pattern < (1U << n); ++pattern) {
                Cell cell{{}, 0, true, timestamps};
                for(std::uint32_t i = 0; i < n; ++i) { cell.lost.push_back((pattern >> i) & 1U); }
                ++cells;
                auto const engine = run<Grid>(cell);
                auto const rfc    = referenceRun(cell);
                recovered += rfc.recovered ? 1U : 0U;
                check(engine.failed.empty() && engine.completed,
                      describe(cell) + ": every octet arrives");
                for(std::uint32_t i = 0; i < n; ++i) {
                    if(cell.lost[i] == 0 || rfc.deliveredBy[i] < 0) { continue; }
                    auto const want = rfc.deliveredBy[i];
                    auto const got  = engine.deliveredBy[i];
                    late += got > want ? 1U : 0U;
                    early += got < want ? 1U : 0U;
                    check(got == want,
                          describe(cell) + ": segment " + std::to_string(i) + " repaired at "
                            + std::to_string(got) + " ms, RFC 6675 at " + std::to_string(want)
                            + " ms");
                }
                if(rfc.recovered) {
                    check(engine.timeouts == 0,
                          describe(cell)
                            + ": RFC 6675 recovers without the timer, and so does the engine");
                }
            }
        }
    }
    std::printf("  %u cells, %u recovered by RFC 6675 alone; repairs a round late %u, early %u\n",
                cells,
                recovered,
                late,
                early);
}

// The reference itself, on the RFC's own reasoning, before anything is held against it.
void theReferenceItself() {
    std::printf("the reference, by itself\n");
    {
        // Five segments of 300, the first two lost: three held above both, so both are lost (IsLost) and out of
        // `pipe`; cwnd = 750 takes both at the third duplicate.
        Rfc6675Reference model{300, 1500, 1500, Rfc6675Reference::Room::wholeSegment};
        check(model
                  .onAck(0,
                         {
                           {600, 900}
        })
                  .empty()
                && model.onAck(0, {{600, 1200}}).empty(),
              "the reference: two duplicates, nothing");
        auto const sent = model.onAck(0,
                                      {
                                        {600, 1500}
        });
        check(sent == std::vector<Rfc6675Reference::Range>{{0, 300}, {300, 300}} && model.cwnd() == 750,
              "the reference: the third, both holes at once");
    }
    {
        // Eight segments, the first lost, the last two not heard of: the hole at the entry; the rescue only
        // once HighACK passes RescueRxt (step 4.3: "to prevent ... a premature rescue retransmission").
        Rfc6675Reference model{300, 2400, 2400, Rfc6675Reference::Room::wholeSegment};
        (void)model.onAck(0,
                          {
                            {300, 600}
        });
        (void)model.onAck(0,
                          {
                            {300, 900}
        });
        check(model.onAck(0,
                          {
                            {300, 1200}
        })
                == std::vector<Rfc6675Reference::Range>{{0, 300}},
              "the reference: the hole, no rescue yet");
        check(model
                  .onAck(0,
                         {
                           {300, 1500}
        })
                  .empty()
                && model.onAck(0, {{300, 1800}}).empty(),
              "the reference: nothing for later duplicates");
        check(model.onAck(1800,
                          {
        })
                == std::vector<Rfc6675Reference::Range>{{2100, 300}},
              "the reference: the hole's acknowledgement, then the rescue - the highest octet not "
              "held");
    }
    // Seven segments of 300 and two more queued, the first lost: cwnd = 1050 at the entry, three segments and a
    // half. The block that leaves the hole's repair and two segments in `pipe`, 900, leaves half a segment of room:
    // the RFC's step (C) sends nothing; rounded up, the next new segment (rule 2) goes.
    for(auto const room : {Rfc6675Reference::Room::wholeSegment, Rfc6675Reference::Room::roundedUp})
    {
        bool const        rounded = room == Rfc6675Reference::Room::roundedUp;
        std::string const name    = rounded ? "rounded up" : "a whole segment";
        Rfc6675Reference  model{300, 2100, 2700, room};
        (void)model.onAck(0,
                          {
                            {300, 600}
        });
        (void)model.onAck(0,
                          {
                            {300, 900}
        });
        check(model.onAck(0,
                          {
                            {300, 1200}
        })
                  == std::vector<Rfc6675Reference::Range>{{0, 300}}
                && model.cwnd() == 1050,
              "the reference, " + name
                + ": the hole at the entry, the window three segments and a half");
        auto const half = model.onAck(0,
                                      {
                                        {300, 1500}
        });
        check(rounded ? half == std::vector<Rfc6675Reference::Range>{{2100, 300}} : half.empty(),
              "the reference, " + name + ": half a segment of room - "
                + (rounded ? "a new segment" : "nothing"));
        auto const more = model.onAck(0,
                                      {
                                        {300, 1800}
        });
        check(more == std::vector<Rfc6675Reference::Range>{{rounded ? 2400U : 2100U, 300}},
              "the reference, " + name + ": a segment and a half of room - one new segment");
    }
}

}   // namespace

int main(int    argc,
         char** argv) {
    std::uint32_t maxFlight = 5;
    char const*   only      = nullptr;
    for(int i = 1; i < argc; ++i) {
        if(std::strcmp(argv[i], "--flight") == 0 && i + 1 < argc) {
            maxFlight = static_cast<std::uint32_t>(std::strtoul(argv[i + 1], nullptr, 10));
        }
        if(std::strcmp(argv[i], "--trace") == 0 && i + 1 < argc) { only = argv[i + 1]; }
    }
    // `--trace 0110`: that pattern of first sendings lost, SACK, against the reference, every step printed.
    if(only != nullptr) {
        tracing = true;
        for(bool const timestamps : {false, true}) {
            Cell cell{{}, 0, true, timestamps};
            for(char const* p = only; *p != 0; ++p) {
                cell.lost.push_back(static_cast<unsigned>(*p - '0'));
            }
            std::printf("%s\n", describe(cell).c_str());
            (void)run<Grid>(cell);
            (void)referenceRun(cell);
        }
        return 0;
    }
    std::printf("loss recovery, cell by cell\n");
    theReferenceItself();
    againstTheReference();
    grid<Grid>("RFC 6675", maxFlight);
    grid<GridRack>("with the loss probe and RACK", maxFlight);

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

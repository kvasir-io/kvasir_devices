// Two nodes of this stack and a wire between them whose every decision is the fuzzer's.
//
// WHY THIS TARGET EXISTS
//
// test_sim_tcp runs transfers over wires drawn from seeds: each frame's fate is chance. What chance finds slowly
// is the particular frame - the SYN-ACK and then its retransmission, the one window update, the last
// acknowledgement of a close. Here the fuzzer chooses which frames are lost, doubled, damaged or held back, and
// its coverage feedback says which choice reached new code in either stack.
//
// WHAT THE INPUT MEANS
//
// The script of the wire's Dice (test/net/Impairment.hpp): for every frame either node puts on the wire, in the
// order they are put on it, six values of four bytes each, low byte first - lost? one bit flipped? which bit?
// doubled? held back? how much jitter? A value in the top part of its range is "yes" (the top 30 % for loss,
// duplication and holding back, the top 15 % for a flipped bit). When the input ends every value is zero, and zero
// is "no": the rest of the run is on a clean wire, so every input lets the transfer end.
//
// The run: two clients, each two connections one after the other to an echo service, 6000 bytes each way a
// connection, read back 300 bytes a millisecond - so that the window shuts and its updates are frames the script
// can take. Nodes of a small board's size, IPv4.
//
// THE ORACLE
//
// What test_sim_tcp asks of every run, whatever the wire did: each client's bytes came back exact, or its
// connection said that it failed; every frame either stack received has one outcome in its counters; every frame
// either stack sent is one a host may send (WireCheck); and with the link taken away afterwards every packet is
// back in its pool. And one of its own: once the script has run out the wire is clean, so a connection that gives
// up more than a retransmission timeout later was not made to by the wire. Not asked: a bound on the time while
// the script lasts (it may lose the same frame until the stack gives up), and waiting out the linger.
//
// HOW FAST
//
// The wire's ports are queues in memory (MemoryFrames.hpp) and the clock goes in strides while nothing happens
// (Setup::idleStride): a run simulates fifteen seconds and more, of which the transfer is the smallest part.

#include "MemoryFrames.hpp"
#include "SimTransfer.hpp"

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <span>

using namespace NetSim;

namespace {
// tcpRtoMax, and a little for the retransmission to be answered.
constexpr std::chrono::seconds patienceAfterTheScript{70};
}   // namespace

extern "C" int LLVMFuzzerTestOneInput(std::uint8_t const* data,
                                      std::size_t         size) {
    // The wire's ports in memory: no system call in a run, which is most of what a run cost.
    Wire<FuzzClock, MemoryIo> wire{std::as_bytes(std::span<std::uint8_t const>{data, size})};
    Setup const               setup{
      .size      = Size::board,
      .bytes     = 6000,
      .readAPass = 300,
      .clients   = 2,
      .rounds    = 2,
      .spec      = {.loss        = Chance::percent(30),
                    .corrupt     = Chance::percent(15),
                    .duplicate   = Chance::percent(30),
                    .reorder     = Chance::percent(30),
                    .jitter      = 2ms,
                    .reorderHold = 3ms,
                    .byteTime    = megabits(100)},
      .limit     = std::nullopt,
      .settle    = false,
      .closeOut  = false,
      // A run is mostly waiting - the linger of the side that closed first is ten seconds - and that is crossed
      // in strides: a pass every 64 ms while no frame moves, every millisecond while one does (run(), SimNet.hpp).
      .idleStride = 64ms
    };
    auto const outcome = runTransfer(setup, wire, /*family6=*/false, /*seed=*/1);
    if(!outcome.safe()) {
        std::fprintf(stderr, "fuzz_sim: %s\n", explain(outcome).c_str());
        std::abort();
    }
    // Once the script has run out the wire is clean, and on a clean wire a connection does not give up. One
    // retransmission may still be due whose count is already at its limit - the timer is at most tcpRtoMax, a
    // minute, away - so a failure up to that long after the script's end is the script's doing; one later is
    // the stack's own.
    if(outcome.lastFailureAt && outcome.scriptEndedAt
       && *outcome.lastFailureAt > *outcome.scriptEndedAt + patienceAfterTheScript)
    {
        std::fprintf(
          stderr,
          "fuzz_sim: a connection gave up %lld ms after the wire had become clean: %s\n",
          static_cast<long long>((*outcome.lastFailureAt - *outcome.scriptEndedAt).count()),
          explain(outcome).c_str());
        std::abort();
    }
    return 0;
}

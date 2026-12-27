// Two nodes of a small board's size, one feature of the stack on or off at both, a bad wire between them, and a
// transfer (SimOptions.hpp: how to run one pair or one seed of it): neighbour unreachability detection off, the tail
// loss probe on, everything that acts on a recovery on. And six clients on the scarce size with timestamps only: what a
// receiver short of room drops is repaired without a scoreboard.

#include "SimOptions.hpp"

#include <array>

namespace {

using namespace NetSim;
using namespace NetSim::OptionPairs;

// Neighbour unreachability detection (Traits::neighborReachability) is on by default, in every other pair of the
// board size - and there on the clean wire no neighbour is given up (signsOfRepair, `neighbor_unreachable`). Switched
// off at both ends, on every wire: a transfer is the same transfer without it, every entry living its TTL.
template<typename Size>
struct Unreaching : Size {
    static constexpr bool neighborReachability = false;
};

static_assert(ResolvedTraits<BoardSizing>::neighborReachability);
static_assert(!ResolvedTraits<Unreaching<BoardSizing>>::neighborReachability);

constexpr std::array probeWires{
  On{     .profile = "clean",  .limit = 5s},
  On{  .profile = "loss 1 %", .limit = 30s},
  On{  .profile = "loss 5 %", .limit = 60s},
  On{.profile = "everything", .limit = 60s},
};

// The scarce size (SimTransfer.hpp, ScarceSizing) without selective acknowledgement at both ends (and so without
// the loss probe, which needs it), six clients at once as in test_sim_tcp's scarce scenario: what a receiver short
// of room drops is found by duplicate acknowledgements and the timer alone, and nothing is held back for reported
// data - there is none. Thirty seeds: 1.3 s at most on the clean wire, 8.8 s with 5 % loss, 3.8 s with reordering;
// the limits are test_sim_tcp's for the scarce size.
constexpr std::array scarceWires{
  On{               .profile = "clean", .limit = 10s},
  On{            .profile = "loss 5 %", .limit = 60s},
  On{.profile = "reorder 20 % by 3 ms", .limit = 30s},
};

using ScarceNoSack = TimestampsOnly<ScarceSizing>;

static_assert(!ResolvedTraits<ScarceNoSack>::tcpSack
              && ResolvedTraits<ScarceNoSack>::tcpTimestamps);

// A pair's run with six clients at once.
template<typename ClientSizing,
         typename ServerSizing>
[[nodiscard]] Outcome sixClientsBetween(Setup const&     setup,
                                        Wire<FuzzClock>& wire,
                                        bool             family6,
                                        std::uint64_t    seed) {
    Setup crowd   = setup;
    crowd.clients = 6;
    return runTransferBetween<ClientSizing, ServerSizing>(crowd, wire, family6, seed);
}

constexpr std::array pairs{
  Pair{.name  = "without neighbour unreachability detection",
       .size  = Size::board,
       .bytes = 150'000,
       .seeds = 2,
       .run   = &runTransferBetween<Unreaching<BoardSizing>, Unreaching<BoardSizing>>,
       .wires = boardWires   },
  Pair{                                .name  = "loss probe",
       .size  = Size::board,
       .bytes = 150'000,
       .seeds = 5,
       .run   = &runTransferBetween<Probing<BoardSizing>,    Probing<BoardSizing>>,
       .wires = probeWires   },
  Pair{                                 .name  = "all of it",
       .size  = Size::board,
       .bytes = 150'000,
       .seeds = 2,
       .run   = &runTransferBetween<Recovering<BoardSizing>, Recovering<BoardSizing>>,
       .wires = recoveryWires},
  Pair{                   .name  = "timestamps only, scarce",
       .size  = Size::scarce,
       .bytes = 150'000,
       .seeds = 3,
       .run   = &sixClientsBetween<ScarceNoSack,            ScarceNoSack>,
       .wires = scarceWires  },
};

}   // namespace

int main(int   argc,
         char* argv[]) {
    return pairsMain({.program = "test_sim_options_board", .pairs = pairs}, argc, argv);
}

// Two nodes with room for many segments, a bad wire between them, and a transfer (SimOptions.hpp: how to run one pair
// or one seed of it): only one of the two TCP options at both ends, and the tail loss probe or the proportional rate
// reduction by itself.

#include "SimOptions.hpp"

#include <array>

namespace {

using namespace NetSim;
using namespace NetSim::OptionPairs;

// With room enough is under way for a loss to be repaired by duplicate acknowledgements: where a scoreboard, or
// none, makes the difference.
constexpr std::array roomyWires{
  On{            .profile = "loss 1 %", .limit = 60s},
  On{.profile = "reorder 20 % by 3 ms", .limit = 60s},
};

// The proportional rate reduction alone, without the loss probe.
template<typename Size>
struct Proportional : Size {
    static constexpr TcpFeatures features{.proportionalRate = true};
};

constexpr std::array pairs{
  Pair{  .name  = "timestamps only, roomy",
       .size  = Size::roomy,
       .bytes = 300'000,
       .seeds = 2,
       .run   = &runTransferBetween<TimestampsOnly<RoomySizing>, TimestampsOnly<RoomySizing>>,
       .wires = roomyWires   },
  Pair{       .name  = "loss probe, roomy",
       .size  = Size::roomy,
       .bytes = 300'000,
       .seeds = 2,
       .run   = &runTransferBetween<Probing<RoomySizing>,        Probing<RoomySizing>>,
       .wires = recoveryWires},
  Pair{.name  = "proportional rate, roomy",
       .size  = Size::roomy,
       .bytes = 300'000,
       .seeds = 2,
       .run   = &runTransferBetween<Proportional<RoomySizing>,   Proportional<RoomySizing>>,
       .wires = recoveryWires},
  Pair{        .name  = "SACK only, roomy",
       .size  = Size::roomy,
       .bytes = 300'000,
       .seeds = 2,
       .run   = &runTransferBetween<SackOnly<RoomySizing>,       SackOnly<RoomySizing>>,
       .wires = roomyWires   },
};

}   // namespace

int main(int   argc,
         char* argv[]) {
    return pairsMain({.program = "test_sim_options_roomy", .pairs = pairs}, argc, argv);
}

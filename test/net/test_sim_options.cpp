// Two nodes of this stack that do not offer the same TCP options, a bad wire between them, and a transfer
// (SimOptions.hpp: how to run one pair or one seed of it).
//
// Timestamps (RFC 7323 section 3) and selective acknowledgement (RFC 2018) are each used on a connection only when
// both ends offer them in their SYN. Every other simulated test runs two nodes that offer both; here each pair of
// ends is one of the other cases:
//
//   everything / nothing     one end has both options and finds neither answered: its code runs with them
//   nothing / everything     negotiated off - not the same path as the options compiled out
//   nothing / nothing        both compiled out: retransmission by the timer and by duplicate acknowledgements alone
//   timestamps only          no selective acknowledgement: loss recovery without a scoreboard
//   SACK only                no timestamps: round-trip samples from unretransmitted segments only, four SACK blocks
//   timestamps / SACK        each end has what the other lacks: nothing in common
//
// The two single-option pairs with room for many segments: test_sim_options_roomy; timestamps only on the scarce size:
// test_sim_options_board.

#include "SimOptions.hpp"

#include <array>

namespace {

using namespace NetSim;
using namespace NetSim::OptionPairs;

constexpr std::array pairs{
  Pair{.name  = "everything / nothing",
       .size  = Size::board,
       .bytes = 150'000,
       .seeds = 3,
       .run   = &runTransferBetween<BoardSizing,        Nothing<BoardSizing>>,
       .wires = boardWires},
  Pair{.name  = "nothing / everything",
       .size  = Size::board,
       .bytes = 150'000,
       .seeds = 3,
       .run   = &runTransferBetween<Nothing<BoardSizing>,                 BoardSizing>,
       .wires = boardWires},
  Pair{   .name  = "nothing / nothing",
       .size  = Size::board,
       .bytes = 150'000,
       .seeds = 3,
       .run   = &runTransferBetween<Nothing<BoardSizing>,        Nothing<BoardSizing>>,
       .wires = boardWires},
  Pair{     .name  = "timestamps only",
       .size  = Size::board,
       .bytes = 150'000,
       .seeds = 3,
       .run   = &runTransferBetween<TimestampsOnly<BoardSizing>, TimestampsOnly<BoardSizing>>,
       .wires = boardWires},
  Pair{           .name  = "SACK only",
       .size  = Size::board,
       .bytes = 150'000,
       .seeds = 3,
       .run   = &runTransferBetween<SackOnly<BoardSizing>,       SackOnly<BoardSizing>>,
       .wires = boardWires},
  Pair{   .name  = "timestamps / SACK",
       .size  = Size::board,
       .bytes = 150'000,
       .seeds = 3,
       .run   = &runTransferBetween<TimestampsOnly<BoardSizing>,       SackOnly<BoardSizing>>,
       .wires = boardWires},
};

}   // namespace

int main(int   argc,
         char* argv[]) {
    return pairsMain({.program = "test_sim_options", .pairs = pairs}, argc, argv);
}

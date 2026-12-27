// Two nodes with room for many segments that both have what acts on the window in a recovery, a bad wire between them,
// and a transfer (SimOptions.hpp: how to run one pair or one seed of it): F-RTO and the duplicate SACK each by itself,
// without the loss probe, and all of it together.

#include "SimOptions.hpp"

#include <array>

namespace {

using namespace NetSim;
using namespace NetSim::OptionPairs;

// What acts on the window in a recovery (features.forwardRto, duplicateSack), each alone, without the loss probe.
template<typename Size>
struct Forward : Size {
    static constexpr TcpFeatures features{.forwardRto = true};
};

template<typename Size>
struct Duplicate : Size {
    static constexpr TcpFeatures features{.duplicateSack = true};
};

constexpr std::array pairs{
  Pair{   .name  = "forward RTO, roomy",
       .size  = Size::roomy,
       .bytes = 300'000,
       .seeds = 2,
       .run   = &runTransferBetween<Forward<RoomySizing>,    Forward<RoomySizing>>,
       .wires = recoveryWires},
  Pair{.name  = "duplicate SACK, roomy",
       .size  = Size::roomy,
       .bytes = 300'000,
       .seeds = 2,
       .run   = &runTransferBetween<Duplicate<RoomySizing>,  Duplicate<RoomySizing>>,
       .wires = recoveryWires},
  Pair{     .name  = "all of it, roomy",
       .size  = Size::roomy,
       .bytes = 300'000,
       .seeds = 2,
       .run   = &runTransferBetween<Recovering<RoomySizing>, Recovering<RoomySizing>>,
       .wires = recoveryWires},
};

// 50 failed on RtoAudit, the oracle, not on the stack: a second timeout in F-RTO's step 3, the new data of step 2b
// lost - the acknowledgement step 3 waits for was never drawn (RFC 5682 section 3.1). 2703 and 1315 too: that
// acknowledgement came, overtaken by data its sender sent after it, and was refused as old. 1279 failed on the stack:
// what the peer had reported before the timeout, reported again in step 3, called the timeout spurious, and the hole
// waited for the next one.
constexpr std::array onceFailed{
  OnceFailed{"forward RTO, roomy",
             "loss 5 %",  true,
             50,                "RtoAudit: F-RTO's new data lost in step 3"  },
  OnceFailed{"forward RTO, roomy",
             "everything", false,
             2703,        "RtoAudit: a report overtaken by its sender's data"},
  OnceFailed{"forward RTO, roomy",
             "everything",  true,
             1315,        "RtoAudit: a report overtaken by its sender's data"},
  OnceFailed{"forward RTO, roomy",
             "everything",  true,
             1279, "a report from before the timeout read as F-RTO's verdict"},
};

}   // namespace

int main(int   argc,
         char* argv[]) {
    return pairsMain(
      {.program = "test_sim_options_recovery", .pairs = pairs, .onceFailed = onceFailed},
      argc,
      argv);
}

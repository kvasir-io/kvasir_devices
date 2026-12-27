#pragma once
// Two nodes of this stack that do not offer the same TCP options or run with a feature switched, a bad wire between
// them, and a transfer: what the tests of such pairs share. A test is a table of pairs (`Pair`: the two ends' sizings
// behind one function, the wires) and `pairsMain`, which runs all of it, a cell of it or one run, by its arguments:
//
//   PROGRAM                                                                    (the whole table, and what once failed)
//   PROGRAM --seeds FIRST COUNT                                                (the whole table, COUNT seeds a cell)
//   PROGRAM --pair NAME --profile NAME --family 4|6 --seed N [--pcap FILE]     (one run again)
//
//   test_sim_options            what the two ends offer, at the size of a small board
//   test_sim_options_board      one feature on or off at that size, and a scarce receiver
//   test_sim_options_roomy      room for many segments: one option alone, the loss probe, the proportional rate
//   test_sim_options_recovery   room for many segments: what acts on the window in a recovery
//
// What a run has to end like is what test_sim_tcp asks (SimTransfer.hpp, Outcome): the bytes exact or a failure
// said, in time, both ends closed, nothing held, every frame accounted for and well-formed - and on a quiet wire
// nothing repaired.
//
// The seeds of the default run are fixed; a seed a wider run once found failing goes into the test's `onceFailed` and
// is run again on every run of everything.

#include "SimProfiles.hpp"
#include "SimTransfer.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace NetSim::OptionPairs {

inline int failures = 0;
inline int checks   = 0;

inline void check(bool               ok,
                  std::string const& what) {
    ++checks;
    std::printf("  %-108s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

// A node's traits by what it offers. `Everything` is the size as it stands: both options are on by default.
template<typename Size>
using Nothing = Offering<Size, false, false>;
template<typename Size>
using TimestampsOnly = Offering<Size, true, false>;
template<typename Size>
using SackOnly = Offering<Size, false, true>;

static_assert(ResolvedTraits<BoardSizing>::tcpTimestamps && ResolvedTraits<BoardSizing>::tcpSack);
static_assert(!ResolvedTraits<Nothing<BoardSizing>>::tcpTimestamps
              && !ResolvedTraits<Nothing<BoardSizing>>::tcpSack);
static_assert(ResolvedTraits<TimestampsOnly<BoardSizing>>::tcpTimestamps
              && !ResolvedTraits<TimestampsOnly<BoardSizing>>::tcpSack);
static_assert(!ResolvedTraits<SackOnly<BoardSizing>>::tcpTimestamps
              && ResolvedTraits<SackOnly<BoardSizing>>::tcpSack);

using Run = Outcome (*)(Setup const&,
                        Wire<FuzzClock>&,
                        bool,
                        std::uint64_t);

struct Pair {
    std::string_view    name;   // the client's offer / the server's
    Size                size;
    std::size_t         bytes;
    std::uint64_t       seeds;
    Run                 run;
    std::span<On const> wires;
};

// The limits are test_sim_tcp's for the same wires: an option less must not make a transfer many times slower.
constexpr std::array boardWires{
  On{               .profile = "clean",  .limit = 5s},
  On{            .profile = "loss 5 %", .limit = 60s},
  On{.profile = "reorder 20 % by 3 ms", .limit = 10s},
  On{          .profile = "everything", .limit = 60s},
};

// The tail loss probe (features.lossProbe) at both ends, on the wires where a tail is lost - and on the clean one,
// where a probe would be a finding (SimTransfer.hpp, signsOfRepair).
template<typename Size>
struct Probing : Size {
    static constexpr TcpFeatures features{.lossProbe = true};
};

static_assert(ResolvedTraits<Probing<BoardSizing>>::tcpLossProbe);

// What acts on the window in a recovery as well (features.proportionalRate, forwardRto, duplicateSack).
template<typename Size>
struct Recovering : Size {
    static constexpr TcpFeatures features{.lossProbe        = true,
                                          .proportionalRate = true,
                                          .forwardRto       = true,
                                          .duplicateSack    = true};
};

static_assert(ResolvedTraits<Recovering<BoardSizing>>::tcpRecoveryExtras);

constexpr std::array recoveryWires{
  On{               .profile = "clean",  .limit = 10s},
  On{            .profile = "loss 1 %",  .limit = 60s},
  On{            .profile = "loss 5 %", .limit = 300s},
  On{.profile = "reorder 20 % by 3 ms",  .limit = 60s},
  On{         .profile = "jitter 8 ms",  .limit = 60s},
  On{.profile = "1 Mbit/s, queue of 8",  .limit = 60s},
  On{          .profile = "everything", .limit = 300s},
};

[[nodiscard]] inline Outcome transfer(Pair const&   pair,
                                      On const&     on,
                                      bool          family6,
                                      std::uint64_t seed,
                                      char const*   capture = nullptr) {
    Wire<FuzzClock> wire{seed};
    if(capture != nullptr && !wire.capture(capture)) {
        std::printf("  cannot write %s\n", capture);
    }
    return pair.run(Setup{.size  = pair.size,
                          .bytes = pair.bytes,
                          .spec  = profileNamed(on.profile).spec,
                          .limit = on.limit},
                    wire,
                    family6,
                    seed);
}

// One cell of the table: a pair, a wire, a family, `count` seeds from `first`.
inline void cell(std::string_view program,
                 Pair const&      pair,
                 On const&        on,
                 bool             family6,
                 std::uint64_t    first,
                 std::uint64_t    count) {
    std::vector<std::chrono::milliseconds> times;
    std::uint32_t                          timeouts  = 0;
    std::uint32_t                          fast      = 0;
    bool                                   good      = true;
    std::string                            firstFail = {};
    for(std::uint64_t seed = first; seed < first + count; ++seed) {
        auto const outcome = transfer(pair, on, family6, seed);
        if(!outcome.good(on.limit.has_value()) && firstFail.empty()) {
            firstFail = "seed " + std::to_string(seed) + ": " + explain(outcome)
                      + "\n      again: " + std::string{program} + " --pair '"
                      + std::string{pair.name} + "' --profile '" + std::string{on.profile}
                      + "' --family " + (family6 ? "6" : "4") + " --seed " + std::to_string(seed)
                      + " --pcap sim.pcap";
        }
        good = good && outcome.good(on.limit.has_value());
        timeouts += outcome.timeouts;
        fast += outcome.fastRetransmits;
        times.push_back(outcome.took);
    }
    std::ranges::sort(times);
    check(good,
          std::string{pair.name} + ", " + std::string{on.profile}
            + (family6 ? ", IPv6: " : ", IPv4: ") + std::to_string(count) + " seeds, "
            + seconds(times.front()) + " / " + seconds(times[times.size() / 2]) + " / "
            + seconds(times.back()) + " s; " + std::to_string(timeouts) + " timeouts, "
            + std::to_string(fast) + " fast retransmits");
    if(!good) { std::printf("      %s\n", firstFail.c_str()); }
}

// Seeds a wider run once found failing, run again on every run of everything: the pair, the wire, the family, the
// seed - and what it found, for the line it prints.
struct OnceFailed {
    std::string_view pair;
    std::string_view profile;
    bool             family6;
    std::uint64_t    seed;
    std::string_view found;
};

// A test: its name, for the lines that say how to run something again, and its tables.
struct Table {
    std::string_view            program;
    std::span<Pair const>       pairs;
    std::span<OnceFailed const> onceFailed{};
};

inline void seedsThatOnceFailed(Table const& table) {
    for(auto const& known : table.onceFailed) {
        auto const pair = std::ranges::find(table.pairs, known.pair, &Pair::name);
        if(pair == std::ranges::end(table.pairs)) {
            check(false,
                  "a seed that once failed names a pair there is: " + std::string{known.pair});
            continue;
        }
        auto const on = std::ranges::find(pair->wires, known.profile, &On::profile);
        if(on == std::ranges::end(pair->wires)) {
            check(false,
                  "a seed that once failed names a wire there is: " + std::string{known.profile});
            continue;
        }
        auto const outcome = transfer(*pair, *on, known.family6, known.seed);
        check(outcome.good(on->limit.has_value()),
              "seed " + std::to_string(known.seed) + " of '" + std::string{known.pair} + "', "
                + std::string{known.profile} + (known.family6 ? ", IPv6" : ", IPv4")
                + " again: " + explain(outcome));
        std::printf("      it once found: %s\n", std::string{known.found}.c_str());
    }
}

[[nodiscard]] inline std::uint64_t number(char const* text) {
    std::uint64_t value = 0;
    (void)std::from_chars(text, text + std::strlen(text), value);
    return value;
}

[[nodiscard]] inline int pairsMain(Table const& table,
                                   int          argc,
                                   char*        argv[]) {
    std::uint64_t    first       = 1;
    std::uint64_t    count       = 0;   // zero: each pair's own
    std::string_view onlyPair    = {};
    std::string_view onlyProfile = {};
    int              family      = 0;
    char const*      capture     = nullptr;
    bool             single      = false;
    for(int i = 1; i < argc; ++i) {
        std::string_view const option = argv[i];
        if(option == "--seeds" && i + 2 < argc) {
            first = number(argv[++i]);
            count = std::max<std::uint64_t>(1, number(argv[++i]));
        } else if(option == "--seed" && i + 1 < argc) {
            first  = number(argv[++i]);
            count  = 1;
            single = true;
        } else if(option == "--pair" && i + 1 < argc) {
            onlyPair = argv[++i];
        } else if(option == "--profile" && i + 1 < argc) {
            onlyProfile = argv[++i];
        } else if(option == "--family" && i + 1 < argc) {
            family = static_cast<int>(number(argv[++i]));
        } else if(option == "--pcap" && i + 1 < argc) {
            capture = argv[++i];
        } else {
            std::printf(
              "usage: %s [--seeds FIRST COUNT] [--pair NAME] [--profile NAME] "
              "[--family 4|6] [--seed N [--pcap FILE]]\n",
              std::string{table.program}.c_str());
            return 2;
        }
    }

    std::printf(
      "simulation: an echo between two nodes that offer different TCP options (the client's / the "
      "server's);\nsimulated seconds until the last byte is back (least / median / most)\n");
    bool ran = false;
    for(auto const& pair : table.pairs) {
        if(!onlyPair.empty() && pair.name != onlyPair) { continue; }
        for(auto const& on : pair.wires) {
            if(!onlyProfile.empty() && on.profile != onlyProfile) { continue; }
            for(bool const family6 : {false, true}) {
                if((family == 4 && family6) || (family == 6 && !family6)) { continue; }
                ran = true;
                if(!single) {
                    cell(table.program, pair, on, family6, first, count != 0 ? count : pair.seeds);
                    continue;
                }
                auto const outcome = transfer(pair, on, family6, first, capture);
                std::printf(
                  "  %s, %s, IPv%c, seed %llu: %s; %s s, %u timeouts, %u fast retransmits\n",
                  std::string{pair.name}.c_str(),
                  std::string{on.profile}.c_str(),
                  family6 ? '6' : '4',
                  static_cast<unsigned long long>(first),
                  explain(outcome).c_str(),
                  seconds(outcome.took).c_str(),
                  outcome.timeouts,
                  outcome.fastRetransmits);
                check(outcome.good(on.limit.has_value()), "that run");
            }
        }
    }
    if(!ran) {
        std::printf("nothing of that name; the pairs of this test and their wires:\n");
        for(auto const& pair : table.pairs) {
            std::printf("  '%s':", std::string{pair.name}.c_str());
            for(auto const& on : pair.wires) {
                std::printf(" '%s'", std::string{on.profile}.c_str());
            }
            std::printf("\n");
        }
        return 2;
    }
    if(onlyPair.empty() && onlyProfile.empty() && family == 0 && !single) {
        seedsThatOnceFailed(table);
    }

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

}   // namespace NetSim::OptionPairs

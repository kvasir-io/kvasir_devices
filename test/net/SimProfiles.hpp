#pragma once
// SimProfiles: the kinds of bad wire the simulated transfers run on, by name.

#include "Impairment.hpp"

#include <array>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <optional>
#include <string>
#include <string_view>

namespace NetSim {

using namespace std::chrono_literals;

// A kind of wire.
struct Profile {
    std::string_view name;
    ImpairmentSpec   spec;
};

constexpr std::chrono::nanoseconds fastWire = megabits(100);

constexpr std::array profiles{
  Profile{               .name = "clean",.spec = {.byteTime = fastWire}                                         },
  Profile{            .name = "loss 1 %",    .spec = {.loss = Chance::percent(1), .byteTime = fastWire}},
  Profile{            .name = "loss 5 %",    .spec = {.loss = Chance::percent(5), .byteTime = fastWire}},
  Profile{           .name = "loss 20 %",   .spec = {.loss = Chance::percent(20), .byteTime = fastWire}},
  Profile{     .name = "duplicates 10 %",
          .spec = {.duplicate = Chance::percent(10), .byteTime = fastWire}                             },
  Profile{.name = "reorder 20 % by 3 ms",
          .spec = {.reorder = Chance::percent(20), .reorderHold = 3ms, .byteTime = fastWire}           },
  Profile{         .name = "jitter 8 ms",                 .spec = {.jitter = 8ms, .byteTime = fastWire}},
  // A flipped bit anywhere in the frame: the checksums have to catch it, and the transfer goes on.
  Profile{         .name = "corrupt 2 %", .spec = {.corrupt = Chance::percent(2), .byteTime = fastWire}},
  Profile{        .name = "delay 100 ms",                .spec = {.delay = 100ms, .byteTime = fastWire}},
  Profile{.name = "1 Mbit/s, queue of 8",           .spec = {.byteTime = megabits(1), .queueFrames = 8}},
  // A path that drops every frame over 1000 octets and tells nobody (no Packet Too Big): a full-size segment never
  // arrives, one of half the size does.
  Profile{.name = "black hole at 1000 B",          .spec = {.byteTime = fastWire, .largestFrame = 1000}},
  Profile{          .name = "everything",
          .spec = {.loss        = Chance::percent(3),
          .corrupt     = Chance::percent(1),
          .duplicate   = Chance::percent(3),
          .reorder     = Chance::percent(10),
          .delay       = 5ms,
          .jitter      = 2ms,
          .reorderHold = 4ms,
          .byteTime    = megabits(10),
          .queueFrames = 16}                                                                           },
};

// A wire of a scenario: which, and how long the bytes may take on it. No limit: the stack may give up on this
// wire, and then has to say so - everything else is still asked of the run.
struct On {
    std::string_view                    profile;
    std::optional<std::chrono::seconds> limit;
};

[[nodiscard]] inline Profile const& profileNamed(std::string_view name) {
    for(auto const& profile : profiles) {
        if(profile.name == name) { return profile; }
    }
    std::printf("no profile '%s'\n", std::string{name}.c_str());
    std::exit(2);
}

}   // namespace NetSim

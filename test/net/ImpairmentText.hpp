#pragma once
// The settings of a bad wire as a command line gives them (host_node --impair-in/--impair-out, net_bridge
// --a-to-b/--b-to-a), into an ImpairmentSpec:
//
//     loss=1%,corrupt=0.5%,dup=2%,reorder=10%,hold=3ms,delay=20ms,jitter=5ms,rate=10mbit,queue=32,largest=1294
//
// any of them, in any order, separated by commas. Chances in percent, to two places; times in whole ms or us; the
// rate in whole megabits a second; `queue` in frames, `largest` in octets. Nothing for a text that says anything
// else: a wire that is not the one asked for would be worse than none.

#include "Impairment.hpp"

#include <charconv>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string_view>
#include <system_error>

namespace NetSim {

[[nodiscard]] inline std::optional<ImpairmentSpec> parseImpairment(std::string_view text) {
    ImpairmentSpec spec{};
    while(!text.empty()) {
        auto const comma = text.find(',');
        auto const item  = text.substr(0, comma);
        text = comma == std::string_view::npos ? std::string_view{} : text.substr(comma + 1);
        auto const equals = item.find('=');
        if(equals == std::string_view::npos) { return std::nullopt; }
        auto const key   = item.substr(0, equals);
        auto       value = item.substr(equals + 1);

        // The digits at the front of `value`, taken off it; nothing when there are none.
        auto const digits = [&]() -> std::optional<std::uint32_t> {
            std::uint32_t number = 0;
            auto const result = std::from_chars(value.data(), value.data() + value.size(), number);
            if(result.ec != std::errc{} || result.ptr == value.data()) { return std::nullopt; }
            value.remove_prefix(static_cast<std::size_t>(result.ptr - value.data()));
            return number;
        };
        auto const chance = [&]() -> std::optional<Chance> {
            auto const whole = digits();
            if(!whole) { return std::nullopt; }
            std::uint32_t hundredths = 0;
            if(value.starts_with('.')) {
                value.remove_prefix(1);
                auto const places = value.find('%');
                auto const part   = digits();
                if(!part || places == 0 || places > 2) { return std::nullopt; }
                hundredths = places == 1 ? *part * 10 : *part;
            }
            if(value != "%") { return std::nullopt; }
            return Chance::percent(*whole, hundredths);
        };
        auto const duration = [&]() -> std::optional<std::chrono::microseconds> {
            auto const count = digits();
            if(!count) { return std::nullopt; }
            if(value == "ms") { return std::chrono::milliseconds{*count}; }
            if(value == "us") { return std::chrono::microseconds{*count}; }
            return std::nullopt;
        };
        auto const count = [&](std::string_view unit) -> std::optional<std::uint32_t> {
            auto const number = digits();
            return number && value == unit ? number : std::nullopt;
        };

        bool good = false;
        if(key == "loss" || key == "corrupt" || key == "dup" || key == "reorder") {
            if(auto const parsed = chance()) {
                (key == "loss"      ? spec.loss
                 : key == "corrupt" ? spec.corrupt
                 : key == "dup"     ? spec.duplicate
                                    : spec.reorder) = *parsed;
                good                            = true;
            }
        } else if(key == "delay" || key == "jitter" || key == "hold") {
            if(auto const parsed = duration()) {
                (key == "delay"    ? spec.delay
                 : key == "jitter" ? spec.jitter
                                   : spec.reorderHold) = *parsed;
                good                                   = true;
            }
        } else if(key == "rate") {
            if(auto const parsed = count("mbit"); parsed && *parsed != 0) {
                spec.byteTime = megabits(*parsed);
                good          = true;
            }
        } else if(key == "queue" || key == "largest") {
            if(auto const parsed = count("")) {
                (key == "queue" ? spec.queueFrames : spec.largestFrame) = *parsed;
                good                                                    = true;
            }
        }
        if(!good) { return std::nullopt; }
    }
    return spec;
}

}   // namespace NetSim

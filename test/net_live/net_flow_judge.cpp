// net_flow_judge: a capture judged by FlowCheck (test/net/FlowCheck.hpp) - from each end that sent TCP in it.
//
//     net_flow_judge capture.pcap
//     net_flow_judge --mac 02:00:00:00:00:02 capture.pcap
//     dumpcap -i <interface> -P -w - -a duration:60 | net_flow_judge --mac <an end's address> -
//
// Each end is a station: the frames it sent (its hardware address is their source) and those it was given (theirs is
// the destination, or it is a group address) go through a FlowCheck of its own, with the capture's time stamps. Every
// finding is one line: the frame's number in the capture, its time from the first frame, the end, the rule. A capture
// taken where frames are lost holds only what got through: from the side of the loss, frames an end sent are missing
// (net_bridge --pcap, the simulation's --pcap) - take it on the end's own link to judge that end.
//
// Without --mac every end is judged, which takes two readings of the file (not of `-`). Options only; no environment
// variable is read. Exit status: 0 nothing to object to, 1 a finding, 2 the capture or the command line could not be
// read.

#include "FlowCheck.hpp"
#include "PcapReader.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <map>
#include <optional>
#include <span>
#include <string_view>
#include <system_error>
#include <vector>

namespace {

using Mac = std::array<std::uint8_t, 6>;
using std::chrono::milliseconds;

struct Options {
    char const*      capture{nullptr};
    std::vector<Mac> ends{};
    milliseconds     delayedAck{500};
    milliseconds     immediateAck{50};
    std::uint64_t    mostLines{40};
};

void usage() {
    std::fputs(
      "usage: net_flow_judge [--mac ADDRESS]... [--delayed-ack MS] [--immediate-ack MS] [--lines "
      "N] CAPTURE | -\n"
      "\n"
      "  --mac ADDRESS       judge the end with this hardware address (repeatable); default every "
      "end that\n"
      "                      sent a TCP segment (not with -)\n"
      "  --delayed-ack MS    how long an acknowledgement may wait (default 500, RFC 9293 MUST-40)\n"
      "  --immediate-ack MS  how long an answer that is owed at once may take (default 50)\n"
      "  --lines N           print at most N findings (default 40); all are counted\n"
      "  CAPTURE             a pcap file, or - for the standard input\n",
      stderr);
}

[[nodiscard]] std::optional<Mac> macFrom(std::string_view text) {
    Mac mac{};
    for(std::size_t i = 0; i < mac.size(); ++i) {
        if(text.size() < 2) { return std::nullopt; }
        auto const digits = text.substr(0, 2);
        auto const result = std::from_chars(digits.begin(), digits.end(), mac[i], 16);
        if(result.ec != std::errc{} || result.ptr != digits.end()) { return std::nullopt; }
        text.remove_prefix(2);
        if(i + 1 < mac.size()) {
            if(text.empty() || text.front() != ':') { return std::nullopt; }
            text.remove_prefix(1);
        }
    }
    if(!text.empty()) { return std::nullopt; }
    return mac;
}

[[nodiscard]] bool number(std::string_view text,
                          std::uint64_t&   value) {
    auto const result = std::from_chars(text.data(), text.data() + text.size(), value);
    return result.ec == std::errc{} && result.ptr == text.data() + text.size();
}

[[nodiscard]] bool parse(std::span<char const* const> arguments,
                         Options&                     options) {
    for(std::size_t i = 1; i < arguments.size(); ++i) {
        std::string_view const option{arguments[i]};
        if(!option.starts_with("--")) {
            if(options.capture != nullptr) { return false; }
            options.capture = arguments[i];
            continue;
        }
        if(i + 1 >= arguments.size()) { return false; }
        std::string_view const value{arguments[++i]};
        std::uint64_t          count = 0;
        if(option == "--mac") {
            auto const mac = macFrom(value);
            if(!mac) { return false; }
            options.ends.push_back(*mac);
        } else if(option == "--delayed-ack" && number(value, count)) {
            options.delayedAck = milliseconds{count};
        } else if(option == "--immediate-ack" && number(value, count)) {
            options.immediateAck = milliseconds{count};
        } else if(option == "--lines" && number(value, count)) {
            options.mostLines = count;
        } else {
            return false;
        }
    }
    if(options.capture == nullptr) { return false; }
    return !options.ends.empty() || std::string_view{options.capture} != "-";
}

[[nodiscard]] Mac macAt(std::span<std::byte const> frame,
                        std::size_t                at) {
    Mac mac{};
    for(std::size_t i = 0; i < mac.size(); ++i) {
        mac[i] = std::to_integer<std::uint8_t>(frame[at + i]);
    }
    return mac;
}

// Every end that sent a TCP segment in the capture, in the order of their first one.
[[nodiscard]] std::optional<std::vector<Mac>> endsOf(char const* path) {
    NetSim::PcapReader capture;
    if(!capture.open(path)) { return std::nullopt; }
    std::vector<Mac> ends;
    while(capture.next()) {
        auto const frame = capture.frame();
        if(!WireCheck::FlowCheck::read(frame)) { continue; }
        auto const mac = macAt(frame, 6);
        if(std::ranges::find(ends, mac) == ends.end()) { ends.push_back(mac); }
    }
    return ends;
}

}   // namespace

int main(int   argc,
         char* argv[]) {
    Options options;
    if(!parse(std::span<char const* const>{argv, static_cast<std::size_t>(argc)}, options)) {
        usage();
        return 2;
    }
    if(options.ends.empty()) {
        auto ends = endsOf(options.capture);
        if(!ends) {
            std::fprintf(stderr,
                         "net_flow_judge: %s: not a pcap capture of Ethernet frames\n",
                         options.capture);
            return 2;
        }
        options.ends = std::move(*ends);
    }
    NetSim::PcapReader capture;
    if(!capture.open(options.capture)) {
        std::fprintf(stderr,
                     "net_flow_judge: %s: not a pcap capture of Ethernet frames\n",
                     options.capture);
        return 2;
    }
    std::vector<WireCheck::FlowCheck> checks(
      options.ends.size(),
      WireCheck::FlowCheck{
        {.delayedAck = options.delayedAck, .immediateAck = options.immediateAck}
    });
    std::uint64_t                             frames   = 0;
    std::uint64_t                             findings = 0;
    std::map<std::string_view, std::uint64_t> byRule;
    std::optional<std::chrono::microseconds>  first{};
    while(capture.next()) {
        ++frames;
        auto const frame = capture.frame();
        auto const when  = capture.when();
        if(!first) { first = when; }
        if(frame.size() < 14) { continue; }
        auto const to   = macAt(frame, 0);
        auto const from = macAt(frame, 6);
        for(std::size_t end = 0; end < options.ends.size(); ++end) {
            auto const& mac  = options.ends[end];
            bool const  sent = from == mac;
            if(!sent && to != mac && (to[0] & 1U) == 0) { continue; }
            auto const rule = checks[end].broken(frame, sent, when);
            if(!rule) { continue; }
            ++byRule[*rule];
            if(findings++ < options.mostLines) {
                std::printf("frame %llu at %.6f s, %02x:%02x:%02x:%02x:%02x:%02x: %.*s\n",
                            static_cast<unsigned long long>(frames),
                            std::chrono::duration<double>(when - *first).count(),
                            mac[0],
                            mac[1],
                            mac[2],
                            mac[3],
                            mac[4],
                            mac[5],
                            static_cast<int>(rule->size()),
                            rule->data());
            }
        }
    }
    std::printf("%llu frames, %zu ends judged, %llu findings\n",
                static_cast<unsigned long long>(frames),
                options.ends.size(),
                static_cast<unsigned long long>(findings));
    for(auto const& [rule, count] : byRule) {
        std::printf("  %llu x %.*s\n",
                    static_cast<unsigned long long>(count),
                    static_cast<int>(rule.size()),
                    rule.data());
    }
    return findings == 0 ? 0 : 1;
}

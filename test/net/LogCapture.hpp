#pragma once
// The debug lines of one test TU, kept: UC_LOG_D records its format string and its arguments (the shim,
// shims/uc_log/uc_log.hpp, never evaluates them). For a test of what a line SAYS - the CH390's link-up line with its
// speed and duplex, which nothing above the driver sees.
//
// Include it FIRST in the TU, before anything that includes uc_log: it takes the shim in (#pragma once keeps it from
// coming again) and replaces UC_LOG_D; NET_LOG_D lines, which become UC_LOG_D, are recorded too. An argument is kept
// as text when it is an integer, a bool or a string, and reads "?" otherwise; Line::text() puts them in place of the
// format's {} fields in order (a field's format spec is not applied: an integer is always decimal).
//
// Warning and error lines are recorded as well - for a test of a driver that has to SAY what it met - and go on to the
// shim's gate, which fails the program on one no test expected (shims/uc_log/uc_log.hpp): a line a test reads with
// last() is expected, so is one it names with UcLogShim::allow / UcLogShim::taken.
//
// Each line once per event: event() marks where one begins (a reset, a link coming up, a frame), saidTwice() names
// every line said more than once since - same format, same arguments. A driver that handles one event twice says its
// line twice: the TC6 bring-up read STATUS0 a second time after the read that saw RESETC and logged "reset complete"
// twice for one reset, which only a device's log showed (the shim drops every line a TU does not record).
#include "uc_log/uc_log.hpp"

#include <algorithm>
#include <concepts>
#include <cstddef>
#include <ranges>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

namespace LogCapture {

struct Line {
    std::string_view         format;
    std::vector<std::string> args;

    [[nodiscard]] std::string text() const {
        std::string out;
        std::size_t next = 0;
        for(std::size_t i = 0; i < format.size(); ++i) {
            if(format[i] == '{' && i + 1 < format.size() && format[i + 1] != '{') {
                auto const close = format.find('}', i);
                if(close == std::string_view::npos) { break; }
                out += next < args.size() ? args[next] : std::string{"<missing>"};
                ++next;
                i = close;
                continue;
            }
            out += format[i];
        }
        return out;
    }
};

inline std::vector<Line> lines{};

template<typename T>
[[nodiscard]] std::string argText(T const& value) {
    if constexpr(std::same_as<T, bool>) {
        return value ? "true" : "false";
    } else if constexpr(std::is_integral_v<T>) {
        return std::to_string(value);
    } else if constexpr(std::is_convertible_v<T const&, std::string_view>) {
        return std::string{std::string_view{value}};
    } else {
        return "?";
    }
}

template<typename... Args>
void record(std::string_view format,
            Args const&... args) {
    lines.push_back(Line{format, {argText(args)...}});
}

// Where the event under test began in `lines` (event()); a test that clears `lines` begins one as well.
inline std::size_t eventBegins = 0;

inline void event() { eventBegins = lines.size(); }

// The text of every line said more than once since event(), once each, in the order first said.
[[nodiscard]] inline std::vector<std::string> saidTwice() {
    std::vector<std::string> said;
    std::vector<std::string> twice;
    auto const from = static_cast<std::ptrdiff_t>(std::min(eventBegins, lines.size()));
    for(auto const& line : std::ranges::subrange(lines.begin() + from, lines.end())) {
        auto text = line.text();
        if(std::ranges::find(said, text) == said.end()) {
            said.push_back(std::move(text));
        } else if(std::ranges::find(twice, text) == twice.end()) {
            twice.push_back(std::move(text));
        }
    }
    return twice;
}

// The last recorded line whose format starts with `prefix`, as text; empty when none.
[[nodiscard]] inline std::string last(std::string_view prefix) {
    (void)UcLogShim::taken(prefix);
    for(auto const& line : std::views::reverse(lines)) {
        if(line.format.starts_with(prefix)) { return line.text(); }
    }
    return {};
}

}   // namespace LogCapture

#undef UC_LOG_D
#define UC_LOG_D(...) ::LogCapture::record(__VA_ARGS__)
#undef UC_LOG_W
#define UC_LOG_W(...)                                                    \
    (::UcLogShim::gate.log("warning", #__VA_ARGS__, __FILE__, __LINE__), \
     ::LogCapture::record(__VA_ARGS__))
#undef UC_LOG_E
#define UC_LOG_E(...)                                                  \
    (::UcLogShim::gate.log("error", #__VA_ARGS__, __FILE__, __LINE__), \
     ::LogCapture::record(__VA_ARGS__))

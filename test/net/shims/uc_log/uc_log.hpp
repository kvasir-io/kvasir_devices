#pragma once
// The logging shim of the host tests and fuzz targets.
//
// The real uc_log serialises through remote_fmt into an RTT buffer, which is meaningless off-target and would
// dominate the fuzzing loop's run time. The stack only ever *calls* these macros, so replacing them with a sink that
// evaluates nothing keeps the code under test byte-identical in behaviour while removing the transport.
//
// Arguments are deliberately NOT evaluated: a fuzz target must not depend on a logging side effect, and any argument
// with a side effect would be a bug worth finding rather than preserving.
//
// Each call keeps its argument text as an unevaluated string literal, so two branches that differ only in what they
// log still differ for bugprone-branch-clone (with ((void)0) both bodies looked identical).
//
// A warning or an error is a verdict: the stack says it met something wrong (Log.hpp: a refused input, a lost
// function). In a test it fails the run unless the test expects it - in every program built as a test, that is with
// KVASIR_NET_TEST_LOG_VERDICT defined (test/net/CMakeLists.txt's net_test() defines it). Every warning, error and
// critical line is kept
// by the place that logged it (its text as written - the arguments unevaluated -, the file and line, how often), and
// when the program ends the places no test expected are printed and the exit status is 1, whatever main returned. A
// test that provokes one on purpose says so:
//
//   UcLogShim::allow("tcp: connection pool full");      // from here on, lines starting with this are expected
//   check(UcLogShim::taken("dhcp: lease declined") > 0, // the lines logged so far that start with this, counted
//         "the Decline was logged");                    // once and expected (not a line logged later)
//
// A prefix is matched against the format string (the first argument without its quotes). The other programs on this
// shim are not judged and keep nothing: fuzz targets provoke errors on purpose with every input, and a program that
// stands for a firmware (a node on a network namespace) logs what its peers did to it.

#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <string_view>
#include <vector>

namespace UcLogShim {

// The format string of a line: its text up to the closing quote of the first literal.
[[nodiscard]] inline std::string_view formatOf(std::string_view text) {
    if(!text.starts_with('"')) { return text; }
    text.remove_prefix(1);
    for(std::size_t i = 0; i < text.size(); ++i) {
        if(text[i] == '\\') {
            ++i;
        } else if(text[i] == '"') {
            return text.substr(0, i);
        }
    }
    return text;
}

class Gate {
public:
    Gate() = default;

    Gate(Gate const&)            = delete;
    Gate& operator=(Gate const&) = delete;

    // Where nothing is judged nothing was kept (log), and this has nothing to say.
    ~Gate() {
        std::size_t unexpected = 0;
        for(auto const& site : sites_) {
            if(site.unexpected == 0) { continue; }
            if(unexpected == 0) {
                std::fprintf(stderr,
                             "\nFAILED: a warning or error log line no test expected (a test that "
                             "provokes one says so: UcLogShim::allow / UcLogShim::taken, "
                             "test/net/shims/uc_log/uc_log.hpp):\n");
            }
            ++unexpected;
            std::fprintf(stderr,
                         "  %s %s:%d, %zu times: %s\n",
                         site.level,
                         site.file,
                         site.line,
                         site.unexpected,
                         site.text);
        }
        if(unexpected != 0) {
            std::fflush(stdout);
            std::fflush(stderr);
            std::_Exit(1);
        }
    }

    void log(char const* level,
             char const* text,
             char const* file,
             int         line) {
        if constexpr(judged) {
            Site& site = siteOf(level, text, file, line);
            if(allowed(formatOf(text))) {
                ++site.expected;
            } else {
                ++site.unexpected;
            }
        }
    }

    void allow(std::string_view prefix) {
        allowed_.emplace_back(prefix);
        (void)taken(prefix);
    }

    [[nodiscard]] std::size_t taken(std::string_view prefix) {
        std::size_t count = 0;
        for(auto& site : sites_) {
            if(!formatOf(site.text).starts_with(prefix)) { continue; }
            site.expected += site.unexpected;
            site.unexpected = 0;
            count += site.expected - site.counted;
            site.counted = site.expected;
        }
        return count;
    }

    // Lines logged so far that no test expected.
    [[nodiscard]] std::size_t unexpected() const {
        std::size_t count = 0;
        for(auto const& site : sites_) { count += site.unexpected; }
        return count;
    }

private:
    struct Site {
        char const* level;
        char const* text;   // the macro's arguments as written: the format string literal first
        char const* file;
        int         line;
        std::size_t expected{0};
        std::size_t unexpected{0};
        std::size_t counted{0};   // of `expected`, what taken() has reported
    };

#ifdef KVASIR_NET_TEST_LOG_VERDICT
    static constexpr bool judged = true;
#else
    static constexpr bool judged = false;
#endif

    [[nodiscard]] Site& siteOf(char const* level,
                               char const* text,
                               char const* file,
                               int         line) {
        for(auto& site : sites_) {
            if(site.line == line && std::string_view{site.file} == file
               && std::string_view{site.text} == text)
            {
                return site;
            }
        }
        return sites_.emplace_back(Site{.level = level, .text = text, .file = file, .line = line});
    }

    [[nodiscard]] bool allowed(std::string_view format) const {
        for(auto const& prefix : allowed_) {
            if(format.starts_with(prefix)) { return true; }
        }
        return false;
    }

    std::vector<Site>        sites_{};
    std::vector<std::string> allowed_{};
};

inline Gate gate{};

inline void allow(std::string_view prefix) { gate.allow(prefix); }

[[nodiscard]] inline std::size_t taken(std::string_view prefix) { return gate.taken(prefix); }

[[nodiscard]] inline std::size_t unexpected() { return gate.unexpected(); }

}   // namespace UcLogShim

#define UC_LOG_D(...) ((void)#__VA_ARGS__)
#define UC_LOG_T(...) ((void)#__VA_ARGS__)
#define UC_LOG_I(...) ((void)#__VA_ARGS__)
#define UC_LOG_W(...) ::UcLogShim::gate.log("warning", #__VA_ARGS__, __FILE__, __LINE__)
#define UC_LOG_E(...) ::UcLogShim::gate.log("error", #__VA_ARGS__, __FILE__, __LINE__)
#define UC_LOG_C(...) ::UcLogShim::gate.log("critical", #__VA_ARGS__, __FILE__, __LINE__)

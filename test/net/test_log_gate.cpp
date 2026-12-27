// The host tests' verdict on warnings: a warning, error or critical line no test expected fails the program.
//
// The stack logs a warning when it meets something wrong (Log.hpp). In the host tests these lines went nowhere for
// a long time - the shim evaluated nothing and kept nothing - so a test that passed could have logged a refused
// frame or a lost function in every step. The shim (test/net/shims/uc_log/uc_log.hpp) now keeps each such line by
// the place that logged it, and at the end of the program prints the places no test expected and makes the exit
// status 1, whatever main returned. A test that provokes one on purpose says so with UcLogShim::allow or taken.
//
// Each case runs in a child process of its own - the verdict is given when the program ends - and the parent reads
// its exit status and what it printed: a line no test expected fails the child, one that was allowed or taken does
// not, an information line is no verdict, and a prefix is matched against the format string, not the arguments.
#include <array>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <string>
#include <string_view>
#include <sys/wait.h>
#include <uc_log/uc_log.hpp>
#include <unistd.h>

namespace {

int failures = 0;

void check(bool             ok,
           std::string_view what) {
    std::printf("  %-74.*s %s\n", static_cast<int>(what.size()), what.data(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

struct Ended {
    int         status{-1};   // the exit status, -1 when the child did not exit by itself
    std::string said;         // what it wrote to standard error
};

// `body` in a child process that then ends as a test does - main returns 0 - and what came of it.
Ended inChild(std::function<void()> const& body) {
    std::array<int, 2> pipe{};
    if(::pipe(pipe.data()) != 0) { return {}; }
    std::fflush(stdout);
    pid_t const child = ::fork();
    if(child == 0) {
        ::close(pipe[0]);
        ::dup2(pipe[1], STDERR_FILENO);
        body();
        std::exit(0);
    }
    ::close(pipe[1]);
    Ended                 ended;
    std::array<char, 512> chunk{};
    for(ssize_t got = 0; (got = ::read(pipe[0], chunk.data(), chunk.size())) > 0;) {
        ended.said.append(chunk.data(), static_cast<std::size_t>(got));
    }
    ::close(pipe[0]);
    int status = 0;
    if(child > 0 && ::waitpid(child, &status, 0) == child && WIFEXITED(status)) {
        ended.status = WEXITSTATUS(status);
    }
    return ended;
}

void unexpectedWarningsFail() {
    auto const warned = inChild([] { UC_LOG_W("gate: something wrong {}", 1); });
    check(warned.status == 1, "a warning no test expected: exit status 1, though main returned 0");
    check(warned.said.contains("FAILED: a warning or error log line no test expected"),
          "... and it is said, with the place");
    check(warned.said.contains("test_log_gate.cpp") && warned.said.contains("1 times"),
          "... the file and how often");
    check(inChild([] { UC_LOG_E("gate: an error"); }).status == 1,
          "an error line no test expected fails too");
    check(inChild([] { UC_LOG_C("gate: a critical one"); }).status == 1, "a critical line too");
    check(inChild([] {}).status == 0, "nothing logged: the exit status is main's");
    check(inChild([] {
              UC_LOG_I("gate: information");
              UC_LOG_D("gate: debug");
              UC_LOG_T("gate: trace");
          }).status
            == 0,
          "information, debug and trace lines are no verdict");
}

void expectedWarningsPass() {
    check(inChild([] {
              UcLogShim::allow("gate: provoked");
              UC_LOG_W("gate: provoked here {}", 2);
              UC_LOG_W("gate: provoked here {}", 3);
          }).status
            == 0,
          "allowed before: the lines that start with it pass");
    check(inChild([] {
              UcLogShim::allow("gate: provoked");
              UC_LOG_W("gate: something else");
          }).status
            == 1,
          "allowed: only what starts with it");
    check(inChild([] {
              UC_LOG_W("gate: taken afterwards");
              if(UcLogShim::taken("gate: taken") != 1) { std::exit(7); }
              if(UcLogShim::taken("gate: taken") != 0) { std::exit(8); }
          }).status
            == 0,
          "taken afterwards: counted once, and expected from then on");
    check(inChild([] {
              UC_LOG_W("gate: taken afterwards");
              (void)UcLogShim::taken("gate: taken");
              UC_LOG_W("gate: taken afterwards");
          }).status
            == 1,
          "taken: a line logged after it is a new one");
    check(inChild([] {
              UcLogShim::allow("gate: the argument");
              UC_LOG_W("gate: {}", "gate: the argument");
          }).status
            == 1,
          "a prefix is matched against the format string, not the arguments");
    check(inChild([] {
              UC_LOG_W("gate: one");
              if(UcLogShim::unexpected() != 1) { std::exit(9); }
              (void)UcLogShim::taken("gate: one");
              if(UcLogShim::unexpected() != 0) { std::exit(9); }
          }).status
            == 0,
          "unexpected(): the lines no test expected so far");
}

}   // namespace

int main() {
    std::printf("the verdict on warnings\n");
    unexpectedWarningsFail();
    expectedWarningsPass();
    std::printf("%s\n", failures == 0 ? "all passed" : "FAILED");
    return failures == 0 ? 0 : 1;
}

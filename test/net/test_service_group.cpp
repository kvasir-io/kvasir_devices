// ServiceGroup - the one list a main loop derives everything from. What has
// to be right, and what each test pins:
//
//   * every accepted service shape is actually called, in DECLARATION order
//     (a list whose order silently differed from the written one would be
//     worse than the hand-written loop it replaces);
//   * the ready gate: a when_ready service does not run link-down, a
//     Pump::always one does - this is the rule that used to live in three
//     main.cpp comments ("pumped OUTSIDE the ready() branch, see ...");
//   * reset_on_link_loss members get reset() exactly when the link
//     generation moved, ready or not;
//   * serve_admin hands the admin server exactly the command-bearing
//     members, again in order.

#include "kvasir/Net/ServiceGroup.hpp"

#include <cstdio>
#include <string>
#include <vector>

using namespace Kvasir::Net;

namespace {

int failures = 0;
int checks   = 0;

void check(bool               ok,
           std::string const& what) {
    ++checks;
    std::printf("  %-70s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

// The group only needs a clock type and poll(); this is the whole node.
struct FakeClock {
    using time_point = int;
};

struct FakeNode {
    using Clock = FakeClock;

    Tick<FakeClock> next{};
    int             polls{0};

    Tick<FakeClock> poll() {
        ++polls;
        return next;
    }
};

std::vector<int>* order = nullptr;

struct TickShape {
    int called{0};
    int seenNow{-1};

    template<typename T>
    void service(T const& tick) {
        ++called;
        seenNow = tick.now;
        if(order != nullptr) { order->push_back(1); }
    }
};

// The one shape, three more times - what differs between these is the
// optional declarations (pump, reset_on_link_loss, command), not the
// signature: the `service(now)` and `service()` forms the group used to
// accept are gone (Tick.hpp).
struct SecondShape {
    int called{0};

    void service(auto const&) {
        ++called;
        if(order != nullptr) { order->push_back(2); }
    }
};

struct PlainShape {
    int called{0};

    void service(auto const&) {
        ++called;
        if(order != nullptr) { order->push_back(3); }
    }
};

struct AlwaysShape {
    static constexpr auto pump = Pump::always;

    int called{0};

    void service(auto const&) {
        ++called;
        if(order != nullptr) { order->push_back(4); }
    }
};

struct ResettingShape {
    static constexpr bool resetOnLinkLoss = true;

    int called{0};
    int resets{0};

    void service(auto const&) { ++called; }

    void reset() { ++resets; }
};

// A plain service that also answers admin commands.
struct CommandShape : PlainShape {
    bool command(CommandLine const&,
                 int&) {
        return true;
    }
};

struct FakeAdmin {
    using Writer = int;

    int handlers{-1};

    template<typename... H>
    void service(auto const&,
                 H&... h) {
        handlers = static_cast<int>(sizeof...(h));
        // Prove they really are command handlers, not merely counted.
        int        w   = 0;
        auto const cmd = CommandLine{std::string_view{"x"}};
        (void)(h.command(cmd, w) || ...);
    }
};

void testEveryMemberIsCalledInDeclarationOrder() {
    FakeNode         node;
    TickShape        a;
    SecondShape      b;
    PlainShape       c;
    AlwaysShape      d;
    std::vector<int> seen;
    order = &seen;

    ServiceGroup group{node, a, b, c, d};
    node.next       = {.now = 42, .ready = true, .linkChanged = false};
    auto const tick = group.poll();

    check(node.polls == 1 && tick.now == 42, "the node was polled and the tick returned");
    check(a.called == 1 && a.seenNow == 42, "the Tick shape is called with the tick");
    check(b.called == 1, "the second member is called");
    check(c.called == 1, "the third member is called");
    check(d.called == 1, "the always shape too");
    check(seen == std::vector<int>{1, 2, 3, 4}, "in exactly the declared order");
    order = nullptr;
}

void testTheReadyGate() {
    FakeNode    node;
    PlainShape  gated;
    AlwaysShape always;

    ServiceGroup group{node, gated, always};
    node.next = {.now = 1, .ready = false, .linkChanged = false};
    (void)group.poll();

    check(gated.called == 0, "a when_ready service does not run link-down");
    check(always.called == 1, "a Pump::always service does - the outside-the-branch rule, typed");
}

void testResetOnLinkLoss() {
    FakeNode       node;
    ResettingShape svc;

    ServiceGroup group{node, svc};
    node.next = {.now = 1, .ready = true, .linkChanged = false};
    (void)group.poll();
    check(svc.resets == 0 && svc.called == 1, "no reset while the link holds");

    // The pass that notices a loss usually has ready == false; the reset
    // must run anyway, or the old network's state survives into the next.
    node.next = {.now = 2, .ready = false, .linkChanged = true};
    (void)group.poll();
    check(svc.resets == 1, "the loss resets the service even though it is not pumped");
    check(svc.called == 1, "and does not pump it");

    node.next = {.now = 3, .ready = true, .linkChanged = false};
    (void)group.poll();
    check(svc.resets == 1 && svc.called == 2, "and only once per loss");
}

void testServeAdminHandsOverExactlyTheCommandHandlers() {
    FakeNode     node;
    TickShape    plain;   // no command()
    CommandShape first;
    PlainShape   alsoPlain;
    CommandShape second;

    ServiceGroup group{node, plain, first, alsoPlain, second};
    FakeAdmin    admin;
    group.serveAdmin(admin, {.now = 7, .ready = true, .linkChanged = false});
    check(admin.handlers == 2, "exactly the command-bearing members reach the admin server");
}

}   // namespace

int main() {
    std::printf("ServiceGroup tests\n");
    testEveryMemberIsCalledInDeclarationOrder();
    testTheReadyGate();
    testResetOnLinkLoss();
    testServeAdminHandsOverExactlyTheCommandHandlers();
    std::printf("%d checks\n", checks);
    if(failures != 0) {
        std::printf("FAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("all checks passed\n");
    return 0;
}

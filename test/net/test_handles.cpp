// The owning handles: UdpSocket and TcpStream.
//
// These are the whole application-facing surface of the stack, and they are
// the one place where a bug is silent in both directions. Release a slot twice
// and the socket table hands the same entry to two owners; fail to release and
// the device runs out of sockets after a few reconnects, which looks like a
// network fault and is not.
//
// Neither had a test. What makes them worth one is not that move semantics are
// hard - they are three `std::exchange` calls - but that the *consequences*
// are invisible: nothing crashes, nothing logs, and the symptom arrives hours
// later as "the fourth service did not come up".
//
// The observable is slot occupancy: the pools are small and fixed, so
// exhausting them and watching capacity come back is a direct measurement of
// whether release happened exactly once.
#include "HostEnvironment.hpp"

#include <cstdio>
#include <string>
#include <utility>
#include <vector>

namespace {

int failures = 0;
int checks   = 0;

void check(bool               ok,
           std::string const& what) {
    ++checks;
    if(!ok) {
        std::printf("    [FAIL] %s\n", what.c_str());
        ++failures;
    }
}

void checkEqual(long               got,
                long               want,
                std::string const& what) {
    ++checks;
    if(got != want) {
        std::printf("    [FAIL] %s (got %ld, want %ld)\n", what.c_str(), got, want);
        ++failures;
    }
}

using NetFuzz::FuzzTraits;
using NetFuzz::NullLink;

// How many UDP ports can be open at once, by counting until it refuses.
std::size_t openUntilRefused(NullLink& link) {
    std::vector<Kvasir::Net::UdpSocket<NullLink::Stack>> held;
    std::uint16_t                                        port = 20000;
    while(true) {
        auto handle = link.stack.openUdp(port++);
        if(!handle) { break; }
        held.push_back(std::move(handle));
        if(held.size() > 64) { break; }   // a refusal that never comes is a failure too
    }
    return held.size();
}

// ---------------------------------------------------------------------------

void testOpenAndRelease() {
    NetFuzz::FuzzClock::reset();
    NullLink link{};

    {
        auto const port = link.stack.openUdp(9000);
        check(static_cast<bool>(port), "a free port opens");
        auto const again = link.stack.openUdp(9000);
        check(!again, "and the same port cannot be bound twice");
        check(again.failure() == Kvasir::Net::BindFailure::portInUse,
              "and the empty handle says it is because the port is in use");
        check(port.failure() == Kvasir::Net::BindFailure::none,
              "a bound handle reports no failure");
        check(Kvasir::Net::UdpSocket<NullLink::Stack>{}.failure() == Kvasir::Net::BindFailure::none,
              "and so does one that never tried");
    }

    // The handle above went out of scope, so the port is free again. If
    // release did not happen, this fails; if it happened twice, the socket
    // table is already corrupt and this is the least of it.
    auto const reopened = link.stack.openUdp(9000);
    check(static_cast<bool>(reopened), "destroying the handle frees the port");
}

void testExhaustionAndRecovery() {
    NetFuzz::FuzzClock::reset();
    NullLink link{};

    auto const capacity = openUntilRefused(link);
    checkEqual(static_cast<long>(capacity),
               static_cast<long>(FuzzTraits::udpSockets),
               "exactly udpSockets ports can be open at once");
    {
        std::vector<Kvasir::Net::UdpSocket<NullLink::Stack>> held{};
        for(std::uint16_t p = 20000; p < 20000 + 64; ++p) {
            auto port = link.stack.openUdp(p);
            if(!port) {
                check(port.failure() == Kvasir::Net::BindFailure::noSocket,
                      "with every slot taken the empty handle says: out of sockets");
                break;
            }
            held.push_back(std::move(port));
        }
    }
    check(capacity <= 64, "and the stack does refuse eventually");

    // Everything went out of scope inside the helper. If a single release was
    // missed the second run comes up short, which is precisely the failure
    // that shows up in the field as a service that never binds.
    auto const again = openUntilRefused(link);
    checkEqual(static_cast<long>(again),
               static_cast<long>(capacity),
               "and all of them come back after the handles are destroyed");
}

void testMoveConstructionTransfersOwnership() {
    NetFuzz::FuzzClock::reset();
    NullLink link{};

    auto original = link.stack.openUdp(9100);
    check(static_cast<bool>(original), "opened");

    // The moved-from state is what this test is about: it is read through a
    // reference taken before the move.
    auto const& source = original;
    auto const  moved  = std::move(original);
    check(static_cast<bool>(moved), "a moved-to handle owns the port");
    check(!source, "and the moved-from handle owns nothing");

    // Both go out of scope here. A moved-from handle that still released would
    // release the same slot twice.
}

void testMoveAssignmentReleasesTheOldSlot() {
    NetFuzz::FuzzClock::reset();
    NullLink link{};

    auto first  = link.stack.openUdp(9200);
    auto second = link.stack.openUdp(9201);
    check(static_cast<bool>(first) && static_cast<bool>(second), "two ports open");

    auto const& source = second;   // read after the move: the moved-from state is under test
    first              = std::move(second);
    check(static_cast<bool>(first), "the assigned-to handle owns the moved port");
    check(!source, "and the source is empty");

    // 9200 was released by the assignment, so it must be bindable again while
    // `first` still holds 9201.
    auto const rebound = link.stack.openUdp(9200);
    check(static_cast<bool>(rebound), "assigning over a live handle releases the old port");
    auto const duplicate = link.stack.openUdp(9201);
    check(!duplicate, "and the port it moved in is still held");
}

void testSelfMoveAssignmentIsHarmless() {
    NetFuzz::FuzzClock::reset();
    NullLink link{};

    auto port = link.stack.openUdp(9300);
    check(static_cast<bool>(port), "opened");

    // `reset()` before the exchange would release the slot and then adopt the
    // pointer it just released. The guard in operator= is what stops that; a
    // self-move is the only way to reach it.
    auto& alias = port;
    port        = std::move(alias);
    check(static_cast<bool>(port), "a self-move leaves the handle intact");

    auto const duplicate = link.stack.openUdp(9300);
    check(!duplicate, "and still holding its port");
}

void testAnEmptyHandleIsInert() {
    NetFuzz::FuzzClock::reset();
    NullLink link{};

    Kvasir::Net::UdpSocket<NullLink::Stack> empty{};
    check(!empty, "a default-constructed handle is empty");
    check(!empty.receive().has_value(), "receiving from it yields nothing");
    check(empty.sendTo(Kvasir::Net::UdpEndpoint{}, std::string_view{"x"})
            == Kvasir::Net::SendResult::notOpen,
          "and a send through it says not_open, not merely false");

    // Destroying it must not touch the stack. Nothing observable happens; the
    // point is that the sanitizers see no null dereference.
    {
        Kvasir::Net::UdpSocket<NullLink::Stack> const scoped{};
        (void)scoped;
    }
    check(true, "and destroying it does nothing");
}

// ---------------------------------------------------------------------------
// TCP connections, same discipline over a scarcer resource
// ---------------------------------------------------------------------------

std::size_t connectUntilRefused(NullLink& link) {
    std::vector<Kvasir::Net::TcpStream<NullLink::Stack>> held;
    std::uint16_t                                        port = 30000;
    while(true) {
        auto stream
          = link.stack.connectTcp(Kvasir::Net::IpAddr{Kvasir::Net::Ipv4Address{"192.0.2.9"}},
                                  port++);
        if(!stream) { break; }
        held.push_back(std::move(stream));
        if(held.size() > 64) { break; }
    }
    return held.size();
}

// Release does not free a connection slot immediately, and that is correct:
// `Tcp::release` clears `used` and leaves the engine to drive the connection to
// Closed, because a half-open connection still has a handshake to abandon.
// `alloc` needs both. So the property is not "the slot is back at once" but
// "the slot comes back, without anybody holding a handle to make it happen".
//
// That distinction is the whole point of testing it. A slot that is `!used`
// but never reaches Closed is invisible - no counter, no log - and shows up as
// a device that stops accepting connections after N reconnects.
void runUntilSlotsReturn(NullLink&   link,
                         std::size_t wanted,
                         char const* what) {
    constexpr int secondsToWait = 180;
    for(int second = 0; second < secondsToWait; ++second) {
        std::size_t reusable = 0;
        for(auto const& connection : link.stack.tcp.conns) {
            if(!connection.used && connection.state == Kvasir::Net::TcpState::closed) {
                ++reusable;
            }
        }
        if(reusable >= wanted) {
            check(true, what);
            return;
        }
        link.tick(std::chrono::milliseconds{1000});
    }
    check(false,
          std::string{what} + " (still not free after " + std::to_string(secondsToWait) + "s)");
}

void testConnectionSlotsAreReturned() {
    NetFuzz::FuzzClock::reset();
    NullLink link{};

    auto const capacity = connectUntilRefused(link);
    checkEqual(static_cast<long>(capacity),
               static_cast<long>(FuzzTraits::tcpConnections),
               "exactly tcpConnections streams can exist at once");

    // The handles are gone, but the connections are still in SynSent with a
    // handshake nobody is waiting for. Nothing should have to be called for
    // them to be cleaned up except the stack's own periodic service.
    runUntilSlotsReturn(link,
                        FuzzTraits::tcpConnections,
                        "every slot is reclaimed by the engine after the handles go");

    auto const again = connectUntilRefused(link);
    checkEqual(static_cast<long>(again),
               static_cast<long>(capacity),
               "and the full capacity can be used again");
}

void testTcpStreamMoveDoesNotDoubleRelease() {
    NetFuzz::FuzzClock::reset();
    NullLink link{};

    {
        auto first
          = link.stack.connectTcp(Kvasir::Net::IpAddr{Kvasir::Net::Ipv4Address{"192.0.2.9"}},
                                  31000);
        check(static_cast<bool>(first), "a stream is established");
        auto const& source = first;   // read after the move: the moved-from state is under test
        auto const  moved  = std::move(first);
        check(static_cast<bool>(moved) && !source, "ownership moves cleanly");
    }

    runUntilSlotsReturn(link,
                        FuzzTraits::tcpConnections,
                        "the moved stream's slot is reclaimed exactly once");

    // If the moved-from handle had released as well, the same slot would have
    // been handed back twice and the pool would now believe it has more
    // capacity than it owns.
    auto const capacity = connectUntilRefused(link);
    checkEqual(static_cast<long>(capacity),
               static_cast<long>(FuzzTraits::tcpConnections),
               "and the pool has exactly its capacity, not more");
}

// Text helpers: a string_view round-trips through bytes unchanged, and the
// string_view overloads send the same bytes the span ones do.
void testTextHelpersRoundTrip() {
    using namespace Kvasir::Net;
    constexpr std::string_view greeting{"hello-from-device\n"};
    auto const                 bytes = bytesOf(greeting);
    check(bytes.size() == greeting.size(), "bytes_of keeps the length");
    check(asText(bytes) == greeting, "as_text gives the text back");
    check(asText(std::span<std::byte const>{}).empty(), "an empty span is empty text");
    // A string_view is not NUL-terminated: the conversion must not read past
    // its end even when the characters continue.
    constexpr std::string_view whole{"metrics dumped"};
    check(asText(bytesOf(whole.substr(0, 7))) == "metrics", "a substring stays a substring");
}

}   // namespace

int main() {
    testTextHelpersRoundTrip();
    std::printf("UdpSocket\n");
    testOpenAndRelease();
    testExhaustionAndRecovery();
    testMoveConstructionTransfersOwnership();
    testMoveAssignmentReleasesTheOldSlot();
    testSelfMoveAssignmentIsHarmless();
    testAnEmptyHandleIsInert();

    std::printf("TcpStream\n");
    testConnectionSlotsAreReturned();
    testTcpStreamMoveDoesNotDoubleRelease();

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

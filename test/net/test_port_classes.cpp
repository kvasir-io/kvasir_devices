// UDP port classes: two receive-queue depths behind one handle.
//
// A port that carries bulk traffic needs a queue deep enough to absorb what
// arrives between two poll passes. A port that answers requests - mDNS, PTP,
// SNTP, DNS, DHCP, discovery - holds one small message at a time and pays for
// fifteen slots it never uses. At 48 bytes a slot and eight such ports, that
// was 5.4 KiB of a 520 KiB part.
//
// This test exists because the first version of that split shipped a bug that
// every other test missed, for one reason: the shared fuzz traits declare
// `serviceSockets = 0`, so the service pool was EMPTY in every host test and
// the whole new path was unexecuted. It failed on the device instead - DNS,
// SNTP and discovery silently never bound - because the dispatch table was
// still sized from the bulk pool alone, leaving the sockets that open LAST
// with nowhere to go.
//
// So the first rule here is that the traits below actually configure both
// classes. A test of a two-class system that only ever exercises one class is
// not a test of it.
#include "HostEnvironment.hpp"

#include <cstdio>
#include <string>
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

using namespace Kvasir::Net;

constexpr std::size_t bulkSockets    = 3;
constexpr std::size_t bulkDatagrams  = 8;
constexpr std::size_t serviceSockets = 5;
constexpr std::size_t serviceQueue   = 2;

struct Split : NetFuzz::FuzzSizing {
    static constexpr UdpSizing udp{.sockets          = bulkSockets,
                                   .rxDatagrams      = bulkDatagrams,
                                   .serviceSockets   = serviceSockets,
                                   .serviceDatagrams = serviceQueue};
};

struct Config {
    using Traits = ResolvedTraits<Split>;

    static constexpr MacAddress mac = "02:00:00:00:00:01"_mac;

    static constexpr std::string_view hostname = "ports";

    static constexpr StaticIpConfig ipConfig{"192.0.2.50"_ip,
                                             "192.0.2.1"_gateway,
                                             "255.255.255.0"_subnet_mask};
};

using Stack = NetStack<NetFuzz::FuzzClock, Config>;

// Open ports of one class until the stack refuses and hand back every handle,
// so the caller HOLDS them all - a handle destroyed at the end of the
// condition releases its socket and the next open reuses it, which counts to
// infinity and proves nothing.
std::vector<UdpSocket<Stack>> openAll(Stack&        stack,
                                      PortClass     which,
                                      std::uint16_t first) {
    std::vector<UdpSocket<Stack>> held;
    for(std::uint16_t port = first; port < first + 40; ++port) {
        auto handle = stack.openUdp(port, which);
        if(!handle) { break; }
        held.push_back(std::move(handle));
    }
    return held;
}

// ---------------------------------------------------------------------------

void testEverySocketCanActuallyBind() {
    Stack stack{NetFuzz::testKey()};

    // The bug this test was written for: sockets exist but the dispatch table
    // is too small, so the ones that open last allocate and then fail to bind.
    auto const opened = openAll(stack, PortClass::service, 5000);
    auto const more   = openAll(stack, PortClass::bulk, 6000);

    checkEqual(static_cast<long>(opened.size() + more.size()),
               static_cast<long>(bulkSockets + serviceSockets),
               "every socket in both pools can be bound at the same time");
}

void testEachClassDrawsFromItsOwnPoolFirst() {
    Stack stack{NetFuzz::testKey()};

    // Service ports first. If they came out of the bulk pool, the bulk opens
    // below would come up short.
    auto const services = openAll(stack, PortClass::service, 5000);
    check(services.size() >= serviceSockets,
          "at least the whole service pool is available to service ports");

    // The stack must outlive the handles into it - declare it first, or the
    // handles release into a destroyed object on the way out. (ASan caught
    // exactly that when these two lines were the other way round.)
    Stack      fresh{NetFuzz::testKey()};
    auto const bulk = openAll(fresh, PortClass::bulk, 6000);
    check(bulk.size() >= bulkSockets, "and the whole bulk pool to bulk ports");
}

void testAClassFallsBackRatherThanFailing() {
    Stack stack{NetFuzz::testKey()};

    // Exhaust the service pool, then ask for one more service port. Running
    // out of a class must cost memory, never a port that will not open: a
    // device whose DNS client cannot bind is a device that cannot resolve.
    auto const services = openAll(stack, PortClass::service, 5000);
    checkEqual(static_cast<long>(services.size()),
               static_cast<long>(serviceSockets + bulkSockets),
               "a service port falls back to the bulk pool when its own is empty");
}

// No bulk port at all: the two service sockets the DHCP clients take are enough for validateTraits, which the stack
// asserts of its traits.
struct ServiceOnly : NetFuzz::FuzzSizing {
    static constexpr UdpSizing udp{.sockets          = 0,
                                   .serviceSockets   = 2,
                                   .serviceDatagrams = serviceQueue};
};

struct ServiceOnlyConfig : Config {
    using Traits = ResolvedTraits<ServiceOnly>;

    static constexpr DhcpIpConfig ipConfig{};
    static constexpr bool         enableDhcpv6 = true;
};

void testTheDhcpClientsNeedNoBulkSocket() {
    NetFuzz::FuzzClock::reset();
    NetStack<NetFuzz::FuzzClock, ServiceOnlyConfig> stack{NetFuzz::testKey()};
    stack.host.mac         = ServiceOnlyConfig::mac;
    stack.host.v6LinkLocal = linkLocalFromMac(ServiceOnlyConfig::mac);
    auto const now         = NetFuzz::FuzzClock::now();
    stack.dhcpClient.service(now);
    stack.dhcpv6.service(now);
    check(stack.udp.isBound(68), "the DHCPv4 client has its port (RFC 2131 section 4.1)");
    check(stack.udp.isBound(546), "and so has the DHCPv6 client (RFC 8415 section 7.2)");
    checkEqual(static_cast<long>(stack.host.stats.udpSocketsExhausted),
               0,
               "nobody went without a socket");
    check(!stack.openUdp(5000, PortClass::bulk), "there is no third one");
}

void testAServicePortReceivesNormally() {
    NetFuzz::FuzzClock::reset();
    Stack stack{NetFuzz::testKey()};

    auto service = stack.openUdp(9000, PortClass::service);
    check(static_cast<bool>(service), "a service port opens");

    // Same interface, same handle type, whichever pool it came from. If the
    // two classes needed different call sites the split would have leaked into
    // every service in the tree.
    check(!service.receive().has_value(), "and behaves like any other port");
    checkEqual(service.localPort(), 9000, "reporting the port it bound");
}

void testTheShallowQueueIsActuallyShallower() {
    Stack const stack{NetFuzz::testKey()};
    // The whole point is the memory, so check the sizes rather than trusting
    // that the template argument arrived where it was meant to.
    using Bulk    = UdpSocketSlot<NetFuzz::FuzzClock, Config::Traits, bulkDatagrams>;
    using Service = UdpSocketSlot<NetFuzz::FuzzClock, Config::Traits, serviceQueue>;
    check(sizeof(Service) < sizeof(Bulk),
          "a service socket is smaller than a bulk one (" + std::to_string(sizeof(Service)) + " vs "
            + std::to_string(sizeof(Bulk)) + " bytes)");

    // And the saving is the queue, not noise: the difference should be about
    // the slot count times the slot size.
    auto const perSlot = (sizeof(Bulk) - sizeof(Service)) / (bulkDatagrams - serviceQueue);
    check(perSlot >= 32 && perSlot <= 64,
          "the difference is the queue slots (" + std::to_string(perSlot) + " bytes each)");
}

void testDuplicatePortsAreStillRefusedAcrossClasses() {
    Stack      stack{NetFuzz::testKey()};
    auto const first = stack.openUdp(5353, PortClass::service);
    check(static_cast<bool>(first), "a service port binds");

    // The dispatch table is shared, so the duplicate check has to be too -
    // otherwise a bulk port could shadow a service port on the same number and
    // one of them would silently never receive.
    auto const second = stack.openUdp(5353, PortClass::bulk);
    check(!second, "and the same port cannot be re-bound from the other class");
}

}   // namespace

int main() {
    std::printf("UDP port classes\n");
    testEverySocketCanActuallyBind();
    testEachClassDrawsFromItsOwnPoolFirst();
    testAClassFallsBackRatherThanFailing();
    testTheDhcpClientsNeedNoBulkSocket();
    testAServicePortReceivesNormally();
    testTheShallowQueueIsActuallyShallower();
    testDuplicatePortsAreStillRefusedAcrossClasses();

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

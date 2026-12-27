#pragma once
// Node<Eth> - the application's one object: the link driver, the connection
// pool every TCP service draws from, and the host services almost every device
// wants, with the boot sequence done once and in the right order.
//
//   [[clang::no_destroy]] static Node<Eth> node{{.hostname = "board"}, HW::harvestEntropy()};
//
//   TcpEchoService echo{node.tcp(8080)};
//   UdpEchoService udpEcho{node.udp(9000)};
//
//   while(true) {
//       auto const tick = node.poll();
//       if(tick.ready) { echo.service(); udpEcho.service(); }
//   }
//
// What this replaces is sixty lines every application repeated from the
// previous one, and got subtly wrong at least once each: the driver as a
// `static` so it is never destroyed (main never returns, and a destructor
// registration for a 60 KiB object is pure cost), the pool sized to the
// stack's connection count, the stack's key from the platform's entropy,
// the footprint logged so a configuration that quietly grows is visible on
// every boot, the host services pumped only once the link is ready, and the
// clock read once per pass rather than once per service.
//
// It is a convenience, not a layer: everything it holds is reachable (eth(),
// host(), connections()) and nothing below it changes. An application that
// wants a different shape keeps using the pieces directly.

#include "kvasir/Net/Config.hpp"
#include "kvasir/Net/HostServices.hpp"
#include "kvasir/Net/Log.hpp"
#include "kvasir/Net/NetStack.hpp"
#include "kvasir/Net/NetTraits.hpp"
#include "kvasir/Net/TcpClient.hpp"
#include "kvasir/Net/TcpConnectionPool.hpp"
#include "kvasir/Net/Tick.hpp"
#include "kvasir/Net/UdpClient.hpp"
#include "kvasir/Net/UdpPort.hpp"

#include <cstddef>
#include <cstdint>
#include <string_view>

namespace Kvasir::Net {

// The name of a port class, for the one log line below that mentions one.
[[nodiscard]] constexpr std::string_view describe(PortClass which) {
    return which == PortClass::service ? std::string_view{"service"} : std::string_view{"bulk"};
}

// A service whose header argues for a port class can assert it was wired
// with that class, instead of trusting every call site to have read the
// argument. The class is chosen where the port is made (Node::tcp/udp) and
// the reasoning lives in the service; this is the line that catches the two
// drifting apart - a portal on a `bulk` port reserves arena blocks a
// transfer could be using, and nothing else would ever say so.
//
// A runtime check, deliberately: the services are class templates over their
// Port type, so their declared class cannot be consulted before the port
// exists to instantiate them with. Once per construction, one line, on the
// boot log a device under test is already watched by.
// (No validity guard on purpose: a UdpPort is falsy until its lazy
// first bind, and the class is known from construction either way.)
template<typename P>
void checkPortClass(P const&                          port,
                    PortClass                         expected,
                    [[maybe_unused]] std::string_view who) {
    if(port.portClass() != expected) {
        NET_LOG_E(
          "{}: wired to a {} port {} but declares {} - the call site and the "
          "service disagree",
          who,
          describe(port.portClass()),
          port.number(),
          describe(expected));
    }
}

template<typename Eth, std::size_t Connections = Eth::tcpPoolSize>
class Node {
public:
    using Clock      = typename Eth::Clock;
    using Traits     = typename Eth::Traits;
    using time_point = typename Clock::time_point;
    using Services   = HostServices<Eth>;
    using Pool       = TcpConnectionPool<Eth, Connections>;
    using TcpPort    = typename Pool::Port;
    using UdpPort    = Kvasir::Net::UdpPort<Eth>;
    using Client     = TcpClient<Eth>;
    using Config     = typename Services::Config;

    // A pool with more slots than the stack has connections can never fill
    // them; one with fewer leaves connections in the accept queue that the
    // traits paid for. Both are configuration mistakes with a name now.
    static_assert(Connections <= Eth::tcpPoolSize,
                  "Node: more pool slots than Traits::tcp.connections - they can never be used");
    static_assert(Connections > 0,
                  "Node: a connection pool needs at least one slot");

    // `key`: the stack's 128-bit secret (NetStack's constructor), from the
    // platform's entropy - only the application has the hardware for it.
    // Build the node as a static inside main (NetStack's constructor says
    // why not at namespace scope).
    Node(Config    config,
         SecretKey key)
      : eth_{key}
      , host_{eth_,
              config} {
        // Computed from the traits, so the number is the configuration's, not
        // the linker's: visible on every boot, long before anything stops
        // fitting.
        [[maybe_unused]] constexpr auto buffers = footprint<Traits>();
        NET_LOG_D("net buffers: {} KiB total (tcp {} KiB, pool {} KiB, ooo {} KiB)",
                  buffers.total / 1024,
                  buffers.tcpRings / 1024,
                  buffers.packetPool / 1024,
                  buffers.outOfOrder / 1024);
    }

    Node(Node const&)            = delete;
    Node& operator=(Node const&) = delete;

    // One pass: pump the driver and the stack, read the clock once, run the
    // host services if the link is up. Everything else the application pumps
    // itself, from the tick - a Health check from tick.live (Tick.hpp).
    // Always inlined, as ServiceGroup::poll() and HostServices::service() are:
    // the pass runs where the application's loop runs (HostServices.hpp).
    [[nodiscard]] [[NET_ALWAYS_INLINE]] Tick<Clock> poll() {
        eth_.poll();
        Tick<Clock> tick{.now         = Clock::now(),
                         .ready       = eth_.ready(),
                         .linkChanged = false,
                         .live        = !eth_.stack.linkSilenced()};
        tick.linkChanged = epoch_.changed(eth_);
        if(tick.ready) { host_.service(tick); }
        return tick;
    }

    // A TCP port of this node's pool, listening. The service stores the
    // returned Port by value and draws its connections through it. Listener
    // registration reports through the same hook as a UDP bind: a full
    // listener table used to be visible only as an unexplained connection
    // refused (see the listener-count note in WifiNetTraits).
    [[nodiscard]] TcpPort tcp(std::uint16_t port,
                              PortClass     which = PortClass::bulk) {
        return pool_.open(eth_, port, which, &Node::reportBind);
    }

    // A UDP port that binds itself on first use and re-binds after a loss,
    // and says so - once per outage and once per recovery - in the log.
    [[nodiscard]] UdpPort udp(std::uint16_t port,
                              PortClass     which = PortClass::bulk) {
        return UdpPort{eth_, port, which, &Node::reportBind};
    }

    // An outbound connection, by name or address, using this node's resolver.
    [[nodiscard]] Client tcpClient(typename Client::Config config = {}) {
        return Client{eth_, host_.dns(), config};
    }

    // Datagrams out, by name or address, using this node's resolver - the
    // UDP sibling of tcpClient(). See UdpClient.hpp for what `ready` does
    // and does not promise on a connectionless protocol.
    [[nodiscard]] UdpClient<Eth> udpClient() { return UdpClient<Eth>{eth_, host_.dns()}; }

    [[nodiscard]] Eth& eth() { return eth_; }

    [[nodiscard]] Eth const& eth() const { return eth_; }

    [[nodiscard]] Services& host() { return host_; }

    [[nodiscard]] Services const& host() const { return host_; }

    [[nodiscard]] Pool& connections() { return pool_; }

    [[nodiscard]] Pool const& connections() const { return pool_; }

    [[nodiscard]] bool ready() const { return eth_.ready(); }

private:
    // An unbound port is completely silent and looks from the outside exactly
    // like a firewall, so both the loss and the recovery are worth a line.
    // The reason, not a guess: "port in use" is a service that did not give
    // it back, "out of sockets"/"out of listener slots" is the table; they
    // need different fixes.
    static void reportBind(BindEvent const& event) {
        // [[maybe_unused]]: in `release` UC_LOG is compiled out and takes its
        // arguments with it - the same trap ConnectionLog is a struct for.
        [[maybe_unused]] auto const what = event.proto == BindEvent::Proto::tcp
                                           ? std::string_view{"TCP listener"}
                                           : std::string_view{"UDP port"};
        if(event.kind == BindEvent::Kind::recovered) {
            NET_LOG_D("net: {} {} recovered", what, event.port);
        } else {
            NET_LOG_E("net: {} {} could not be opened: {}",
                      what,
                      event.port,
                      describe(event.failure));
        }
    }

    Eth            eth_;
    Pool           pool_{};
    Services       host_;
    LinkEpoch<Eth> epoch_{};
};

}   // namespace Kvasir::Net

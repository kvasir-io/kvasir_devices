#pragma once
// LinkDriver: what the application side of the stack asks of a link driver.
//
// A driver owns the NetStack and the wire under it; Node, the connection pool, the ports and the clients are
// written against the members below and nothing else. Five drivers have them - W5500Raw, Tc6Raw, Ch390Raw,
// Cyw43Raw and the link over a file descriptor (drivers/Linux/FdLink.hpp) - which is what lets application code
// choose a driver by the header it includes.
//
// The contract was only ever checked where a component happened to be instantiated: a driver without `openUdp`
// failed deep inside the DHCP client. Stated as a concept it fails where the driver is named:
//
//     static_assert(Kvasir::Net::LinkDriver<Eth>);
//
// The concept is the application-facing half. What a driver does underneath - how frames reach
// NetStack::onFrame, how the packet sink is bound, when the stack is serviced, the silent-link restart - is
// behaviour, not shape, and is described in the driver documentation.
//
// LinkDriverBase below is that half written once: every driver derives from it. Five copies of it were kept in
// step by hand, and one did not stay - connectTcp's timeout was dropped on its way through a driver's wrapper and
// the stack's connect bound could not be reached from any application. What each driver must do the same way is
// checked by one contract run against all five (test/net/LinkContract.hpp).

#include "kvasir/Net/Handles.hpp"
#include "kvasir/Net/Host.hpp"
#include "kvasir/Net/IpAddr.hpp"
#include "kvasir/Net/Isn.hpp"
#include "kvasir/Net/NetTraits.hpp"

#include <chrono>
#include <concepts>
#include <cstddef>
#include <cstdint>

namespace Kvasir::Net {

template<typename Eth>
concept LinkDriver = requires {
    // The configuration the driver was instantiated with and what follows from it.
    typename Eth::Config;
    typename Eth::Stack;
    typename Eth::UdpSocket;
    typename Eth::TcpStream;
    requires ClockLike<typename Eth::Clock>;
    requires NetTraitsLike<typename Eth::Traits>;
    // How many connections the stack was sized for: the connection pool takes its default from it.
    { Eth::tcpPoolSize } -> std::convertible_to<std::size_t>;
} && std::constructible_from<Eth, SecretKey>   // the key of the stack it owns (Isn.hpp)
  && !std::copy_constructible<Eth> && !std::move_constructible<Eth>   // components hold references to it
  && requires(Eth&                      eth,
              Eth const&                constEth,
              std::uint16_t             port,
              PortClass                 which,
              IpAddr                    address,
              std::chrono::milliseconds timeout) {
    // The stack itself and its host context, for the components that work on them directly.
    { eth.stack } -> std::same_as<typename Eth::Stack&>;
    { eth.host } -> std::same_as<HostContext<typename Eth::Traits>&>;
    // One pass: never blocks.
    eth.poll();
    // The link is up and the stack may be used.
    { constEth.ready() } -> std::convertible_to<bool>;
    // The application API, the same on every driver.
    { eth.openUdp(port, which) } -> std::same_as<typename Eth::UdpSocket>;
    { eth.tcpListen(port, which) } -> std::convertible_to<bool>;
    { eth.accept(port) } -> std::same_as<typename Eth::TcpStream>;
    { eth.connectTcp(address, port, which, timeout) } -> std::same_as<typename Eth::TcpStream>;
    { eth.joinMulticast(address) } -> std::convertible_to<bool>;
    { eth.leaveMulticast(address) } -> std::convertible_to<bool>;
};

// The application API of a link driver, the same on every one: `Driver` derives from LinkDriverBase<Driver, Stack>
// and has the members the calls go through - `stack`, `host` and `ready()`. Before ready() every call that would
// bind or connect is refused, and says so where the handle can: the socket's failure() is BindFailure::notReady.
template<typename Driver, typename Stack>
struct LinkDriverBase {
    using UdpSocket                          = Kvasir::Net::UdpSocket<Stack>;
    using TcpStream                          = Kvasir::Net::TcpStream<Stack>;
    static constexpr std::size_t tcpPoolSize = Stack::tcpPoolSize;

    // `which` names what the port is for; the stack sizes its receive queue from that (PortClass, NetTraits.hpp).
    UdpSocket openUdp(std::uint16_t port,
                      PortClass     which = PortClass::bulk) {
        if(!self().ready()) { return UdpSocket{BindFailure::notReady}; }
        return self().stack.openUdp(port, which);
    }

    // Join a multicast group so the IP layer accepts datagrams addressed to it; for IPv6 the stack also sends an
    // MLD report so a snooping switch forwards the group. No driver filters multicast in its chip.
    bool joinMulticast(IpAddr group) { return self().stack.joinMulticast(group); }

    // Undo a join; the last one leaves the group (IGMPv2 Leave Group, MLDv1 Done). NetStack::leaveMulticast.
    bool leaveMulticast(IpAddr group) { return self().stack.leaveMulticast(group); }

    // Either family; an empty stream while the family has no address yet. `connectTimeout` bounds the handshake;
    // zero leaves it to the retransmission budget.
    TcpStream connectTcp(IpAddr                    address,
                         std::uint16_t             port,
                         PortClass                 which          = PortClass::bulk,
                         std::chrono::milliseconds connectTimeout = std::chrono::milliseconds{0}) {
        Driver& driver = self();
        if(!driver.ready()) { return {}; }
        if(address.isV4() && !driver.host.hasIp()) { return {}; }
        if(address.isV6() && !driver.host.hasV6()) { return {}; }
        return driver.stack.connectTcp(address, port, which, connectTimeout);
    }

    // `which` says what connections accepted here are for; a service listener's connections take no place among those
    // that reserve from the shared arena.
    bool tcpListen(std::uint16_t port,
                   PortClass     which = PortClass::bulk) {
        if(!self().ready()) { return false; }
        return self().stack.tcpListen(port, which);
    }

    TcpStream accept(std::uint16_t port) { return self().stack.accept(port); }

    // The host context and the protocol layers hold pointers back into the driver: it stays where it was made.
    LinkDriverBase(LinkDriverBase const&)            = delete;
    LinkDriverBase& operator=(LinkDriverBase const&) = delete;
    LinkDriverBase(LinkDriverBase&&)                 = delete;
    LinkDriverBase& operator=(LinkDriverBase&&)      = delete;

protected:
    LinkDriverBase()  = default;
    ~LinkDriverBase() = default;

private:
    Driver& self() { return static_cast<Driver&>(*this); }
};

}   // namespace Kvasir::Net

// The admin port is off by default (NetTraits.hpp, Traits::adminServer): a LineCommandServer over a stack whose traits
// leave it off must not compile. ctest net_admin_off builds this with ADMIN_FAIL_OFF (kvasir_devices_compile_fail) and
// passes only on the server's own assert text; without the define the file compiles, which is the control.

#include "HostEnvironment.hpp"
#include "kvasir/Net/LineCommandServer.hpp"
#include "kvasir/Net/TcpConnectionPool.hpp"

#include <cstdint>

namespace {

// The host suite's stack with the library's default traits: the admin port as every firmware gets it.
struct DefaultConfig : NetFuzz::FuzzConfig {
    using Traits = Kvasir::Net::DefaultNetTraits;
};

using Stack = Kvasir::Net::NetStack<NetFuzz::FuzzClock, DefaultConfig>;

struct Eth {
    using Clock     = NetFuzz::FuzzClock;
    using TcpStream = Kvasir::Net::TcpStream<Stack>;

    bool tcpListen(std::uint16_t,
                   Kvasir::Net::PortClass) {
        return false;
    }

    TcpStream accept(std::uint16_t) { return TcpStream{}; }
};

using Pool = Kvasir::Net::TcpConnectionPool<Eth, 1>;

}   // namespace

#ifdef ADMIN_FAIL_OFF
void instantiate();

void instantiate() {
    Kvasir::Net::LineCommandServer<Pool::Port> server{Pool::Port{}};
    (void)server.busy();
}
#endif

// What a Config may not say (NetStack.hpp, "What a Config has to provide"), each refused with a message of its own:
// a `mac` or `hostname` that is a function of the wrong type, and a `mac` that is a function on a driver that takes the
// value only. ctest net_config_<case> builds this with CONFIG_FAIL_<CASE> (kvasir_devices_compile_fail) and passes only
// on that check's own text; without a define the file compiles, which is the control. What a function gives on the
// driver that takes one: test_device_identity.cpp.

#include "HostEnvironment.hpp"
#include "kvasir/Devices/Quantities.hpp"
#include "kvasir/Net/NetStack.hpp"

// The radio's harness on its own: the pins of the other harnesses are any type, which its driver's concepts refuse.
#ifdef CONFIG_FAIL_MAC_FUNCTION_CYW43
    #include "Cyw43Harness.hpp"
    #include "kvasir/Net/drivers/Cyw43/Cyw43Raw.hpp"
#else
    #include "Ch390Harness.hpp"
    #include "Tc6Harness.hpp"
    #include "W5500Harness.hpp"
    #include "kvasir/Net/drivers/Ch390/Ch390Raw.hpp"
    #include "kvasir/Net/drivers/Linux/FdLink.hpp"
    #include "kvasir/Net/drivers/Tc6/Lan8650.hpp"
    #include "kvasir/Net/drivers/Tc6/Tc6Raw.hpp"
    #include "kvasir/Net/drivers/W5500_raw.hpp"
#endif

#include <string>
#include <string_view>

namespace {

using namespace Kvasir::Net;

struct Common {
    // The LAN8650's receive buffer takes a window of two full frames (Tc6Raw), so this one does for every driver.
    struct Sizing : BaseNetTraits {
        static constexpr TcpSizing tcp{.connections = 2, .listeners = 1, .rxBytes = 2048};
    };

    using Traits = ResolvedTraits<Sizing>;

    static constexpr auto spiCeiling
      = Kvasir::Units::hertz(12'500'000);   // the fake masters take any clock

    static constexpr DhcpIpConfig ipConfig{};
};

struct Constants : Common {
    static constexpr MacAddress       mac      = "00:00:5e:00:53:01"_mac;
    static constexpr std::string_view hostname = "constant";
};

struct MacFunction : Common {
    static MacAddress mac() { return MacAddress{"00:00:5e:00:53:02"}; }

    static constexpr std::string_view hostname = "by-function";
};

struct MacFunctionOfAnInt : Common {
    static int mac() { return 2; }

    static constexpr std::string_view hostname = "an-int";
};

// A name that is gone with the statement that asked for it.
struct HostnameFunctionOfAString : Common {
    static constexpr MacAddress mac = "00:00:5e:00:53:03"_mac;

    static std::string hostname() { return "a-string"; }
};

// The controls: a driver with constants, and the function on the driver that takes one.
#ifdef CONFIG_FAIL_MAC_FUNCTION_CYW43
template<typename Config>
using OnCyw43 = Cyw43Raw<Cyw43Test::Clock,
                         Cyw43Test::Spi,
                         Cyw43Test::ChipSelect,
                         Cyw43Test::Power,
                         Cyw43Test::HostWake,
                         Config>;

static_assert(sizeof(OnCyw43<Constants>) != 0);
static_assert(sizeof(OnCyw43<MacFunction>) != 0);
#else
template<typename Config>
using OnW5500
  = W5500Raw<W5500Test::Clock, W5500Test::Spi, W5500Test::ChipSelect, W5500Test::Reset, Config>;

template<typename Config>
using OnCh390
  = Kvasir::Ch390::Ch390Raw<Ch390Test::Clock, Ch390Test::Spi, Ch390Test::ChipSelect, Config>;

template<typename Config>
using OnTc6 = Kvasir::Tc6::Tc6Raw<Tc6Test::Clock,
                                  Tc6Test::Spi,
                                  Tc6Test::ChipSelect,
                                  Tc6Test::Reset,
                                  Config,
                                  Kvasir::Tc6::Lan8650Device<Config>>;

template<typename Config>
using OnDescriptor = Kvasir::Linux::FdLink<NetFuzz::FuzzClock, Config>;

static_assert(sizeof(OnW5500<Constants>) != 0);
static_assert(sizeof(OnCh390<Constants>) != 0);
static_assert(sizeof(OnTc6<Constants>) != 0);
static_assert(sizeof(OnDescriptor<Constants>) != 0);
static_assert(sizeof(OnW5500<MacFunction>) != 0);

    #ifdef CONFIG_FAIL_MAC_FUNCTION_CH390
static_assert(sizeof(OnCh390<MacFunction>) != 0);
    #endif
    #ifdef CONFIG_FAIL_MAC_FUNCTION_TC6
static_assert(sizeof(OnTc6<MacFunction>) != 0);
    #endif
    #ifdef CONFIG_FAIL_MAC_FUNCTION_FD
static_assert(sizeof(OnDescriptor<MacFunction>) != 0);
    #endif
    #ifdef CONFIG_FAIL_MAC_RETURNS_INT
static_assert(sizeof(OnW5500<MacFunctionOfAnInt>) != 0);
    #endif
    #ifdef CONFIG_FAIL_HOSTNAME_RETURNS_STRING
static_assert(sizeof(OnW5500<HostnameFunctionOfAString>) != 0);
    #endif
#endif

}   // namespace

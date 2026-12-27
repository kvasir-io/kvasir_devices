// What validateTraits refuses (NetTraits.hpp): each case a configuration that would compile and then fail silently.
// ctest net_traits_<case> builds this with TRAITS_FAIL_<CASE> (kvasir_devices_compile_fail) and passes only on that
// check's own text; without a define the file compiles, which is the control.

#include "Ch390Harness.hpp"
#include "HostEnvironment.hpp"
#include "Tc6Harness.hpp"
#include "W5500Harness.hpp"
#include "kvasir/Net/NetStack.hpp"
#include "kvasir/Net/NetTraits.hpp"
#include "kvasir/Net/drivers/Ch390/Ch390Raw.hpp"
#include "kvasir/Net/drivers/Tc6/Lan8650.hpp"
#include "kvasir/Net/drivers/W5500_raw.hpp"

#include <chrono>
#include <cstdint>
#include <string_view>

namespace {

using namespace Kvasir::Net;

// The retransmission count is eight bits: past 255 it never is, so a dead peer would be retried for ever.
struct NeverGivesUp : NetFuzz::FuzzSizing {
    static constexpr std::uint8_t tcpMaxRetries = 255;
};

// Room offered again counted for 30 ms at most and 40 ms (tcpDelayedAck) at least (Tcp::offeredAgain): std::clamp with
// its bounds the wrong way round is undefined.
struct ForgetsBeforeItAcks : NetFuzz::FuzzSizing {
    static constexpr std::chrono::milliseconds tcpReceivingFor{30};
};

// One UDP socket, whichever pool it is in: the DHCPv4 and the DHCPv6 client need one each.
struct OneUdpSocket : NetFuzz::FuzzSizing {
    static constexpr Kvasir::Net::UdpSizing udp{.sockets = 0, .serviceSockets = 1};
};

// A receive window of eleven full segments for one connection, before a link chip's ring of ten (W5500) or eight
// (CH390) full frames: the chip would drop the eleventh unseen. Each driver asserts it of its traits.
struct TooWide : Kvasir::Net::BaseNetTraits {
    static constexpr Kvasir::Net::TcpSizing tcp{.connections = 2,
                                                .listeners   = 1,
                                                .rxBytes     = 11 * 1448};
};

struct TooWideConfig {
    using Traits = Kvasir::Net::ResolvedTraits<TooWide>;

    static constexpr Kvasir::Net::MacAddress mac = "de:ad:be:ef:00:07"_mac;

    static constexpr std::string_view hostname = "too-wide";

    static constexpr auto spiCeiling = Kvasir::Units::hertz(12'500'000);

    static constexpr Kvasir::Net::StaticIpConfig ipConfig{"192.0.2.67"_ip,
                                                          "192.0.2.1"_gateway,
                                                          "255.255.255.0"_subnet_mask};
};

// A window of three of the smallest full segments (tcpWindowFrames: IPv6 with the timestamp option, 1428 octets): one
// past the two the LAN8650's receive buffer holds (Lan8650Registers.hpp, read on the part). A window of exactly two
// compiles: test_link_contract_tc6.cpp.
constexpr std::size_t smallestSegment = 1500 - 40 - 20 - 12;

struct OnePastTheLan8650 : Kvasir::Net::BaseNetTraits {
    static constexpr Kvasir::Net::TcpSizing tcp{.connections = 2,
                                                .listeners   = 1,
                                                .rxBytes     = 3 * smallestSegment};
};

struct OnePastTheLan8650Config : TooWideConfig {
    using Traits = Kvasir::Net::ResolvedTraits<OnePastTheLan8650>;
};

static_assert(Kvasir::Net::tcpWindowFrames<OnePastTheLan8650Config::Traits>() == 3);

// A traits struct's own ceiling, one byte below what its buffers take (withinRamBudget): judged where a stack picks
// the traits up, resolved or not.
struct OverItsBudget : NetFuzz::FuzzSizing {
    static constexpr std::size_t ramBudget
      = footprint<ResolvedTraits<NetFuzz::FuzzSizing>>().total - 1;
};

struct OverItsBudgetConfig : TooWideConfig {
    using Traits = OverItsBudget;
};

// A link's receive ring of two frames, and not said how long the line takes to fill it (Tcp::noteLook).
struct RingWithoutItsTime : NetFuzz::FuzzSizing {
    static constexpr Kvasir::Net::TcpSizing tcp{.linkRxBytes = 2 * 1448};
};

struct RingWithoutItsTimeConfig : TooWideConfig {
    using Traits = RingWithoutItsTime;
};

// The switch for the DHCP servers beside the traits instead of in them, where nothing reads it.
struct SwitchInTheConfig : NetFuzz::FuzzConfig {
    static constexpr bool dhcpServerControl = true;
};

}   // namespace

#ifdef TRAITS_FAIL_WINDOW_TC6
static_assert(sizeof(Kvasir::Tc6::Tc6Raw<Tc6Test::Clock,
                                         Tc6Test::Spi,
                                         Tc6Test::ChipSelect,
                                         Tc6Test::Reset,
                                         OnePastTheLan8650Config,
                                         Kvasir::Tc6::Lan8650Device<OnePastTheLan8650Config>>)
              != 0);
#endif
#ifdef TRAITS_FAIL_WINDOW_W5500
static_assert(sizeof(W5500Raw<W5500Test::Clock,
                              W5500Test::Spi,
                              W5500Test::ChipSelect,
                              W5500Test::Reset,
                              TooWideConfig>)
              != 0);
#endif
#ifdef TRAITS_FAIL_WINDOW_CH390
static_assert(sizeof(Kvasir::Ch390::Ch390Raw<Ch390Test::Clock,
                                             Ch390Test::Spi,
                                             Ch390Test::ChipSelect,
                                             TooWideConfig>)
              != 0);
#endif

#ifdef TRAITS_FAIL_RAM_BUDGET
static_assert(sizeof(NetStack<NetFuzz::FuzzClock,
                              OverItsBudgetConfig>)
              != 0);
#endif
#ifdef TRAITS_FAIL_LINK_RX_FILLS
static_assert(sizeof(NetStack<NetFuzz::FuzzClock,
                              RingWithoutItsTimeConfig>)
              != 0);
#endif
#ifdef TRAITS_FAIL_DHCP_CONTROL_IN_CONFIG
static_assert(sizeof(NetStack<NetFuzz::FuzzClock,
                              SwitchInTheConfig>)
              != 0);
#endif

#ifdef TRAITS_FAIL_MAX_RETRIES
static_assert(Kvasir::Net::validateTraits<Kvasir::Net::ResolvedTraits<NeverGivesUp>>());
#endif
#ifdef TRAITS_FAIL_RECEIVING_FOR
static_assert(Kvasir::Net::validateTraits<Kvasir::Net::ResolvedTraits<ForgetsBeforeItAcks>>());
#endif
#ifdef TRAITS_FAIL_UDP_SOCKETS
static_assert(Kvasir::Net::validateTraits<Kvasir::Net::ResolvedTraits<OneUdpSocket>>());
#endif

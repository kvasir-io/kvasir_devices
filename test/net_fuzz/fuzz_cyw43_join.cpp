// The CYW43 driver's join, against the chip model (Cyw43Harness.hpp), with the chip's events in any order.
//
// WHY THIS TARGET EXISTS
//
// A join is a set of events the chip reports in its own order - authentication, link, keys, the SET_SSID result -
// mixed with the end of the previous association, an integrity error, an authentication that timed out and is tried
// again by the chip. Four driver bugs lived in such orderings, and none lost the join: they made it late. An auth
// timeout served the bad-passphrase back-off and a rejoin that threw away the chip's own retry; an integrity error
// asked for a rejoin that fought the chip's roam; a loss reported after the join had begun ended the new association
// in the pass that completed it. Their unit tests pin one ordering each (test_cyw43_events, test_cyw43_association);
// here the fuzzer picks the orderings.
//
// WHAT THE INPUT MEANS
//
// The driver powers up the model, downloads the firmware, configures the chip and sends SET_SSID; the chip reports
// nothing by itself. Then each input byte (at most 32) is one event the chip reports: its low four bits pick it from
// the table below, its high four bits the time before it, in steps of 10 ms. The firmware's event numbers and
// statuses are the vendor's (the driver's Cyw43Ll.hpp Event, from the Infineon wifi-host-driver).
//
// THE ORACLE
//
// A final-state rule where the events decide the outcome, liveness everywhere else:
//
//   * no event says the join failed (a refused authentication, a supplicant that refused or timed out, a SET_SSID
//     result that is not success), and when the chip has reported authentication, keys and an up link - the link's
//     last report up, and no loss of the association after a link-up or after that moment - the station is ready
//     at the end of the schedule, with the one SET_SSID it sent, no retry and no chip restart. A timed-out
//     authentication, an integrity error, a loss before the link came up, a repeated report change nothing;
//   * otherwise, once the chip joins cleanly again, the station is ready within its own bounds: the join time-out,
//     the bad-passphrase back-off, a chip restart after six failed joins.
//
// ASan/UBSan for everything the events go through.

#include "Cyw43Harness.hpp"
#include "TestKey.hpp"
#include "kvasir/Net/NetStack.hpp"
#include "kvasir/Net/drivers/Cyw43/Cyw43Raw.hpp"

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <string_view>
#include <vector>

using namespace Kvasir::Net;
using namespace std::chrono_literals;
using Cyw43Test::Chip;
using Cyw43Test::Clock;
using Cyw43Test::Firmware;

namespace {

void require(bool holds) {
    if(!holds) { __builtin_trap(); }
}

struct Sizing : BaseNetTraits {
    static constexpr TcpSizing     tcp{.connections = 2,
                                       .listeners   = 1,
                                       .rxBytes     = 2048,
                                       .txBytes     = 2048,
                                       .oooBlocks   = 4};
    static constexpr PacketSizing  packets{.count = 16, .largeSlots = 1};
    static constexpr UdpSizing     udp{.sockets = 4, .rxDatagrams = 4};
    static constexpr ServiceSizing services{.txStagingFrames = 4};
};

struct Config {
    using Traits = ResolvedTraits<Sizing>;

    static constexpr MacAddress       mac      = "de:ad:be:ef:00:02"_mac;
    static constexpr std::string_view hostname = "cyw43-join-fuzz";
    // A fixed address: ready() is the association, no DHCP window rejoins behind it.
    static constexpr StaticIpConfig ipConfig{"192.0.2.66"_ip,
                                             "192.0.2.1"_gateway,
                                             "255.255.255.0"_subnet_mask};
};

using Driver = Cyw43Raw<Clock,
                        Cyw43Test::Spi,
                        Cyw43Test::ChipSelect,
                        Cyw43Test::Power,
                        Cyw43Test::HostWake,
                        Config>;

// What an event does to the join, for the rule.
enum class Effect : std::uint8_t {
    none,       // changes nothing: a timed-out authentication, an integrity error, a repeat
    auth,       // authenticated
    linkUp,     // the link is up
    linkDown,   // the link is down: the link step undone, the association lost
    loss,       // the association ended (deauthentication, disassociation)
    keyed,      // the keys are in
    failure,    // the join failed: the driver retries
};

struct Step {
    Firmware::Event event;
    Effect          effect;
};

// WLC_E_* numbers and statuses as the driver reads them (Cyw43Ll.hpp; test_cyw43_events has their meanings).
constexpr std::array<Step, 16> table{
  {
   {{.type = 3}, Effect::auth},                   // AUTH, success
    {{.type = 3, .status = 2}, Effect::none},      // AUTH, timeout: the chip tries again
    {{.type = 3, .status = 5}, Effect::none},      // AUTH, no ack: the same
    {{.type = 3, .status = 1}, Effect::failure},   // AUTH, refused
    {{.type = 16, .flags = 1}, Effect::linkUp},    // LINK up
    {{.type = 16}, Effect::linkDown},              // LINK down
    {{.type = 46, .status = 6}, Effect::keyed},    // PSK_SUP, keyed
    {{.type = 46, .status = 8, .reason = 15}, Effect::failure},   // PSK_SUP, key exchange timed out
    {{.type = 46, .status = 4}, Effect::failure},                 // PSK_SUP, refused
    {{.type = 0}, Effect::none},                                  // SET_SSID, success
    {{.type = 0, .status = 3}, Effect::failure},                  // SET_SSID, no network
    {{.type = 0, .status = 1}, Effect::failure},                  // SET_SSID, failed
    {{.type = 11, .reason = 8}, Effect::loss},                    // DISASSOC
    {{.type = 6}, Effect::loss},                                  // DEAUTH_IND
    {{.type = 49}, Effect::none},                                 // ICV_ERROR
    {{.type = 3, .status = 6}, Effect::none},                     // AUTH, unsolicited
  }
};

std::vector<Firmware::Event> const cleanJoin{table[0].event,
                                             table[4].event,
                                             table[6].event,
                                             table[9].event};

// Whether the schedule decides a clean join (the rule above).
bool decidesACleanJoin(std::span<std::uint8_t const> schedule) {
    bool auth   = false;
    bool link   = false;
    bool lost   = false;
    bool keyed  = false;
    bool joined = false;
    for(auto const byte : schedule) {
        switch(table[byte & 0x0fU].effect) {
        case Effect::none: break;
        case Effect::auth: auth = true; break;
        case Effect::linkUp:
            link = true;
            if(!joined) { lost = false; }
            break;
        case Effect::linkDown:
            link = false;
            lost = true;
            break;
        case Effect::loss:    lost = true; break;
        case Effect::keyed:   keyed = true; break;
        case Effect::failure: return false;
        }
        if(joined && lost) { return false; }
        if(!joined && auth && link && keyed) {
            if(lost) { return false; }
            joined = true;
        }
    }
    return joined;
}

void pass(Driver& driver) {
    driver.poll();
    Clock::advance(200us);
}

long joins() {
    long count = 0;
    for(auto const& request : Firmware::requests) {
        count += request.command == Firmware::setSsid ? 1 : 0;
    }
    return count;
}

}   // namespace

extern "C" int LLVMFuzzerTestOneInput(std::uint8_t const* data,
                                      std::size_t         size) {
    if(size > 32) { return 0; }
    // A whole driver, and a chip from power-on, per input.
    Clock::reset();
    Chip::clear();
    Cyw43Test::Spi::clear();
    Firmware::running = true;
    Firmware::joins   = {{}};
    auto driver       = std::make_unique<Driver>(NetFuzz::testKey());
    require(driver->connect("home", "a passphrase").has_value());
    for(int i = 0; i < 25'000 && joins() == 0; ++i) { pass(*driver); }
    require(joins() == 1);

    auto const schedule = std::span{data, size};
    for(auto const byte : schedule) {
        auto const end = Clock::current + std::chrono::milliseconds{10 * (byte >> 4U)};
        while(Clock::current < end) { pass(*driver); }
        Firmware::report(table[byte & 0x0fU].event);
        pass(*driver);
    }
    for(int i = 0; i < 250; ++i) { pass(*driver); }   // 50 ms: the last events are taken

    auto const h = driver->health();
    if(decidesACleanJoin(schedule)) {
        require(driver->ready());
        require(joins() == 1);
        require(h.joinRetryCount == 0 && h.chipRestarts == 0);
        return 0;
    }
    // The chip joins cleanly from now on: ready within the join time-out, the back-off and a restart - 30 s - and
    // still ready after them (a rejoin the schedule asked for is over by then).
    Firmware::joins = {cleanJoin};
    for(int i = 0; i < 150'000; ++i) { pass(*driver); }
    require(driver->ready());
    return 0;
}

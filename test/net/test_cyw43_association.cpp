// Cyw43Raw from power-on to a running link and back, over the bus: what the chip reports arrives as frames on F2
// (Cyw43Harness.hpp, Firmware), and the test looks at what the driver then asks of the chip and puts on the air.
//
// test_cyw43_events has the rules of the event handler; here is what it cannot have - the way of an event through
// the bus, also ahead of an ioctl's reply, and what the state machine and serviceLink do with what it left.
//
// Event numbers: the manufacturer's host driver (see test_cyw43_events). Frame layouts: RFC 826 (ARP), RFC 2131 / 2132
// (DHCP), RFC 4443 (echo), RFC 4861 (neighbour discovery).
//
//   * a clean join: one SET_SSID, the passphrase and the name in their requests, the steps of the join off the bus,
//     the link ready, DHCP asked and served - and nothing in the driver's health that says otherwise;
//   * a link that goes down, reported while nothing else happens and ahead of an ioctl's reply: one join again;
//   * the end of the old association reported after the new join has begun: one join, not two;
//   * another network stored while the station is joined (configureStation): the next join - after a lost link, or a
//     connect() without a name - is that network's, with its key and its security set, and the addresses of the one
//     before are gone; the same network again keeps them, and one with another passphrase is joined with that one;
//   * what a join failed for, forgotten when connect() is given a network;
//   * a frame that failed its integrity check, off the bus: no join;
//   * a key exchange that timed out: the join again; a network that is not there: a retry a second, then the chip;
//   * associated and no DHCP reply: the join again after the window, and after the doubled window;
//   * transmit credit withheld: the chip restarted, joined again, and the lease asked for as INIT-REBOOT does;
//   * an outage longer than the transmit bound, a station's or a role switch's: no credit right after it is no
//     stall - the bound runs 2 s from the new association, not from the last progress before the outage;
//   * nothing received any more: the chip restarted; a link that stays deaf again and again, the window 8 x 30 s
//     long and running on across the association the DHCP client's silence makes anew;
//   * a chip that says nothing any more - after its first join, in its configuration, on a network with traffic and
//     without, as an access point, without credit, after every join: restarted within seconds, again and again with a
//     growing distance, no pass of the loop longer than two unanswered questions; one lost reply, and a network that
//     says nothing, restart nothing;
//   * a roam: announced when the keys are in, and once more 2 s later;
//   * an access point: its own address answers, link-local and global;
//   * what the chip answers an ioctl with (Firmware::replyStatus; the error numbers are the vendor's, see
//     Cyw43Harness.hpp): the down-only settings made while the interface is down, a refusal counted once, a refused
//     join trigger tried again a second later, one whose reply is lost left to the chip's events, a refused access
//     point restarted; an authentication that timed out
//     waits for the chip's own retry, one that was refused backs off 10 s;
//   * the association or the attempt before a join is left first, and the join waits for the chip's word that it was -
//     half a second at most; a link that ended by itself needs none of it;
//   * an authentication the chip aborted by itself: named as that, and no end of the attempt before its 8 s;
//   * a wrong passphrase: an attempt that failed, a second between two; what the chip still says about one is not
//     counted against the next.
#include "LogCapture.hpp"
// LogCapture first: it replaces the log macros the driver's header is about to use.
#include "Cyw43Harness.hpp"
#include "HostEnvironment.hpp"
#include "TestKey.hpp"
#include "kvasir/Net/NetStack.hpp"
#include "kvasir/Net/drivers/Cyw43/Cyw43Raw.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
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
using namespace std::chrono_literals;
using Cyw43Test::Chip;
using Cyw43Test::Clock;
using Cyw43Test::Firmware;
using Bytes = std::vector<std::byte>;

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
    static constexpr std::string_view hostname = "cyw43-test";
    static constexpr DhcpIpConfig     ipConfig{};
};

using Driver = Cyw43Raw<Clock,
                        Cyw43Test::Spi,
                        Cyw43Test::ChipSelect,
                        Cyw43Test::Power,
                        Cyw43Test::HostWake,
                        Config>;

// What the chip reports, by the firmware's numbers.
Firmware::Event const authenticated{.type = 3};
Firmware::Event const linkUp{.type = 16, .flags = 1};
Firmware::Event const linkDown{.type = 16};
Firmware::Event const keyed{.type = 46, .status = 6};
Firmware::Event const ssidSet{.type = 0};
Firmware::Event const noNetwork{.type = 0, .status = 3};
Firmware::Event const keysTimedOut{.type = 46, .status = 8, .reason = 15};
Firmware::Event const disassociated{.type = 11, .reason = 8};
// IEEE 802.11 reason code 3: the sender is leaving the network.
Firmware::Event const clientLeft{.type = 6, .reason = 3};
// ... 4: disassociated for inactivity.
Firmware::Event const deauthenticated{.type = 6, .reason = 4};
Firmware::Event const integrityError{.type = 49};
// WLC_E_AUTH with WLC_E_STATUS_FAIL (1) and WLC_E_STATUS_TIMEOUT (2): the vendor's numbers, as test_cyw43_events.
Firmware::Event const authRefused{.type = 3, .status = 1};
Firmware::Event const authTimedOut{.type = 3, .status = 2};
// ... and WLC_E_STATUS_ABORT (4).
Firmware::Event const authAborted{.type = 3, .status = 4};

// WLC_SET_WSEC (cyw43_ll.c).
constexpr std::uint32_t setWsec = 134;

std::vector<Firmware::Event> const goodJoin{authenticated, linkUp, keyed, ssidSet};

// The same join, given while the station was still on a network: that one's end is reported first.
std::vector<Firmware::Event> const lateJoin{disassociated,
                                            linkDown,
                                            authenticated,
                                            linkUp,
                                            keyed,
                                            ssidSet};

// A passphrase that is not the network's, as the part reports it: associated, no answer to the second handshake message
// for the supplicant's 2.5 s, and a second later its refusal and the access point's deauthentication (reason 15).
std::vector<Firmware::Event> const wrongPassphrase{
  authenticated,
  linkUp,
  ssidSet,
  {.type = 46, .status = 8, .reason = 15, .after = 2500ms},
  {.type = 46, .status = 8, .reason = 14, .after = 3600ms},
  { .type = 6, .status = 0, .reason = 15, .after = 3600ms}
};

std::uint8_t at(Firmware::Bytes const& frame,
                std::size_t            index) {
    return index < frame.size() ? frame[index] : std::uint8_t{0};
}

std::uint32_t be16At(Firmware::Bytes const& frame,
                     std::size_t            index) {
    return (std::uint32_t{at(frame, index)} << 8U) | at(frame, index + 1);
}

// ----- what the driver put on the air --------------------------------------------------------------------------

struct DhcpMessage {
    std::uint8_t                               type{};
    std::array<std::uint8_t, 4>                xid{};
    std::array<std::uint8_t, 4>                clientAddress{};
    std::optional<std::array<std::uint8_t, 4>> requested{};
    bool                                       namesServer{false};
};

std::optional<DhcpMessage> dhcpOf(Firmware::Bytes const& frame) {
    if(be16At(frame, 12) != 0x0800 || at(frame, 23) != 17 || be16At(frame, 34) != 68
       || be16At(frame, 36) != 67)
    {
        return std::nullopt;
    }
    std::size_t constexpr boot = 42;
    DhcpMessage message{};
    for(std::size_t i = 0; i < 4; ++i) {
        message.xid[i]           = at(frame, boot + 4 + i);
        message.clientAddress[i] = at(frame, boot + 12 + i);
    }
    std::size_t pos = boot + 240;
    while(pos + 1 < frame.size() && frame[pos] != 255) {
        if(frame[pos] == 0) {
            ++pos;
            continue;
        }
        if(frame[pos] == 53) { message.type = at(frame, pos + 2); }
        if(frame[pos] == 54) { message.namesServer = true; }
        if(frame[pos] == 50) {
            message.requested = std::array{at(frame, pos + 2),
                                           at(frame, pos + 3),
                                           at(frame, pos + 4),
                                           at(frame, pos + 5)};
        }
        pos += 2U + frame[pos + 1];
    }
    return message;
}

// An ARP announcement (RFC 5227 2.3): a request, broadcast, sender and target address the same.
bool isAnnouncement(Firmware::Bytes const& frame) {
    return be16At(frame, 12) == 0x0806 && be16At(frame, 20) == 1 && at(frame, 0) == 0xff
        && frame.size() >= 42
        && std::equal(frame.begin() + 28, frame.begin() + 32, frame.begin() + 38);
}

// ----- what comes off the air ----------------------------------------------------------------------------------

constexpr std::array<std::uint8_t, 6> serverMac{0x02, 0, 0, 0, 0, 0xaa};
constexpr std::array<std::uint8_t, 4> serverIp{192, 0, 2, 1};
constexpr std::array<std::uint8_t, 4> leased{192, 0, 2, 77};
constexpr std::array<std::uint8_t, 6> ownMac{0x02,
                                             0,
                                             0,
                                             0,
                                             0x43,
                                             0x01};   // Firmware::answer, cur_etheraddr

Bytes asBytes(Firmware::Bytes const& in) {
    Bytes out(in.size());
    std::ranges::transform(in, out.begin(), [](std::uint8_t b) { return std::byte{b}; });
    return out;
}

std::uint32_t sumOf(std::span<std::uint8_t const> data,
                    std::uint32_t                 sum = 0) {
    for(std::size_t i = 0; i < data.size(); i += 2) {
        sum += (std::uint32_t{data[i]} << 8U) | (i + 1 < data.size() ? data[i + 1] : 0U);
    }
    return sum;
}

std::uint16_t checksumOf(std::uint32_t sum) {
    while((sum >> 16U) != 0) { sum = (sum & 0xffffU) + (sum >> 16U); }
    return static_cast<std::uint16_t>(~sum);
}

template<std::size_t N>
void append(Firmware::Bytes&     out,
            std::array<std::uint8_t,
                       N> const& bytes) {
    out.insert(out.end(), bytes.begin(), bytes.end());
}

// A server's broadcast answer: OFFER (2) or ACK (5), the lease an hour.
Bytes dhcpAnswer(DhcpMessage const& to,
                 std::uint8_t       type) {
    Firmware::Bytes boot(236, 0);
    boot[0] = 2;
    boot[1] = 1;
    boot[2] = 6;
    std::ranges::copy(to.xid, boot.begin() + 4);
    boot[10] = 0x80;   // broadcast
    std::ranges::copy(leased, boot.begin() + 16);
    std::ranges::copy(ownMac, boot.begin() + 28);
    boot.insert(boot.end(), {99, 130, 83, 99});
    boot.insert(boot.end(), {53, 1, type, 54, 4});
    append(boot, serverIp);
    boot.insert(boot.end(), {1, 4, 255, 255, 255, 0, 3, 4});
    append(boot, serverIp);
    boot.insert(boot.end(), {51, 4, 0, 0, 0x0e, 0x10, 255});

    Firmware::Bytes ip{0x45, 0, 0, 0, 0, 1, 0, 0, 64, 17, 0, 0};
    append(ip, serverIp);
    ip.insert(ip.end(), {255, 255, 255, 255});
    auto const total = 28 + boot.size();
    ip[2]            = static_cast<std::uint8_t>(total >> 8U);
    ip[3]            = static_cast<std::uint8_t>(total);
    auto const sum   = checksumOf(sumOf(ip));
    ip[10]           = static_cast<std::uint8_t>(sum >> 8U);
    ip[11]           = static_cast<std::uint8_t>(sum);

    Firmware::Bytes frame(6, 0xff);
    append(frame, serverMac);
    frame.insert(frame.end(), {0x08, 0x00});
    frame.insert(frame.end(), ip.begin(), ip.end());
    frame.insert(frame.end(), {0, 67, 0, 68});
    Firmware::be16(frame, static_cast<std::uint32_t>(8 + boot.size()));
    Firmware::be16(frame, 0);   // no checksum (RFC 768)
    frame.insert(frame.end(), boot.begin(), boot.end());
    return asBytes(frame);
}

// ----- the station and its network -----------------------------------------------------------------------------

struct Station {
    std::unique_ptr<Driver>        driver = std::make_unique<Driver>(NetFuzz::testKey());
    bool                           serves{true};   // the network has a DHCP server that answers
    std::size_t                    looked{0};      // frames of Firmware::sent the server has seen
    std::vector<DhcpMessage>       asked{};
    std::vector<Clock::time_point> askedAt{};
    Clock::duration                longestPass{};

    void pass() {
        auto const begun = Clock::current;
        driver->poll();
        longestPass = std::max(longestPass, Clock::current - begun);
        for(; looked < Firmware::sent.size(); ++looked) {
            auto const message = dhcpOf(Firmware::sent[looked].ethernet);
            if(!message) { continue; }
            asked.push_back(*message);
            askedAt.push_back(Firmware::sent[looked].at);
            if(!serves) { continue; }
            if(message->type == 1) { Firmware::receive(dhcpAnswer(*message, 2)); }
            if(message->type == 3) { Firmware::receive(dhcpAnswer(*message, 5)); }
        }
    }

    template<typename Done>
    bool until(Done                      done,
               std::chrono::milliseconds limit) {
        auto const end = Clock::current + limit;
        while(!done() && Clock::current < end) {
            pass();
            Clock::advance(200us);
        }
        return done();
    }

    void run(std::chrono::milliseconds span) {
        until([] { return false; }, span);
    }

    [[nodiscard]] bool bound() const { return driver->host.ip == Ipv4Address{"192.0.2.77"}; }
};

void clearAll() {
    Clock::reset();
    Chip::clear();
    Cyw43Test::Spi::clear();
    LogCapture::lines.clear();
    Firmware::running = true;
    Firmware::joins   = {goodJoin};
}

std::vector<Firmware::Request const*> requestsOf(std::uint32_t command) {
    std::vector<Firmware::Request const*> out;
    for(auto const& request : Firmware::requests) {
        if(request.command == command) { out.push_back(&request); }
    }
    return out;
}

long joinCount() { return static_cast<long>(requestsOf(Firmware::setSsid).size()); }

long millis(Clock::duration span) {
    return static_cast<long>(std::chrono::duration_cast<std::chrono::milliseconds>(span).count());
}

void join(Station& station) {
    check(station.driver->connect("home", "a passphrase").has_value(), "the credentials are taken");
    check(station.until([&] { return station.driver->ready(); }, 5s), "the station joins");
}

void joinAndBind(Station& station) {
    join(station);
    check(station.until([&] { return station.bound(); }, 5s), "and has its lease");
}

// Joined, and quiet: what IPv6 sends of itself at a start - the group's report, the probe, three solicitations 4 s
// apart - is out. A frame of it handed to a chip that has just gone dead is the transmit bound's case, not the
// silence's, and one the chip takes puts the question off.
void joinAndSettle(Station& station) {
    joinAndBind(station);
    station.run(20s);
}

// ---------------------------------------------------------------------------------------------------------------

void testACleanJoin() {
    std::printf("  a clean join\n");
    clearAll();
    Station station;
    joinAndBind(station);
    checkEqual(joinCount(), 1, "one SET_SSID");
    if(joinCount() == 1) {
        auto const& data = requestsOf(Firmware::setSsid)[0]->data;
        checkEqual(static_cast<long>(data.size()),
                   36,
                   "its request: a length and 32 octets of name");
        check(Firmware::read32(data, 0) == 4
                && std::string(data.begin() + 4, data.begin() + 8) == "home" && at(data, 8) == 0,
              "the name in it");
    }
    auto const keys = requestsOf(Firmware::setPmk);
    checkEqual(static_cast<long>(keys.size()), 1, "the passphrase given once");
    if(keys.size() == 1) {
        auto const& data = keys[0]->data;
        check(at(data, 0) == 12
                && std::string(data.begin() + 4, data.begin() + 16) == "a passphrase",
              "with its length in front");
    }
    check(std::ranges::all_of(Firmware::sent, [](auto const& f) { return f.interface == 0; }),
          "every frame leaves on the station's interface");
    check(station.driver->host.mac == MacAddress{"02:00:00:00:43:01"},
          "the MAC address is the chip's own");
    checkEqual(Firmware::badFrames, 0, "every frame to the chip has its length and the complement");
    auto const h = station.driver->health();
    checkEqual(h.ioctlTimeouts, 0, "every ioctl was answered");
    checkEqual(h.ioctlFailures, 0, "none refused");
    checkEqual(h.ioctlIdStale, 0, "no reply to nobody");
    checkEqual(h.chipRestarts + h.linkLosses + h.joinRetryCount + h.busFailures,
               0,
               "no restart, loss, retry or bus failure");
    station.run(20s);
    checkEqual(joinCount(), 1, "and the association stands");
}

void testALinkThatGoesDown() {
    std::printf("  a link that goes down\n");
    clearAll();
    Station station;
    joinAndBind(station);
    auto const reported = Clock::current;
    auto const lost     = Firmware::sent.size();
    Firmware::report(linkDown);
    check(station.until([&] { return joinCount() == 2; }, 3s), "the station joins again");
    auto const rejoined = Firmware::sent.size();
    if(joinCount() == 2) {
        auto const gap = millis(requestsOf(Firmware::setSsid)[1]->at - reported);
        check(gap >= 200 && gap < 260,
              "after the 200 ms the chip needs (" + std::to_string(gap) + ")");
    }
    check(station.until([&] { return station.driver->ready(); }, 3s), "and is back");
    checkEqual(station.driver->health().linkLosses, 1, "one loss counted");
    station.run(10s);
    checkEqual(joinCount(), 2, "one join, and it stands");
    checkEqual(station.driver->health().chipRestarts, 0, "the chip was not restarted");
    // The new lease's first announcement was on its way to the chip when the link went, and is the only one of the old
    // association: the second, 2 s later, was for that link. The address was kept over the loss, and is announced on
    // the new association as on a first one (RFC 5227 section 2.3): two, 2 s apart, and none left over beside them.
    std::vector<Clock::time_point> before;
    std::vector<Clock::time_point> announced;
    for(auto i = lost; i < Firmware::sent.size(); ++i) {
        if(isAnnouncement(Firmware::sent[i].ethernet)) {
            (i < rejoined ? before : announced).push_back(Firmware::sent[i].at);
        }
    }
    checkEqual(static_cast<long>(before.size()), 1, "the old association had the first of its two");
    checkEqual(static_cast<long>(announced.size()), 2, "the address it kept is announced twice");
    if(announced.size() == 2) {
        auto const gap = millis(announced[1] - announced[0]);
        check(gap >= 1990 && gap < 2050, "2 s apart (" + std::to_string(gap) + ")");
    }
}

// One way to the next join each: a lost link, and a connect() that names no network.
template<typename Leave>
void joinsTheOneStoredSince(Leave              leave,
                            std::string const& how) {
    clearAll();
    Station station;
    joinAndBind(station);
    auto const generation = station.driver->stack.linkGeneration();
    check(station.driver->configureStation({.ssid = "work", .passphrase = "its own phrase"})
            .has_value(),
          "another network is stored");
    station.run(1s);
    check(joinCount() == 1 && station.bound(), "the association it was stored on stands");
    station.serves = false;   // so that an address held after the join is one kept
    leave(station);
    check(station.until([&] { return joinCount() == 2; }, 3s), "a join" + how);
    if(joinCount() == 2) {
        auto const& data = requestsOf(Firmware::setSsid)[1]->data;
        check(std::string(data.begin() + 4, data.begin() + 8) == "work",
              "of the network stored since");
    }
    auto const keys = requestsOf(Firmware::setPmk);
    check(joinCount() == 2 && keys.size() == 2
            && std::string(keys[1]->data.begin() + 4, keys[1]->data.begin() + 18)
                 == "its own phrase"
            && keys[1]->at < requestsOf(Firmware::setSsid)[1]->at,
          "with its key, given before the name");
    check(requestsOf(setWsec).size() == 2, "and its security");
    check(station.until([&] { return station.driver->ready(); }, 3s), "the station is on it");
    check(station.driver->host.ip == Ipv4Address{}, "without the other network's address");
    checkEqual(station.driver->stack.linkGeneration() - generation, 1, "the stack told once");
}

void testAnotherNetworkStoredWhileJoined() {
    std::printf("  another network stored while joined\n");
    joinsTheOneStoredSince([](Station&) { Firmware::report(linkDown); }, " after a lost link");
    joinsTheOneStoredSince(
      [](Station& station) { check(station.driver->connect().has_value(), "connect()"); },
      " after connect()");
    // The same one again is a flap: its lease stands.
    clearAll();
    Station station;
    joinAndBind(station);
    auto const generation = station.driver->stack.linkGeneration();
    check(
      station.driver->configureStation({.ssid = "home", .passphrase = "a passphrase"}).has_value(),
      "the same network is stored");
    Firmware::report(linkDown);
    check(station.until([&] { return joinCount() == 2 && station.driver->ready(); }, 3s),
          "joined again after a lost link");
    check(station.bound(), "with its address");
    checkEqual(station.driver->stack.linkGeneration() - generation, 0, "the stack told nothing");
}

// The passphrase the network is about to be changed to, or a mistyped one: its lease stands, its key does not.
void testAnotherPassphraseStoredWhileJoined() {
    std::printf("  another passphrase stored while joined\n");
    clearAll();
    Station station;
    check(!station.driver->joinedAsGiven(), "nothing joined yet");
    joinAndBind(station);
    check(station.driver->joinedAsGiven(), "joined as it was given");
    auto const generation = station.driver->stack.linkGeneration();
    check(station.driver->configureStation({.ssid = "home", .passphrase = "a new passphrase"})
            .has_value(),
          "another passphrase is stored");
    check(!station.driver->joinedAsGiven(), "that one has joined nothing");
    Firmware::report(linkDown);
    check(station.until([&] { return joinCount() == 2 && station.driver->ready(); }, 3s),
          "joined again after a lost link");
    auto const keys = requestsOf(Firmware::setPmk);
    check(keys.size() == 2
            && std::string(keys[1]->data.begin() + 4, keys[1]->data.begin() + 20)
                 == "a new passphrase"
            && keys[1]->at < requestsOf(Firmware::setSsid)[1]->at,
          "with the new key, given before the name");
    check(station.driver->joinedAsGiven(), "joined as it is given now");
    check(station.bound(), "with its address");
    checkEqual(station.driver->stack.linkGeneration() - generation, 0, "the stack told nothing");
    // Another name with the passphrase of the one before is another network.
    check(station.driver->configureStation({.ssid = "work", .passphrase = "a new passphrase"})
            .has_value(),
          "another name is stored");
    check(!station.driver->joinedAsGiven(), "that one has not been joined either");
}

// connect() is asked for over the network it leaves as a rule (an admin command, a portal's page): what answers it has
// to be on the air before the station goes, as before a change of role.
void testANetworkIsLeftAfterTheReply() {
    std::printf("  another network asked for while joined\n");
    auto const joinedAt = [](std::size_t which) {
        auto const joins = requestsOf(Firmware::setSsid);
        return joins.size() > which ? joins[which]->at : Clock::time_point{};
    };
    auto const nameOf = [](std::size_t which) {
        auto const joins = requestsOf(Firmware::setSsid);
        if(joins.size() <= which) { return std::string{}; }
        return std::string(joins[which]->data.begin() + 4, joins[which]->data.begin() + 8);
    };
    {
        clearAll();
        Station station;
        joinAndBind(station);
        auto const generation = station.driver->stack.linkGeneration();
        auto const asked      = Clock::now();
        check(station.driver->connect("work", "its own phrase").has_value(), "another network");
        station.run(290ms);
        check(joinCount() == 1 && station.driver->ready() && station.bound()
                && station.driver->stack.linkGeneration() == generation,
              "290 ms on, the station and its connections are where they were");
        station.serves = false;   // so that an address held after the join is one kept
        check(station.until([&] { return joinCount() == 2; }, 1s), "then it goes");
        check(joinedAt(1) - asked >= 300ms && joinedAt(1) - asked < 600ms && nameOf(1) == "work",
              "to that network, not before 300 ms");
        check(!station.bound(),
              "the address goes with the network it was for, not with the next one's join");
        check(station.until([&] { return station.driver->ready(); }, 3s), "and is on it");
        check(station.driver->host.ip == Ipv4Address{}, "without the other network's address");
        checkEqual(station.driver->stack.linkGeneration() - generation, 1, "the stack told once");
        station.run(1s);
        checkEqual(joinCount(), 2, "one join, no second");
    }
    {
        clearAll();
        Station station;
        joinAndBind(station);
        check(station.driver->connect("work", "its own phrase").has_value(), "another network");
        station.run(100ms);
        check(station.driver->connect("cafe", "a third phrase").has_value(), "and a third");
        check(station.until([&] { return joinCount() == 2 && station.driver->ready(); }, 3s)
                && nameOf(1) == "cafe",
              "the last one asked for is joined");
    }
    {
        clearAll();
        Station station;
        joinAndBind(station);
        check(station.driver->connect("work", "its own phrase").has_value(), "another network");
        station.run(100ms);
        Firmware::report(linkDown);
        check(station.until([&] { return joinCount() == 2 && station.driver->ready(); }, 3s)
                && nameOf(1) == "work",
              "a link lost meanwhile: the next join is that network's");
        station.run(1s);
        checkEqual(joinCount(), 2, "and nothing is left to do after it");
    }
    {
        clearAll();
        Station station;
        joinAndBind(station);
        check(station.driver->connect("work", "its own phrase").has_value(), "another network");
        station.run(100ms);
        station.driver->disconnect();
        station.run(1s);
        check(joinCount() == 1 && !station.driver->ready(), "disconnect() meanwhile: it stays off");
    }
}

void testWhatAJoinFailedForIsForgottenByConnect() {
    std::printf("  a refused network, and another one\n");
    clearAll();
    Firmware::joins = {{authRefused}, goodJoin};
    Station station;
    check(station.driver->connect("home", "a passphrase").has_value(), "the credentials are taken");
    check(
      station.until([&] { return station.driver->lastJoinError() == Driver::JoinError::badauth; },
                    5s),
      "refused, and said so");
    station.run(1s);
    check(station.driver->lastJoinError() == Driver::JoinError::badauth,
          "for as long as it stands");
    check(station.driver->connect("work", "its own phrase").has_value(), "another network");
    check(station.driver->lastJoinError() == Driver::JoinError::none,
          "that one has not been refused");
}

void testALossAheadOfAReply() {
    std::printf("  a loss reported ahead of an ioctl's reply\n");
    clearAll();
    Station station;
    joinAndBind(station);
    Firmware::beforeNextReply = {disassociated};
    check(station.driver->startScan().has_value(), "an ioctl in the running link");
    check(station.until([&] { return joinCount() == 2; }, 3s), "the station joins again");
    check(station.until([&] { return station.driver->ready(); }, 3s), "and is back");
    checkEqual(station.driver->health().linkLosses, 1, "one loss");
    checkEqual(station.driver->health().ioctlTimeouts, 0, "and the ioctl had its reply");
}

// The lamp's ioctl is posted: nobody waits for its reply, and where the chip grants no credit nobody waits to send it.
void testTheLampHoldsNothingUp() {
    std::printf("  the lamp\n");
    clearAll();
    Station station;
    joinAndBind(station);
    station.run(100ms);
    auto const lamps = [] {
        return static_cast<long>(std::ranges::count_if(Firmware::requests, [](auto const& request) {
            return request.command == 263 && request.data.size() == 16 && request.data[0] == 'g'
                && request.data[4] == 'o';
        }));
    };
    // "gpioout", its terminator, the mask and the value.
    station.driver->led(true);
    station.run(5ms);
    checkEqual(lamps(), 1, "switched on once");
    if(lamps() == 1) {
        auto const& data = Firmware::requests.back().data;
        check(Firmware::read32(data, 8) == 1 && Firmware::read32(data, 12) == 1, "pin 0 to 1");
    }
    station.driver->led(false);
    station.run(5ms);
    station.driver->led(true);
    station.run(5ms);
    checkEqual(lamps(), 3, "and each time it changes: the replies came");
    auto const h = station.driver->health();
    checkEqual(h.ioctlTimeouts + h.ioctlIdStale + h.ioctlFailures, 0, "none of them an error");

    Firmware::grantsCredit = false;
    for(int i = 0; i < 12; ++i) {
        station.driver->stack.announcePresence(Clock::now());
        station.run(5ms);
    }
    auto const before = lamps();
    station.driver->led(false);
    auto longest = Clock::duration{0};
    for(int i = 0; i < 100; ++i) {
        auto const start = Clock::current;
        station.driver->poll();
        longest = std::max(longest, Clock::current - start);
        Clock::advance(1ms);
    }
    check(longest < 20ms,
          "without credit no pass takes long (" + std::to_string(millis(longest)) + " ms)");
    checkEqual(lamps(), before, "and the lamp is as it was");
    Firmware::grantsCredit = true;
    Firmware::queue(2, {});
    station.run(50ms);
    checkEqual(lamps(), before + 1, "with credit it follows");
}

// The chip ends the old association when it is given the network to join, and says so afterwards.
void testTheOldAssociationsEndAfterTheNewJoinBegan() {
    std::printf("  the old association's end after the new join began\n");
    clearAll();
    Firmware::joins = {goodJoin, lateJoin, goodJoin};
    Station station;
    joinAndBind(station);
    Firmware::report(linkDown);
    check(station.until([&] { return joinCount() == 2; }, 3s), "the station joins again");
    station.run(10s);
    check(station.driver->ready(), "the link is up");
    checkEqual(joinCount(), 2, "by that one join");
    checkEqual(station.driver->health().linkLosses, 1, "one link was lost, and is counted once");
}

void testAnIntegrityError() {
    std::printf("  a frame that failed its integrity check\n");
    clearAll();
    Station station;
    joinAndBind(station);
    Firmware::report(integrityError);
    station.run(5s);
    checkEqual(station.driver->health().integrityErrors, 1, "counted");
    checkEqual(joinCount(), 1, "no join");
    check(station.driver->ready(), "the association stands");
}

void testAKeyExchangeThatTimedOut() {
    std::printf("  a key exchange that timed out\n");
    clearAll();
    Firmware::joins = {
      {authenticated, linkUp, keysTimedOut},
      goodJoin
    };
    Station station;
    join(station);
    checkEqual(joinCount(), 2, "the second attempt");
    if(joinCount() == 2) {
        auto const gap
          = millis(requestsOf(Firmware::setSsid)[1]->at - requestsOf(Firmware::setSsid)[0]->at);
        check(gap >= 1000 && gap < 1100, "a second after the first (" + std::to_string(gap) + ")");
    }
    auto const h = station.driver->health();
    checkEqual(h.pskTimeouts, 1, "counted as what it was");
    checkEqual(h.joinRetryCount, 1, "and as a retry");
    check(station.driver->ready(), "joined");
}

void testANetworkThatIsNotThere() {
    std::printf("  a network that is not there\n");
    clearAll();
    Firmware::joins = {{noNetwork}};
    Station station;
    check(station.driver->connect("home", "a passphrase").has_value(), "the credentials are taken");
    check(station.until([] { return Chip::powerUps == 2; }, 20s), "the chip is restarted");
    checkEqual(joinCount(), 6, "after six attempts");
    checkEqual(station.driver->health().joinFailures, 1, "counted once");
    Firmware::joins = {goodJoin};
    check(station.until([&] { return station.driver->ready(); }, 10s),
          "and the station joins when the network is back");
}

void testNoDhcpReply() {
    std::printf("  associated and no DHCP reply\n");
    clearAll();
    Station station;
    station.serves = false;
    join(station);
    check(station.until([&] { return joinCount() == 2; }, 60s), "the station joins again");
    check(!station.askedAt.empty() && joinCount() == 2, "it had asked");
    if(!station.askedAt.empty() && joinCount() == 2) {
        auto const gap = millis(requestsOf(Firmware::setSsid)[1]->at - station.askedAt.front());
        check(gap >= 30'000 && gap < 31'000,
              "30 s after its first request (" + std::to_string(gap) + ")");
    }
    checkEqual(station.driver->health().dhcpSilenceRejoins, 1, "counted");
    auto const again = Clock::current;
    check(station.until([&] { return joinCount() == 3; }, 120s), "and once more");
    auto const second = millis(Clock::current - again);
    check(second >= 60'000 && second < 63'000,
          "after twice the window (" + std::to_string(second) + ")");
    checkEqual(station.driver->health().chipRestarts, 0, "the chip was not restarted");
    station.serves = true;
    check(station.until([&] { return station.bound(); }, 90s),
          "and the lease when the server answers");
}

void testWithheldCredit() {
    std::printf("  transmit credit withheld\n");
    clearAll();
    Station station;
    joinAndBind(station);
    station.run(100ms);
    station.asked.clear();
    station.askedAt.clear();
    // The chip stops granting credit: what it granted is used up, then the frames stay here.
    Firmware::grantsCredit = false;
    auto const withheld    = Clock::current;
    for(int i = 0; i < 12; ++i) {
        station.driver->stack.announcePresence(Clock::now());
        station.run(5ms);
    }
    check(station.until([] { return Chip::powerUps == 2; }, 5s), "the chip is restarted");
    auto const after = millis(Clock::current - withheld);
    check(after >= 2000 && after < 2600, "2 s later (" + std::to_string(after) + ")");
    checkEqual(station.driver->health().txCreditStalls, 1, "counted");
    station.serves = false;
    check(station.until([&] { return station.driver->ready() && !station.asked.empty(); }, 10s),
          "joined again, and the lease asked for");
    if(!station.asked.empty()) {
        auto const& question = station.asked.front();
        checkEqual(question.type, 3, "a REQUEST");
        check(question.requested == leased, "that names the address");
        check(!question.namesServer, "no server");
        check(question.clientAddress == std::array<std::uint8_t, 4>{}, "and none as its own");
    }
    check(station.bound(), "the address is kept meanwhile");
}

// The transmit bound counts time the chip withholds credit from a link that is up, from the first pass that found
// frames waiting - never an outage. Here the chip grants credit one frame at a time, the link goes, and the access
// point takes 3 s, more than the bound, to have the station back. From the loss on the chip grants nothing more: the
// one frame of credit there is takes the join, and the new association begins with frames waiting (the groups said
// again, RFC 3810 / RFC 2710) and none able to leave. Returns when it began.
Clock::time_point rejoinWithoutCredit(Station& station) {
    Firmware::creditWindow = 1;
    Firmware::joins        = {goodJoin, {}};   // the second join's steps come from the test, 3 s on
    joinAndBind(station);
    station.run(3s);
    auto const sentBefore  = Firmware::sent.size();
    Firmware::creditWindow = 0;
    Firmware::report(linkDown);
    check(station.until([] { return joinCount() == 2; }, 1s), "the station joins again");
    checkEqual(static_cast<long>(Firmware::sent.size() - sentBefore),
               0,
               "nothing went out meanwhile: the credit took the join");
    station.run(3s);
    for(auto const& event : goodJoin) { Firmware::report(event); }
    check(station.until([&] { return station.driver->ready(); }, 1s), "3 s on, the link is back");
    return Clock::current;
}

void testAnOutageIsNoTransmitStall() {
    std::printf("  an outage longer than the transmit bound, and credit late after it\n");
    clearAll();
    Station station;
    rejoinWithoutCredit(station);
    auto const sentBefore = Firmware::sent.size();
    station.run(1500ms);
    checkEqual(station.driver->health().txCreditStalls,
               0,
               "a second and a half without credit on the new association is no stall");
    checkEqual(Chip::powerUps, 1, "the chip was not restarted");
    checkEqual(static_cast<long>(Firmware::sent.size() - sentBefore), 0, "and nothing could leave");
    Firmware::creditWindow = 8;
    Firmware::queue(2, {});
    station.run(10ms);
    check(Firmware::sent.size() > sentBefore, "with credit what waited leaves");
    station.run(5s);
    checkEqual(station.driver->health().txCreditStalls, 0, "no stall after it");
    check(station.driver->ready() && station.bound(),
          "on the association made then, with the lease");
}

void testTheBoundAfterAnOutageRunsFromTheNewAssociation() {
    std::printf("  an outage longer than the transmit bound, and no credit after it\n");
    clearAll();
    Station    station;
    auto const back = rejoinWithoutCredit(station);
    check(station.until([] { return Chip::powerUps == 2; }, 5s), "the chip is restarted");
    auto const after = millis(Clock::current - back);
    check(after >= 2000 && after < 2100,
          "2 s into the new association, not at its start (" + std::to_string(after) + ")");
    checkEqual(station.driver->health().txCreditStalls, 1, "counted once");
}

// The same for an access point, after a role switch: the station's last progress is no start for the access
// point's bound. The chip grants one frame at a time through the restart, and nothing from the access point's
// `bss` up on - the readback of its state takes the last frame of credit.
void testAnAccessPointsBoundRunsFromItsStart() {
    std::printf("  a role switch, and no credit on the access point\n");
    clearAll();
    Firmware::creditWindow = 1;
    Station station;
    joinAndBind(station);
    station.run(1s);
    check(station.driver
            ->startAp({.ssid       = "lab",
                       .passphrase = "a passphrase",
                       .ip         = Ipv4Address{"192.0.2.1"},
                       .subnet     = SubnetMask{Ipv4Address{"255.255.255.0"}},
                       .v6         = Ipv6Address{"2001:db8:7::1"}})
            .has_value(),
          "the switch is asked for");
    auto const bssUp = [] {
        if(Firmware::requests.empty()) { return false; }
        auto const& last = Firmware::requests.back();
        return last.command == 263 && last.data.size() >= 4
            && std::string_view{reinterpret_cast<char const*>(last.data.data()), 4}
                 == std::string_view{"bss\0", 4};
    };
    check(station.until(bssUp, 5s), "the access point's BSS is started");
    Firmware::creditWindow = 0;
    check(station.until([&] { return station.driver->ready(); }, 1s), "and is up");
    auto const up = Clock::current;
    check(station.until([] { return Chip::powerUps == 3; }, 5s),
          "with no credit the chip is restarted");
    auto const after = millis(Clock::current - up);
    check(after >= 2000 && after < 2100,
          "2 s after the access point came up (" + std::to_string(after) + ")");
    checkEqual(station.driver->health().txCreditStalls, 1, "counted once");
}

// The access point started five times, the station joined again between: a start takes nothing it does not give
// back. The census of every table of the stack (HostEnvironment.hpp) after each start; the first, third and fifth
// have to agree. Every start used to join its address's solicited-node group once more - a group the host listens
// on by its addresses already (HostContext::forEachV6ListenedGroup) - and the fourth start found the table of four
// group slots full.
void testAnAccessPointStartedFiveTimes() {
    std::printf("  an access point started five times\n");
    clearAll();
    Station station;
    joinAndBind(station);
    std::vector<NetFuzz::Census> censuses;
    bool                         cycled = true;
    for(int start = 0; start < 5; ++start) {
        cycled = cycled
              && station.driver
                   ->startAp({.ssid       = "lab",
                              .passphrase = "a passphrase",
                              .ip         = Ipv4Address{"192.0.2.1"},
                              .subnet     = SubnetMask{Ipv4Address{"255.255.255.0"}},
                              .v6         = Ipv6Address{"2001:db8:7::1"}})
                   .has_value();
        cycled = cycled
              && station.until(
                [&] {
                    return station.driver->ready()
                        && station.driver->host.ip == Ipv4Address{"192.0.2.1"};
                },
                10s);
        station.run(1s);
        censuses.push_back(NetFuzz::censusOf(station.driver->stack, Clock::now()));
        cycled = cycled && station.driver->connect("home", "a passphrase").has_value();
        cycled = cycled && station.until([&] { return station.bound(); }, 10s);
        station.run(1s);
    }
    check(cycled, "five times the access point came up, and the station joined again after it");
    if(censuses.size() == 5) {
        if(!(censuses[0] == censuses[2] && censuses[2] == censuses[4])) {
            NetFuzz::Census::printDifference(censuses[0], censuses[4]);
        }
        check(censuses[0] == censuses[2] && censuses[2] == censuses[4],
              "the census after the first, third and fifth start is the same");
    }
    checkEqual(station.driver->health().apStartFailures, 0, "no start failed");
}

// The server answers an ARP request for its address the station sent, if there is one (RFC 826): true once it did.
bool answerTheServersArp() {
    for(auto const& frame : Firmware::sent) {
        if(be16At(frame.ethernet, 12) != 0x0806 || be16At(frame.ethernet, 20) != 1
           || at(frame.ethernet, 41) != serverIp[3])
        {
            continue;
        }
        Firmware::Bytes reply;
        append(reply, ownMac);
        append(reply, serverMac);
        reply.insert(reply.end(), {0x08, 0x06, 0, 1, 0x08, 0, 6, 4, 0, 2});
        append(reply, serverMac);
        append(reply, serverIp);
        append(reply, ownMac);
        append(reply, leased);
        reply.resize(60, 0);
        Firmware::receive(asBytes(reply));
        return true;
    }
    return false;
}

void testNothingReceived() {
    std::printf("  nothing received any more\n");
    clearAll();
    Station station;
    joinAndBind(station);
    auto socket = station.driver->openUdp(5000);
    check(static_cast<bool>(socket), "a socket");
    // The server's address is resolved: it answers the first ARP request and is never heard again.
    auto answered                        = false;
    station.serves                       = false;
    std::array<std::byte, 4> const words = {};
    auto const                     start = Clock::current;
    while(Chip::powerUps == 1 && Clock::current - start < 60s) {
        (void)socket.sendTo({IpAddr{Ipv4Address{"192.0.2.1"}}, 9}, words);
        answered = answered || answerTheServersArp();
        station.run(500ms);
    }
    check(answered, "the neighbour was resolved");
    checkEqual(Chip::powerUps, 2, "the chip is restarted");
    auto const after = millis(Clock::current - start);
    check(after >= 30'000 && after < 36'000,
          "after the window and its probes (" + std::to_string(after) + ")");
    checkEqual(static_cast<long>(station.driver->host.stats.linkSilentRestarts),
               1,
               "counted by the stack");
    check(station.until([&] { return joinCount() == 2 && station.driver->ready(); }, 10s),
          "and the station joins again");
}

// A link that stays deaf is restarted for ever, more and more rarely (Net/LinkSilence.hpp): each verdict without a
// frame in between doubles the window, to 8 x 30 s. Between two verdicts the DHCP client's silence makes the
// association anew (NetStack::dhcpSilence; its window doubles to 8 x 30 s as well, and ends before the three probes
// that follow the silent-link window) - the window goes on across that new association. Started again at each one,
// it never reached its verdict once both windows were at 8 x: no restart after the third, in 1000 s.
void testALinkThatStaysDeafIsRestartedForEver() {
    std::printf("  a link that stays deaf\n");
    clearAll();
    Station station;
    joinAndBind(station);   // every join is answered (clearAll)
    auto socket = station.driver->openUdp(5000);
    check(static_cast<bool>(socket), "a socket");
    auto answered                        = false;
    station.serves                       = false;
    std::array<std::byte, 4> const words = {};
    std::vector<long>              verdicts;   // ms from the start, each silent-link verdict
    auto const                     start = Clock::current;
    while(Clock::current - start < 1000s) {
        (void)socket.sendTo({IpAddr{Ipv4Address{"192.0.2.1"}}, 9}, words);
        answered = answered || answerTheServersArp();
        station.run(500ms);
        if(station.driver->host.stats.linkSilentRestarts > verdicts.size()) {
            verdicts.push_back(millis(Clock::current - start));
        }
    }
    check(answered, "the neighbour was resolved");
    check(station.driver->health().dhcpSilenceRejoins >= 4,
          "the DHCP client's silence made the association anew between the verdicts ("
            + std::to_string(station.driver->health().dhcpSilenceRejoins) + ")");
    check(verdicts.size() >= 6,
          "a verdict, and the chip restarted, again and again (" + std::to_string(verdicts.size())
            + " in 1000 s)");
    // After the third verdict the window is 8 x 30 s: each further verdict that much after the one before, its three
    // probes 1 s apart and the chip's bring-up on top - not sooner (the doubling), and not later (the window ran on
    // across the association the DHCP client's silence made anew).
    for(std::size_t i = 3; i < verdicts.size(); ++i) {
        auto const gap = verdicts[i] - verdicts[i - 1];
        check(gap >= 240'000 && gap < 250'000,
              "verdict " + std::to_string(i + 1) + " 8 x 30 s and the probes after the one before ("
                + std::to_string(gap) + " ms)");
    }
    checkEqual(Chip::powerUps,
               static_cast<long>(verdicts.size()) + 1,
               "each verdict one restart of the chip");
}

void testARoam() {
    std::printf("  a roam\n");
    clearAll();
    Station station;
    joinAndBind(station);
    station.run(3s);   // what a fresh lease announces is out
    auto const before        = Firmware::sent.size();
    auto const announcements = [&] {
        std::vector<Clock::time_point> out;
        for(auto i = before; i < Firmware::sent.size(); ++i) {
            if(isAnnouncement(Firmware::sent[i].ethernet)) { out.push_back(Firmware::sent[i].at); }
        }
        return out;
    };
    std::array<std::uint8_t, 6> const other{0x02, 0, 0, 0, 0, 0xbb};
    Firmware::report({.type = 32});
    Firmware::report({.type = 9, .address = other});
    Firmware::report({.type = 125, .address = other});
    station.run(50ms);
    checkEqual(static_cast<long>(announcements().size()), 0, "nothing before the keys are in");
    auto const keys = Clock::current;
    Firmware::report(keyed);
    station.run(5s);
    auto const seen = announcements();
    checkEqual(static_cast<long>(seen.size()), 2, "announced twice");
    if(seen.size() == 2) {
        check(millis(seen[0] - keys) < 20, "at once");
        auto const gap = millis(seen[1] - seen[0]);
        check(gap >= 1990 && gap < 2050, "and 2 s later (" + std::to_string(gap) + ")");
    }
    checkEqual(station.driver->health().roams, 1, "counted");
    checkEqual(joinCount(), 1, "without a join");
    check(station.driver->ready(), "the link stands");
}

// ----- the access point ------------------------------------------------------------------------------------------

using Address = std::array<std::uint8_t, 16>;

constexpr std::array<std::uint8_t, 6> clientMac{0x02, 0, 0, 0, 0, 0xcc};
constexpr Address apGlobal{0x20, 0x01, 0x0d, 0xb8, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1};
constexpr Address clientGlobal{0x20, 0x01, 0x0d, 0xb8, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x99};
constexpr Address apLinkLocal{0xfe, 0x80, 0, 0, 0, 0, 0, 0, 0x00, 0, 0, 0xff, 0xfe, 0, 0x43, 0x01};
constexpr Address clientLinkLocal{0xfe, 0x80, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x99};

// An ICMPv6 message in its IPv6 packet and Ethernet frame, hop limit 255.
Bytes icmpv6(std::array<std::uint8_t,
                        6> const& toMac,
             Address const&       from,
             Address const&       to,
             Firmware::Bytes      message) {
    Firmware::Bytes pseudo;
    append(pseudo, from);
    append(pseudo, to);
    Firmware::be32(pseudo, static_cast<std::uint32_t>(message.size()));
    Firmware::be32(pseudo, 58);
    auto const sum = checksumOf(sumOf(message, sumOf(pseudo)));
    message[2]     = static_cast<std::uint8_t>(sum >> 8U);
    message[3]     = static_cast<std::uint8_t>(sum);
    Firmware::Bytes frame;
    append(frame, toMac);
    append(frame, clientMac);
    frame.insert(frame.end(), {0x86, 0xdd, 0x60, 0, 0, 0});
    Firmware::be16(frame, static_cast<std::uint32_t>(message.size()));
    frame.insert(frame.end(), {58, 255});
    append(frame, from);
    append(frame, to);
    frame.insert(frame.end(), message.begin(), message.end());
    return asBytes(frame);
}

Firmware::Bytes const* sentIcmpv6(std::size_t  from,
                                  std::uint8_t type) {
    for(auto i = from; i < Firmware::sent.size(); ++i) {
        auto const& frame = Firmware::sent[i];
        if(be16At(frame.ethernet, 12) == 0x86dd && at(frame.ethernet, 20) == 58
           && at(frame.ethernet, 54) == type && frame.interface == 1)
        {
            return &frame.ethernet;
        }
    }
    return nullptr;
}

// A station of the access point asks for an address of it (RFC 4861 7.2.2, to its solicited-node group) and pings it.
void pingTheAccessPoint(Station&           station,
                        std::string const& which,
                        Address const&     from,
                        Address const&     to) {
    auto const      before = Firmware::sent.size();
    Address         group{0xff, 0x02, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0xff, to[13], to[14], to[15]};
    Firmware::Bytes solicit{135, 0, 0, 0, 0, 0, 0, 0};
    append(solicit, to);
    solicit.insert(solicit.end(), {1, 1});   // source link-layer address
    append(solicit, clientMac);
    Firmware::receive(icmpv6({0x33, 0x33, 0xff, to[13], to[14], to[15]}, from, group, solicit), 1);
    station.run(20ms);
    auto const* advert = sentIcmpv6(before, 136);
    check(advert != nullptr, which + ": the solicitation is answered");
    if(advert != nullptr) {
        check(std::equal(to.begin(), to.end(), advert->begin() + 62),
              which + ": for the address asked");
    }
    Firmware::receive(
      icmpv6(ownMac, from, to, {128, 0, 0, 0, 0x12, 0x34, 0, 1, 'p', 'i', 'n', 'g'}),
      1);
    station.run(20ms);
    auto const* reply = sentIcmpv6(before, 129);
    check(reply != nullptr, which + ": the ping is answered");
    if(reply != nullptr) {
        check(std::equal(to.begin(), to.end(), reply->begin() + 22),
              which + ": from the address pinged");
        check(std::equal(from.begin(), from.end(), reply->begin() + 38),
              which + ": to the station");
        check(std::equal(clientMac.begin(), clientMac.end(), reply->begin()),
              which + ": at its MAC address");
    }
}

void testAnAccessPointsAddresses() {
    std::printf("  an access point's own addresses\n");
    clearAll();
    Station station;
    check(station.driver
            ->startAp({.ssid       = "lab",
                       .passphrase = "a passphrase",
                       .ip         = Ipv4Address{"192.0.2.1"},
                       .subnet     = SubnetMask{Ipv4Address{"255.255.255.0"}},
                       .v6         = Ipv6Address{"2001:db8:7::1"}})
            .has_value(),
          "the configuration is taken");
    check(station.until([&] { return station.driver->ready(); }, 10s), "the access point is up");
    // As it comes up, not a second later with SLAAC's own report (the link-local address past its DAD).
    station.run(20ms);
    // RFC 2710 section 3: the report names the group behind its two 16-bit fields; it travels behind a hop-by-hop
    // header of 8 octets (router alert).
    Address const group{0xff, 0x02, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0xff, 0, 0, 1};
    check(std::ranges::any_of(
            Firmware::sent,
            [&](auto const& f) {
                return be16At(f.ethernet, 12) == 0x86dd && at(f.ethernet, 20) == 0
                    && at(f.ethernet, 62) == 131 && f.ethernet.size() >= 86
                    && std::equal(group.begin(), group.end(), f.ethernet.begin() + 70);
            }),
          "it reports the group its global address is solicited through");
    station.run(2s);
    pingTheAccessPoint(station, "link-local", clientLinkLocal, apLinkLocal);
    pingTheAccessPoint(station, "global", clientGlobal, apGlobal);
    station.run(60s);
    check(station.driver->ready(), "an access point nobody talks to stays up");
    checkEqual(Chip::powerUps, 1, "without a restart");
    check(station.asked.empty(), "and asks nobody for a lease");
    checkEqual(station.driver->health().dhcpSilenceRejoins,
               0,
               "nor joins anything for want of one");
}

// ----- what the chip answers ------------------------------------------------------------------------------------

long ioctlFailures(Station const& station) {
    return static_cast<long>(station.driver->health().ioctlFailures);
}

bool warned(std::string_view text) {
    return std::ranges::any_of(LogCapture::lines, [&](auto const& line) {
        return line.format.find(text) != std::string_view::npos;
    });
}

// ----- a chip that says nothing any more -----------------------------------------------------------------------

bool startAccessPoint(Station& station) {
    return station.driver
      ->startAp({.ssid       = "lab",
                 .passphrase = "a passphrase",
                 .ip         = Ipv4Address{"192.0.2.1"},
                 .subnet     = SubnetMask{Ipv4Address{"255.255.255.0"}},
                 .v6         = Ipv6Address{"2001:db8:7::1"}})
      .has_value();
}

// The reply to the join's trigger is lost: all of it is read while the trigger is still waited for, the old
// association's end and the new link after it.
void testTheOldAssociationsEndAheadOfALostReply() {
    std::printf("  the old association's end, and no reply to the trigger\n");
    clearAll();
    Firmware::joins = {goodJoin, lateJoin, goodJoin};
    Station station;
    joinAndBind(station);
    Firmware::lostReplies[Firmware::setSsid] = 1;
    Firmware::report(deauthenticated);
    check(station.until([&] { return joinCount() == 2; }, 3s), "the station joins again");
    station.run(10s);
    check(station.driver->ready(), "the link is up");
    checkEqual(joinCount(), 2, "by that one join");
    checkEqual(station.driver->health().linkLosses, 1, "and one loss is counted");
}

// The same reports for a network left on purpose: nothing was lost.
void testANetworkLeftOnPurposeIsNoLoss() {
    std::printf("  a network left on purpose\n");
    clearAll();
    Firmware::joins = {goodJoin, lateJoin, goodJoin};
    Station station;
    joinAndBind(station);
    check(station.driver->connect("work", "its own phrase").has_value(), "another network");
    check(station.until([&] { return joinCount() == 2 && station.driver->ready(); }, 5s),
          "the station is on it");
    station.run(1s);
    checkEqual(joinCount(), 2, "by one join");
    checkEqual(station.driver->health().linkLosses, 0, "no loss counted");
    check(!warned("cyw43: connection lost"), "and none said");
}

// The end the chip reports ahead of its reply to disconnect(), as it may ahead of any: of the network left.
void testTheEndThatDisconnectAskedForIsNoLoss() {
    std::printf("  the end reported ahead of disconnect()'s reply\n");
    clearAll();
    Station station;
    joinAndBind(station);
    LogCapture::lines.clear();
    Firmware::beforeNextReply = {disassociated, linkDown};
    station.driver->disconnect();
    station.run(1s);
    check(Firmware::beforeNextReply.empty() && !station.driver->ready(), "off the network");
    check(warned("cyw43: off the network left") && warned("cyw43: link down on the network left"),
          "both reports read");
    check(!warned("cyw43: deauth/disassoc") && !warned("cyw43: connection lost"),
          "and no error said");
    checkEqual(station.driver->health().linkLosses, 0, "no loss counted");
    joinAndBind(station);
    checkEqual(station.driver->health().linkLosses, 0, "nor by the next join");
}

// All events of one pass are read before a complete join becomes a running link: a loss right behind the keys is met
// there, and is one.
void testALossInThePassThatCompletesTheJoin() {
    std::printf("  a loss in the pass that completes the join\n");
    clearAll();
    auto lost = goodJoin;
    lost.push_back(deauthenticated);
    Firmware::joins = {lost, goodJoin};
    Station station;
    check(station.driver->connect("home", "a passphrase").has_value(), "the credentials are taken");
    check(station.until([&] { return joinCount() == 2 && station.driver->ready(); }, 5s),
          "the station joins again and is up");
    station.run(1s);
    checkEqual(joinCount(), 2, "by one more join");
    checkEqual(station.driver->health().linkLosses, 1, "one loss counted");
    checkEqual(station.driver->health().joinRetryCount, 0, "and no join that failed");
}

bool askForAnotherNetwork(Station& station) {
    return station.driver->connect("work", "its own phrase").has_value();
}

// A loss read while the station is about to leave anyway - for another network, for the other role - is one all the
// same, up to the last pass before it goes.
void testALossJustBeforeTheStationLeaves() {
    struct Leaving {
        char const* what;
        bool (*ask)(Station&);
    };

    static constexpr std::array leaves{
      Leaving{        "another network", askForAnotherNetwork},
      Leaving{"the access point's role",     startAccessPoint}
    };
    std::printf("  a loss just before the station leaves\n");
    for(auto const& leave : leaves) {
        for(auto const ahead : {5000us, 1000us, 400us, 200us}) {
            clearAll();
            Station station;
            joinAndBind(station);
            auto const asked = Clock::current;
            auto const what  = std::string{" ("} + leave.what + ", " + std::to_string(ahead.count())
                             + " us before)";
            check(leave.ask(station), "asked for" + what);
            while(Clock::current - asked < 300ms - ahead) {
                station.pass();
                Clock::advance(200us);
            }
            check(station.driver->ready(), "the station has not left yet" + what);
            Firmware::report(linkDown);
            station.run(5s);
            checkEqual(station.driver->health().linkLosses, 1, "the loss is counted, once" + what);
            check(station.driver->ready(), "and what was asked for is up" + what);
        }
    }
}

// The same before a restart: the transmit bound runs out in the pass that reads the loss, or soon after it.
void testALossJustBeforeARestart() {
    std::printf("  a loss just before a restart\n");
    // Joined, then without credit; the loss is reported `lossAt` after that. How long until the pass began that
    // restarted the chip (the clock moves within a pass).
    auto const withheld
      = [](Station& station, std::optional<Clock::duration> lossAt) -> Clock::duration {
        joinAndBind(station);
        Firmware::grantsCredit = false;
        auto const begun       = Clock::current;
        for(int i = 0; i < 12; ++i) {
            station.driver->stack.announcePresence(Clock::now());
            station.run(5ms);
        }
        while(Clock::current - begun < 5s) {
            auto const at = Clock::current - begun;
            if(lossAt && at >= *lossAt) {
                Firmware::report(linkDown);
                lossAt.reset();
            }
            station.pass();
            if(station.driver->health().chipRestarts != 0) { return at; }
            Clock::advance(200us);
        }
        return 5s;
    };
    clearAll();
    Clock::duration restarted{};
    {
        Station station;
        restarted = withheld(station, std::nullopt);
        checkEqual(station.driver->health().chipRestarts,
                   1,
                   "the transmit bound restarts the chip");
        checkEqual(station.driver->health().linkLosses, 0, "which is no loss of the link");
    }
    for(auto const ahead : {1000us, 400us, 200us, 0us}) {
        clearAll();
        Station station;
        (void)withheld(station, restarted - ahead);
        Firmware::grantsCredit = true;
        station.run(8s);
        checkEqual(station.driver->health().linkLosses,
                   1,
                   "a loss " + std::to_string(ahead.count()) + " us before it is counted, once");
        check(station.driver->ready(), "and the station is up again");
    }
}

// A client that leaves the access point: the access point serves on.
void testAClientLeavesTheAccessPoint() {
    std::printf("  a client leaves the access point\n");
    clearAll();
    Station station;
    check(startAccessPoint(station), "an access point");
    check(station.until([&] { return station.driver->ready(); }, 5s), "it serves");
    for(auto const* which : {"the first", "the second"}) {
        Firmware::report(clientLeft);
        station.run(1s);
        check(station.driver->ready(), std::string{"and serves on after "} + which);
        checkEqual(station.driver->health().linkLosses,
                   0,
                   std::string{"no loss counted for "} + which);
    }
    checkEqual(station.driver->health().chipRestarts, 0, "and nothing restarted");
    // The station that comes after the access point has nothing left over from it either.
    joinAndBind(station);
    station.run(1s);
    check(station.driver->ready(), "a station again, on its network");
    checkEqual(joinCount(), 1, "by one join");
    checkEqual(station.driver->health().linkLosses, 0, "and no loss");
}

// How often the chip was asked its address: once while it is brought up, then when it says nothing.
long questions() {
    return static_cast<long>(std::ranges::count_if(Firmware::requests, [](auto const& request) {
        return Firmware::varName(request) == "cur_etheraddr";
    }));
}

// Restarted `times` times for its silence and for nothing else, and never more than two unanswered questions (half a
// second each) in one pass of the loop.
void restartedForItsSilence(Station const&     station,
                            long               times,
                            std::string const& when) {
    auto const health = station.driver->health();
    checkEqual(health.silentRestarts, times, when + ": restarted for its silence");
    checkEqual(health.chipRestarts, times, when + ": and for nothing else");
    check(station.longestPass < 1100ms,
          when + ": the loop came round (" + std::to_string(millis(station.longestPass)) + " ms)");
}

// The reply to SET_SSID is the last thing it says. The join looks like one to a network that is not there.
void testAChipThatFallsSilentAtItsFirstJoin() {
    std::printf("  a chip that falls silent at its first join\n");
    clearAll();
    Firmware::silentJoins = 1;
    Station station;
    check(station.driver->connect("home", "a passphrase").has_value(), "the credentials are taken");
    check(station.until([] { return joinCount() == 1; }, 5s), "the join is asked for");
    auto const asked = Clock::current;
    check(station.until([] { return Chip::powerOffAt.size() == 1; }, 10s), "the chip is restarted");
    auto const after = millis(Clock::current - asked);
    check(after >= 3000 && after < 3100, "3 s later (" + std::to_string(after) + ")");
    check(warned("the chip answers nothing"), "which is said");
    check(station.until([&] { return station.driver->ready(); }, 2s), "and the station joins");
    checkEqual(joinCount(), 2, "with its second SET_SSID");
    checkEqual(station.driver->health().joinRetryCount, 0, "no join failed: none was made");
    restartedForItsSilence(station, 1, "silent at the first join");
}

// The chip boots every time and falls silent at every join: restarted for as long as it takes, each time off longer
// than the one before, to 10 s.
void testAChipThatFallsSilentAtEveryJoin() {
    std::printf("  a chip that falls silent at every join\n");
    clearAll();
    Firmware::silentJoins = 1000;
    Station station;
    check(station.driver->connect("home", "a passphrase").has_value(), "the credentials are taken");
    station.run(180s);
    std::vector<long> off;
    for(std::size_t i = 0; i < Chip::powerOffAt.size() && i + 1 < Chip::powerOnAt.size(); ++i) {
        off.push_back(millis(Chip::powerOnAt[i + 1] - Chip::powerOffAt[i]));
    }
    std::array<long, 9> constexpr want{20, 200, 400, 800, 1600, 3200, 6400, 10'000, 10'000};
    check(off.size() > want.size(),
          "restarted again and again (" + std::to_string(off.size()) + ")");
    for(std::size_t i = 0; i < want.size() && i < off.size(); ++i) {
        check(off[i] >= want[i] && off[i] <= want[i] + 1,
              "restart " + std::to_string(i + 1) + ": off for " + std::to_string(want[i]) + " ms ("
                + std::to_string(off[i]) + ")");
    }
    check(!off.empty() && off.back() <= 10'001, "and never longer than 10 s");
    restartedForItsSilence(station, station.driver->health().chipRestarts, "silent at every join");
    Firmware::silentJoins = 0;
    check(station.until([&] { return station.driver->ready(); }, 20s),
          "the station joins when the chip is well again");
}

// In the middle of the configuration: the two settings after it are waited for, the ten behind them are not.
void testAChipThatFallsSilentInItsConfiguration() {
    std::printf("  a chip that falls silent in its configuration\n");
    clearAll();
    Station station;
    check(station.until(
            [] {
                return !Firmware::requests.empty()
                    && Firmware::varName(Firmware::requests.back()) == "country";
            },
            5s),
          "the country is set");
    Firmware::fallSilent();
    auto const silent = Clock::current;
    check(station.until([] { return Chip::powerOffAt.size() == 1; }, 10s), "the chip is restarted");
    auto const after = millis(Clock::current - silent);
    check(after >= 1000 && after < 1100, "a second later (" + std::to_string(after) + ")");
    restartedForItsSilence(station, 1, "silent in its configuration");
    check(station.driver->connect("home", "a passphrase").has_value(), "the credentials are taken");
    check(station.until([&] { return station.driver->ready(); }, 5s), "and the station joins");
}

// On a network, with nothing to send: nobody waits for credit, and the silent-link watch takes half a minute.
void testAChipThatFallsSilentOnAQuietNetwork() {
    std::printf("  a chip that falls silent on a network\n");
    clearAll();
    Station station;
    joinAndSettle(station);
    auto const before = questions();
    station.run(10s);
    checkEqual(station.driver->health().chipRestarts, 0, "a quiet network alone restarts nothing");
    auto const asked = questions() - before;
    check(asked >= 3 && asked <= 5, "the chip is asked every 2 s (" + std::to_string(asked) + ")");
    Firmware::fallSilent();
    auto const silent = Clock::current;
    check(station.until([] { return Chip::powerOffAt.size() == 1; }, 10s), "the chip is restarted");
    auto const after = millis(Clock::current - silent);
    check(after < 3100, "within 3 s (" + std::to_string(after) + ")");
    check(station.until([&] { return station.driver->ready(); }, 5s), "the station joins again");
    check(station.bound(), "with the address it had");
    restartedForItsSilence(station, 1, "silent on a network");
}

// A chip without power takes no frame either: the question cannot be sent, nor the lamp's setting, and the attempts use
// up the credit. Then it is the bound for a chip without credit that answers.
void testAChipThatLosesItsPower() {
    for(bool const lamp : {false, true}) {
        std::string const when = lamp ? "without power, the lamp changing" : "without power";
        std::printf("  a chip %s\n", when.c_str());
        clearAll();
        (void)UcLogShim::taken("cyw43: ioctl send stalled");   // what the cases before said
        Station station;
        joinAndSettle(station);
        Firmware::losePower();
        station.driver->led(lamp);
        auto const lost = Clock::current;
        check(station.until([] { return Chip::powerOffAt.size() == 1; }, 10s),
              when + ": the chip is restarted");
        auto const after = millis(Clock::current - lost);
        check(after < 4100, when + ": within 4 s (" + std::to_string(after) + ")");
        check(UcLogShim::taken("cyw43: F2 not ready") > 0, when + ": it was tried");
        checkEqual(static_cast<long>(UcLogShim::taken("cyw43: ioctl send stalled")),
                   lamp ? 0 : 1,
                   when + ": a question was given up where the lamp had left credit for one");
        check(station.until([&] { return station.driver->ready(); }, 5s),
              when + ": the station joins again");
        restartedForItsSilence(station, 1, when);
    }
}

// It loses its power while the station still has something to say: what IPv6 sends of itself comes up to a second
// after the link (Slaac), and nothing has told the stack yet. The frames wait for a chip that cannot be woken, and the
// transmit bound or the silence's ends it, whichever is first: one restart, as soon as with a quiet station.
void testAChipThatLosesItsPowerBeforeAFrame() {
    std::printf("  a chip without power, and a frame for it\n");
    clearAll();
    Station station;
    joinAndBind(station);
    station.run(100ms);
    Firmware::losePower();
    auto const lost = Clock::current;
    check(station.until([] { return Chip::powerOffAt.size() == 1; }, 10s), "the chip is restarted");
    auto const after = millis(Clock::current - lost);
    check(after < 4100, "within 4 s (" + std::to_string(after) + ")");
    check(station.until([&] { return station.driver->ready(); }, 5s), "the station joins again");
    checkEqual(station.driver->health().chipRestarts, 1, "restarted once");
    station.run(20s);
    check(station.driver->ready() && station.driver->health().chipRestarts == 1, "and it stays");
    // What the driver says of a chip that takes nothing.
    for(auto const line :
        {"cyw43: kso set {} failed", "cyw43: F2 not ready", "cyw43: ioctl send stalled"})
    {
        (void)UcLogShim::taken(line);
    }
}

// With traffic the credit runs out, and the transmit bound is the first to answer.
void testAChipThatFallsSilentUnderTraffic() {
    std::printf("  a chip that falls silent under traffic\n");
    clearAll();
    Station station;
    joinAndBind(station);
    Firmware::fallSilent();
    auto const silent = Clock::current;
    while(Chip::powerOffAt.empty() && Clock::current - silent < 10s) {
        station.driver->stack.announcePresence(Clock::now());
        station.run(5ms);
    }
    auto const after = millis(Clock::current - silent);
    check(after >= 2000 && after < 3100, "restarted within 3 s (" + std::to_string(after) + ")");
    checkEqual(station.driver->health().chipRestarts, 1, "once");
    check(station.until([&] { return station.driver->ready(); }, 5s), "the station joins again");
    check(station.longestPass < 1100ms, "and the loop came round all the time");
}

// An access point nobody is on is silent by nature, so no other watch looks at it: its chip is asked.
void testAnAccessPointWhoseChipFallsSilent() {
    std::printf("  an access point whose chip falls silent\n");
    clearAll();
    Station station;
    check(startAccessPoint(station), "the configuration is taken");
    check(station.until([&] { return station.driver->ready(); }, 10s), "it serves");
    station.run(20s);
    checkEqual(station.driver->health().chipRestarts, 0, "with nobody on it, for as long as it is");
    Firmware::fallSilent();
    auto const silent = Clock::current;
    check(station.until([] { return Chip::powerOffAt.size() == 1; }, 10s), "the chip is restarted");
    auto const after = millis(Clock::current - silent);
    check(after < 3100, "within 3 s (" + std::to_string(after) + ")");
    check(station.until([&] { return station.driver->ready(); }, 5s), "and it serves again");
    restartedForItsSilence(station, 1, "silent as an access point");
}

// No credit, no question: a chip that grants none and says nothing is restarted after the transmit bound more.
void testASilentChipThatCannotBeAsked() {
    std::printf("  a silent chip that grants no credit\n");
    clearAll();
    Station station;
    rejoinWithoutCredit(station);
    checkEqual(station.driver->health().chipRestarts, 0, "3 s without a word are none too many");
    clearAll();
    Firmware::creditWindow = 1;
    Firmware::joins        = {goodJoin, {}};
    Station again;
    joinAndBind(again);
    again.run(3s);
    Firmware::creditWindow = 0;
    Firmware::report(linkDown);
    check(again.until([] { return joinCount() == 2; }, 1s), "the station joins again");
    auto const last = Clock::current;
    check(again.until([] { return Chip::powerOffAt.size() == 1; }, 10s), "the chip is restarted");
    auto const after = millis(Clock::current - last);
    check(after >= 4000 && after < 4100, "after 4 s (" + std::to_string(after) + ")");
    restartedForItsSilence(again, 1, "silent without credit");
}

// One reply that is lost is no silence: the next question is answered.
void testOneLostReplyRestartsNothing() {
    std::printf("  one lost reply\n");
    clearAll();
    Firmware::lostReplies = {
      {setWsec, 1}
    };
    Station station;
    joinAndBind(station);
    checkEqual(station.driver->health().ioctlTimeouts, 1, "one of the preparation");
    Firmware::lostReplies = {
      {Firmware::getVar, 1}
    };
    station.run(10s);
    checkEqual(station.driver->health().ioctlTimeouts, 2, "and one of a quiet link's questions");
    check(station.driver->ready(), "the station is on its network");
    checkEqual(joinCount(), 1, "with the one join");
    checkEqual(station.driver->health().chipRestarts, 0, "and nothing was restarted");
}

// The network says nothing, the chip answers: that is a network that is not there, and the attempt has its 8 s.
void testANetworkThatSaysNothingIsNoSilentChip() {
    std::printf("  a join nothing comes of, on a chip that answers\n");
    clearAll();
    Firmware::joins = {{}};
    Station station;
    check(station.driver->connect("home", "a passphrase").has_value(), "the credentials are taken");
    check(station.until([] { return Chip::powerUps == 2; }, 70s), "the chip is restarted");
    checkEqual(joinCount(), 6, "after six attempts");
    check(station.until([] { return Chip::powerUps == 3; }, 70s), "and again");
    checkEqual(joinCount(), 12, "after six more");
    checkEqual(station.driver->health().joinFailures, 2, "both for them");
    checkEqual(station.driver->health().silentRestarts, 0, "and not for a silence");
    checkEqual(station.driver->health().ioctlTimeouts, 0, "every question was answered");
}

// The firmware takes some settings only while its interface is down and comes out of its start with it up: the
// driver puts it down first, and none of the three is answered BCME_NOTDOWN.
void testTheDownOnlySettingsAreMadeWhileTheInterfaceIsDown() {
    std::printf("  the down-only settings\n");
    clearAll();
    Station station;
    join(station);
    for(auto const name : Firmware::downOnly) {
        check(std::ranges::any_of(Firmware::requests,
                                  [&](auto const& r) { return Firmware::varName(r) == name; }),
              std::string{"\""} + std::string{name} + "\" is set");
    }
    checkEqual(static_cast<long>(Firmware::refused.size()), 0, "and none refused");
    checkEqual(ioctlFailures(station), 0, "no failure counted");
}

// One refusal is one failure: the counter's row says "the chip answered an ioctl/iovar with an error".
void testARefusedSettingIsCountedOnce() {
    std::printf("  a refused setting\n");
    clearAll();
    Firmware::iovarStatus = {
      {"ampdu_mpdu", Firmware::bcmeUnsupported}
    };
    Station station;
    joinAndBind(station);
    checkEqual(static_cast<long>(Firmware::refused.size()), 1, "the chip refused one");
    checkEqual(ioctlFailures(station), 1, "counted once");
    check(warned("rejected"), "and named");
    checkEqual(station.driver->health().chipRestarts, 0, "nothing restarted for it");
}

// A SET_SSID the chip refuses starts no join, so no event ends the wait for one: the attempt has failed then.
void testARefusedJoinTriggerIsTriedAgain() {
    std::printf("  a refused join trigger\n");
    clearAll();
    Firmware::replyStatus = {
      {Firmware::setSsid, Firmware::bcmeError}
    };
    Station station;
    check(station.driver->connect("home", "a passphrase").has_value(), "the credentials are taken");
    check(station.until([] { return joinCount() == 2; }, 15s), "the join is tried again");
    if(joinCount() == 2) {
        auto const gap
          = millis(requestsOf(Firmware::setSsid)[1]->at - requestsOf(Firmware::setSsid)[0]->at);
        check(gap >= 1000 && gap < 1100,
              "a second after the refusal (" + std::to_string(gap) + ")");
    }
    check(warned("join trigger"), "the refusal is named");
    checkEqual(ioctlFailures(station), 2, "each refusal counted once");
    Firmware::replyStatus.clear();
    check(station.until([&] { return station.driver->ready(); }, 10s),
          "and the station joins when it is taken");
    checkEqual(station.driver->health().chipRestarts, 0, "without a restart");
}

// A SET_SSID whose answer is lost may have started a join: the chip reports it when it is made - here half a second
// after the driver gave up waiting for the answer - and the driver waits for that, not for its next attempt.
void testALostJoinTriggerReplyLeavesTheJoinToTheChip() {
    std::printf("  a join trigger whose reply is lost\n");
    clearAll();
    Firmware::joins       = {{}};
    Firmware::lostReplies = {
      {Firmware::setSsid, 1}
    };
    Station station;
    check(station.driver->connect("home", "a passphrase").has_value(), "the credentials are taken");
    check(station.until([] { return joinCount() == 1; }, 5s), "the join is asked for");
    station.run(500ms);
    for(auto const& event : goodJoin) { Firmware::report(event); }
    check(station.until([&] { return station.driver->ready(); }, 5s), "the station joins");
    checkEqual(joinCount(), 1, "one SET_SSID");
    checkEqual(station.driver->health().ioctlTimeouts, 1, "the lost reply counted as a timeout");
    checkEqual(ioctlFailures(station), 0, "not as a refusal");
    checkEqual(station.driver->health().joinRetryCount, 0, "and no retry");
}

// The BSS-up answer is the one that says whether the access point exists: refused, the chip is restarted.
void testARefusedAccessPointIsRestarted() {
    std::printf("  a refused access point\n");
    clearAll();
    Firmware::iovarStatus = {
      {"bss", Firmware::bcmeError}
    };
    Station station;
    check(station.driver
            ->startAp({.ssid       = "lab",
                       .passphrase = "a passphrase",
                       .ip         = Ipv4Address{"192.0.2.1"},
                       .subnet     = SubnetMask{Ipv4Address{"255.255.255.0"}},
                       .v6         = Ipv6Address{"2001:db8:7::1"}})
            .has_value(),
          "the configuration is taken");
    check(station.until([] { return Chip::powerUps == 2; }, 10s), "the chip is restarted");
    check(!station.driver->ready(), "and the access point is not reported up");
    check(station.driver->health().apStartFailures >= 1, "counted");
    Firmware::iovarStatus.clear();
    check(station.until([&] { return station.driver->ready(); }, 20s),
          "it comes up when the chip takes it");
}

// The authentication exchange timed out: the chip tries again by itself - authenticated about 7 ms later, keyed
// some 60 ms after that, as on the part - and the driver waits for that.
void testAnAuthenticationThatTimedOutWaitsForTheChip() {
    std::printf("  an authentication that timed out\n");
    clearAll();
    Firmware::joins = {{authTimedOut}};
    Station station;
    check(station.driver->connect("home", "a passphrase").has_value(), "the credentials are taken");
    check(station.until([] { return joinCount() == 1; }, 5s), "the join is asked for");
    station.run(7ms);
    Firmware::report(authenticated);
    Firmware::report(linkUp);
    station.run(60ms);
    Firmware::report(keyed);
    Firmware::report(ssidSet);
    check(station.until([&] { return station.driver->ready(); }, 5s), "the station joins");
    checkEqual(joinCount(), 1, "one SET_SSID");
    checkEqual(station.driver->health().joinRetryCount, 0, "no retry");
}

// A refused authentication is a wrong passphrase: that does not get better by being asked again soon.
void testARefusedAuthenticationBacksOff() {
    std::printf("  a refused authentication\n");
    clearAll();
    Firmware::joins = {{authRefused}, goodJoin};
    Station station;
    check(station.driver->connect("home", "a passphrase").has_value(), "the credentials are taken");
    check(station.until([&] { return station.driver->ready(); }, 15s), "the station joins");
    checkEqual(joinCount(), 2, "the second attempt");
    if(joinCount() == 2) {
        auto const gap
          = millis(requestsOf(Firmware::setSsid)[1]->at - requestsOf(Firmware::setSsid)[0]->at);
        check(gap >= 10'000 && gap < 10'100, "10 s after the first (" + std::to_string(gap) + ")");
    }
    checkEqual(station.driver->health().joinRetryCount, 1, "one retry");
}

// ----- the join before this one ----------------------------------------------------------------------------------

std::vector<Clock::time_point> timesOf(std::uint32_t command) {
    std::vector<Clock::time_point> out;
    for(auto const* request : requestsOf(command)) { out.push_back(request->at); }
    return out;
}

long leaveCount() { return static_cast<long>(requestsOf(Firmware::leave).size()); }

// From the last request to leave to the last join, in milliseconds; negative when the join came first.
long leftBefore() {
    auto const leaves = timesOf(Firmware::leave);
    auto const joins  = timesOf(Firmware::setSsid);
    if(leaves.empty() || joins.empty()) { return -1; }
    return joins.back() >= leaves.back() ? millis(joins.back() - leaves.back()) : -1;
}

// The network the station is on, given again: the chip aborts a join on top of an association, so that one ends first.
void testTheAssociationIsLeftBeforeTheNextJoin() {
    std::printf("  the same network again while on it\n");
    for(auto const takes : {0ms, 120ms}) {
        auto const what = " (the chip takes " + std::to_string(takes.count()) + " ms to leave)";
        clearAll();
        Firmware::abortsOnAnAssociation = true;
        Firmware::leaveTakes            = takes;
        Station station;
        joinAndBind(station);
        checkEqual(leaveCount(), 0, "the first join has nothing to leave" + what);
        auto const asked = Clock::current;
        check(station.driver->connect("home", "a passphrase").has_value(), "asked for" + what);
        check(station.until([&] { return joinCount() == 2 && station.driver->ready(); }, 5s),
              "the station is back" + what);
        check(millis(Clock::current - asked) < 600,
              "at once (" + std::to_string(millis(Clock::current - asked)) + ")" + what);
        checkEqual(leaveCount(), 1, "the association was left" + what);
        check(leftBefore() >= takes.count() && leftBefore() < takes.count() + 20,
              "and the join given when the chip had said so (" + std::to_string(leftBefore()) + ")"
                + what);
        station.run(20s);
        checkEqual(joinCount(), 2, "one join" + what);
        check(station.driver->ready() && station.bound(), "which stands, with the address" + what);
        auto const h = station.driver->health();
        checkEqual(h.joinRetryCount + h.chipRestarts + h.linkLosses + h.ioctlFailures,
                   0,
                   "no retry, no restart, no loss" + what);
        check(!warned("cyw43: auth "), "and no authentication that went wrong" + what);
    }
}

// The driver's own reasons to join again: keys that timed out on a link that is up (left), a link that ended (not).
void testOnlyAnAssociationThatStandsIsLeft() {
    std::printf("  a rejoin of the driver's own\n");
    {
        clearAll();
        Firmware::abortsOnAnAssociation = true;
        Station station;
        joinAndBind(station);
        Firmware::report(keysTimedOut);
        check(station.until([&] { return joinCount() == 2 && station.driver->ready(); }, 5s),
              "keys that timed out: back");
        checkEqual(leaveCount(), 1, "the association that stood was left");
        checkEqual(station.driver->health().linkLosses, 0, "and is no loss");
        checkEqual(station.driver->health().joinRetryCount, 0, "nor a retry");
    }
    for(auto const& end : {linkDown, deauthenticated}) {
        clearAll();
        Station station;
        joinAndBind(station);
        Firmware::report(end);
        check(station.until([&] { return joinCount() == 2 && station.driver->ready(); }, 5s),
              "a link that ended: back");
        checkEqual(leaveCount(), 0, "there was nothing to leave");
    }
}

// The chip never says that it left: the join waits half a second for that, and a retry is not later for it.
void testALeaveTheChipSaysNothingAbout() {
    std::printf("  a chip that does not say that it left\n");
    clearAll();
    Firmware::saysItLeft = false;
    Station station;
    joinAndBind(station);
    check(station.driver->connect("home", "a passphrase").has_value(), "asked for");
    check(station.until([&] { return joinCount() == 2 && station.driver->ready(); }, 5s),
          "the station is back");
    check(leftBefore() >= 500 && leftBefore() < 520,
          "half a second after it was told to leave (" + std::to_string(leftBefore()) + ")");
    clearAll();
    Firmware::saysItLeft = false;
    Firmware::joins      = {{noNetwork}, goodJoin};
    Station other;
    join(other);
    auto const joins = timesOf(Firmware::setSsid);
    check(joins.size() == 2 && millis(joins[1] - joins[0]) >= 1000
            && millis(joins[1] - joins[0]) < 1100,
          "a retry comes a second after the attempt that failed");
    checkEqual(leaveCount(), 1, "which was left");
}

// Refused, there is nothing to leave: no report will come, and none is waited for. Its reply lost, the report decides.
void testALeaveThatIsRefusedOrUnanswered() {
    std::printf("  a leave refused, and one whose reply is lost\n");
    clearAll();
    Station station;
    joinAndBind(station);
    Firmware::replyStatus[Firmware::leave] = Firmware::bcmeError;
    check(station.driver->connect("home", "a passphrase").has_value(), "asked for");
    check(station.until([&] { return joinCount() == 2; }, 5s), "refused: joined all the same");
    check(leftBefore() >= 0 && leftBefore() < 20,
          "without a wait (" + std::to_string(leftBefore()) + ")");
    clearAll();
    Station other;
    joinAndBind(other);
    Firmware::lostReplies[Firmware::leave] = 1;
    check(other.driver->connect("home", "a passphrase").has_value(), "asked for");
    check(other.until([&] { return joinCount() == 2 && other.driver->ready(); }, 5s),
          "no reply: the station is back");
    check(leftBefore() < 520,
          "by the chip's report, not a wait behind the reply's (" + std::to_string(leftBefore())
            + ")");
}

// connect() during an attempt, disconnect() and connect() in one breath, and connect() and disconnect().
void testAnAttemptIsLeftForAnotherNetwork() {
    std::printf("  another network asked for during an attempt\n");
    {
        clearAll();
        Firmware::joins = {
          {authenticated, linkUp},
          goodJoin
        };
        Firmware::leaveTakes = 50ms;
        Station station;
        check(station.driver->connect("home", "a passphrase").has_value(),
              "the credentials are taken");
        check(station.until([] { return joinCount() == 1; }, 5s), "an attempt is under way");
        station.run(100ms);
        check(station.driver->connect("work", "its own phrase").has_value(), "another network");
        check(station.until([&] { return station.driver->ready(); }, 1s), "joined");
        check(leaveCount() == 1 && leftBefore() >= 50 && leftBefore() < 70,
              "when the attempt had been left (" + std::to_string(leftBefore()) + ")");
        station.run(1s);
        checkEqual(joinCount(), 2, "one join");
        checkEqual(station.driver->health().joinRetryCount, 0, "and no retry");
    }
    {
        clearAll();
        Firmware::leaveTakes = 50ms;
        Station station;
        joinAndBind(station);
        station.driver->disconnect();
        check(station.driver->connect("home", "a passphrase").has_value(), "off and on again");
        check(station.until([&] { return station.driver->ready(); }, 1s), "joined");
        check(leaveCount() == 1 && leftBefore() >= 50 && leftBefore() < 70,
              "one leave, and the join after it (" + std::to_string(leftBefore()) + ")");
    }
    {
        clearAll();
        Firmware::joins = {
          {authenticated, linkUp},
          goodJoin
        };
        Station station;
        check(station.driver->connect("home", "a passphrase").has_value(),
              "the credentials are taken");
        check(station.until([] { return joinCount() == 1; }, 5s), "an attempt is under way");
        station.run(100ms);
        check(station.driver->connect("work", "its own phrase").has_value(), "another network");
        station.driver->disconnect();
        station.run(2s);
        checkEqual(leaveCount(), 1, "disconnect() before that one began: the attempt is left");
        check(joinCount() == 1 && !station.driver->ready(), "and the station stays off");
    }
}

// A chip that was restarted holds nothing: its first join is given without a leave.
void testARestartedChipHasNothingToLeave() {
    std::printf("  the first join after a restart\n");
    clearAll();
    Firmware::joins = {{noNetwork}};
    Station station;
    check(station.driver->connect("home", "a passphrase").has_value(), "the credentials are taken");
    check(station.until([] { return Chip::powerUps == 2; }, 20s), "the chip is restarted");
    auto const before = leaveCount();
    checkEqual(before, 5, "each attempt was left before the next one");
    Firmware::joins = {goodJoin};
    check(station.until([&] { return station.driver->ready(); }, 10s), "and the station joins");
    checkEqual(leaveCount(), before, "with nothing to leave");
}

// ----- an authentication the chip aborts -------------------------------------------------------------------------

// It completes by itself 0.9 s later, as on the part: the attempt waits for that.
void testAnAbortedAuthenticationWaitsForTheChip() {
    std::printf("  an authentication the chip aborted, and completed\n");
    clearAll();
    Firmware::joins = {{authAborted}};
    Station station;
    check(station.driver->connect("home", "a passphrase").has_value(), "the credentials are taken");
    check(station.until([] { return joinCount() == 1; }, 5s), "the join is asked for");
    station.run(900ms);
    check(station.driver->lastJoinError() == Driver::JoinError::none, "nothing has failed");
    check(warned("cyw43: auth aborted by the chip") && !warned("cyw43: auth rejected"),
          "the abort is named as one");
    for(auto const& event : goodJoin) { Firmware::report(event); }
    check(station.until([&] { return station.driver->ready(); }, 1s), "the station joins");
    station.run(20s);
    checkEqual(joinCount(), 1, "by the one SET_SSID");
    checkEqual(station.driver->health().joinRetryCount, 0, "no retry");
}

// For another reason, and nothing follows: the attempt has its 8 s, then the ordinary second, and the passphrase is
// not blamed.
void testAnAbortWithoutACompletion() {
    std::printf("  an authentication the chip aborted, and nothing after it\n");
    clearAll();
    Firmware::joins = {{authAborted}, goodJoin};
    Station station;
    check(station.driver->connect("home", "a passphrase").has_value(), "the credentials are taken");
    check(station.until([&] { return station.driver->lastJoinError() != Driver::JoinError::none; },
                        15s),
          "the attempt ends");
    check(station.driver->lastJoinError() == Driver::JoinError::fail,
          "as one that failed, not as a wrong passphrase");
    check(station.until([&] { return station.driver->ready(); }, 5s), "the next one joins");
    auto const joins = timesOf(Firmware::setSsid);
    check(joins.size() == 2 && millis(joins[1] - joins[0]) >= 9000
            && millis(joins[1] - joins[0]) < 9100,
          "8 s and a second after the first");
}

// ----- a wrong passphrase ----------------------------------------------------------------------------------------

// Nobody says that a passphrase is wrong: the keys time out, as on a poor link. Said with the attempt, which is one
// that failed, however often; the next one comes a second later.
void testAWrongPassphraseIsAnAttemptThatFailed() {
    std::printf("  a wrong passphrase\n");
    clearAll();
    Firmware::joins = {wrongPassphrase};
    Station station;
    check(station.driver->connect("home", "a mistyped one").has_value(),
          "the credentials are taken");
    for(int const attempt : {1, 2, 3, 4, 5}) {
        auto const what = " (attempt " + std::to_string(attempt) + ")";
        check(station.until(
                [&] {
                    return station.driver->health().joinRetryCount
                        == static_cast<std::uint32_t>(attempt);
                },
                5s),
              "it fails" + what);
        check(station.driver->lastJoinError() == Driver::JoinError::fail,
              "as one that failed" + what);
        checkEqual(static_cast<long>(station.driver->health().pskTimeouts),
                   attempt,
                   "for its keys" + what);
    }
    auto const joins = timesOf(Firmware::setSsid);
    check(joins.size() == 5 && millis(joins[4] - joins[3]) >= 3500
            && millis(joins[4] - joins[3]) < 3600,
          "each a second after the one before");
    check(station.driver->connect("home", "a passphrase").has_value(), "the right one");
    Firmware::joins = {goodJoin};
    check(station.until([&] { return station.driver->ready(); }, 5s), "joins");
}

// The chip's refusal and the access point's deauthentication come a second after the keys timed out - when the next
// attempt is under way. The old attempt was left by then, and they are not said of the new one.
void testARetryInheritsNothingFromAWrongPassphrase() {
    std::printf("  the retry after a wrong passphrase\n");
    clearAll();
    auto slow = goodJoin;
    for(auto& event : slow) { event.after = 300ms; }
    Firmware::joins = {wrongPassphrase, slow};
    Station station;
    check(station.driver->connect("home", "a passphrase").has_value(), "the credentials are taken");
    check(station.until([&] { return station.driver->ready(); }, 15s), "the station joins");
    checkEqual(joinCount(), 2, "with the second attempt");
    station.run(5s);
    check(station.driver->ready(), "and stays");
    checkEqual(station.driver->health().joinRetryCount, 1, "one retry");
    checkEqual(station.driver->health().linkLosses, 0, "no loss");
    check(!warned("cyw43: supplicant refused us"), "the old attempt's refusal was not said again");
}

}   // namespace

int main() {
    // Provoked on purpose: the faults this test drives the chip model and its link through, each said by the
    // driver as it meets it.
    UcLogShim::allow("cyw43: link down");
    UcLogShim::allow("cyw43: connection lost - rejoining");
    UcLogShim::allow("cyw43: deauth/disassoc (type {} status {} reason {})");
    UcLogShim::allow(
      "cyw43: a frame failed its integrity check (status {} reason {}) - the association");
    UcLogShim::allow("cyw43: key exchange timed out (status {} reason {}) - rejoining");
    UcLogShim::allow("cyw43: join failed (error {}, timeout {}), retry {}");
    UcLogShim::allow("cyw43: set ssid failed status {} reason {}");
    UcLogShim::allow("cyw43: {} failed joins - restarting chip");
    UcLogShim::allow("cyw43: restart (#{}, retry in {})");
    UcLogShim::allow("cyw43: associated and no DHCP reply - joining again");
    UcLogShim::allow("cyw43: TX made no progress for over {} - restarting the chip");
    UcLogShim::allow("net: frames out and nothing in, {} probes unanswered - restarting the link");
    UcLogShim::allow("cyw43: nothing received - restarting the chip");
    UcLogShim::allow("cyw43: iovar");
    UcLogShim::allow("cyw43: the chip answers nothing and sends nothing - restarting it");
    UcLogShim::allow("cyw43: join trigger (setSsid) failed");
    UcLogShim::allow("cyw43: ioctl cmd {} timeout");
    UcLogShim::allow("cyw43: AP bss-up rejected - restarting");
    UcLogShim::allow("cyw43: auth did not complete (status {} reason {}) - the chip tries again");
    UcLogShim::allow("cyw43: auth rejected (status {} reason {})");
    UcLogShim::allow("cyw43: auth aborted by the chip (status {} reason {}) - it tries again");
    std::printf("test_cyw43_association\n");
    testACleanJoin();
    testALinkThatGoesDown();
    testAnotherNetworkStoredWhileJoined();
    testAnotherPassphraseStoredWhileJoined();
    testANetworkIsLeftAfterTheReply();
    testWhatAJoinFailedForIsForgottenByConnect();
    testALossAheadOfAReply();
    testTheLampHoldsNothingUp();
    testTheOldAssociationsEndAfterTheNewJoinBegan();
    testTheOldAssociationsEndAheadOfALostReply();
    testANetworkLeftOnPurposeIsNoLoss();
    testTheEndThatDisconnectAskedForIsNoLoss();
    testALossInThePassThatCompletesTheJoin();
    testALossJustBeforeTheStationLeaves();
    testALossJustBeforeARestart();
    testAClientLeavesTheAccessPoint();
    testAnIntegrityError();
    testAKeyExchangeThatTimedOut();
    testANetworkThatIsNotThere();
    testNoDhcpReply();
    testWithheldCredit();
    testAnOutageIsNoTransmitStall();
    testTheBoundAfterAnOutageRunsFromTheNewAssociation();
    testAnAccessPointsBoundRunsFromItsStart();
    testAnAccessPointStartedFiveTimes();
    testNothingReceived();
    testALinkThatStaysDeafIsRestartedForEver();
    testAChipThatFallsSilentAtItsFirstJoin();
    testAChipThatFallsSilentAtEveryJoin();
    testAChipThatFallsSilentInItsConfiguration();
    testAChipThatFallsSilentOnAQuietNetwork();
    testAChipThatLosesItsPower();
    testAChipThatLosesItsPowerBeforeAFrame();
    testAChipThatFallsSilentUnderTraffic();
    testAnAccessPointWhoseChipFallsSilent();
    testASilentChipThatCannotBeAsked();
    testOneLostReplyRestartsNothing();
    testANetworkThatSaysNothingIsNoSilentChip();
    testARoam();
    testAnAccessPointsAddresses();
    testTheDownOnlySettingsAreMadeWhileTheInterfaceIsDown();
    testARefusedSettingIsCountedOnce();
    testARefusedJoinTriggerIsTriedAgain();
    testALostJoinTriggerReplyLeavesTheJoinToTheChip();
    testARefusedAccessPointIsRestarted();
    testAnAuthenticationThatTimedOutWaitsForTheChip();
    testARefusedAuthenticationBacksOff();
    testTheAssociationIsLeftBeforeTheNextJoin();
    testOnlyAnAssociationThatStandsIsLeft();
    testALeaveTheChipSaysNothingAbout();
    testALeaveThatIsRefusedOrUnanswered();
    testAnAttemptIsLeftForAnotherNetwork();
    testARestartedChipHasNothingToLeave();
    testAnAbortedAuthenticationWaitsForTheChip();
    testAnAbortWithoutACompletion();
    testAWrongPassphraseIsAnAttemptThatFailed();
    testARetryInheritsNothingFromAWrongPassphrase();
    std::printf("%d checks, %d failures\n", checks, failures);
    return failures == 0 ? 0 : 1;
}

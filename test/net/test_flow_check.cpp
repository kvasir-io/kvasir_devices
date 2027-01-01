// FlowCheck: the check that a station keeps the rules of a TCP flow - the windows both ends offer, what it
// acknowledges, and when.
//
// The frames are built here, octet by octet from the header layouts (RFC 791 section 3.1, RFC 8200 section 3, RFC 9293
// section 3.1, RFC 7323 section 2.2, RFC 2018 section 3) with this file's own checksum arithmetic - nothing of the
// stack and nothing of the check is asked what a segment looks like. Every frame built is first shown to WireCheck: a
// test frame the checker would not believe proves nothing. Each rule has a conversation that breaks it and one beside
// it that keeps it; and captures of the Linux kernel's own conversations (test/net_live/captures, given on the command
// line) are judged from both ends: a check that refuses what Linux does has a wrong rule.

#include "FlowCheck.hpp"
#include "MadeFrames.hpp"
#include "PcapReader.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <set>
#include <span>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

namespace {

using namespace std::chrono_literals;
using WireCheck::FlowCheck;

int failures = 0;
int checks   = 0;

void check(bool               ok,
           std::string const& what) {
    ++checks;
    std::printf("  %-100s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

using Bytes = std::vector<std::byte>;

constexpr std::uint8_t fin = 0x01;
constexpr std::uint8_t syn = 0x02;
constexpr std::uint8_t rst = 0x04;
constexpr std::uint8_t psh = 0x08;
constexpr std::uint8_t ack = 0x10;

// One segment between the station (192.0.2.1, 2001:db8::1, port 49200 unless told otherwise) and its peer
// (192.0.2.2, 2001:db8::2, port 80).
struct Segment {
    bool                        sent{true};   // by the station; otherwise to it
    std::uint8_t                flags{ack};
    std::uint32_t               seq{};
    std::uint32_t               ackNumber{};   // when `flags` has ACK
    std::uint16_t               window{4096};
    std::size_t                 length{0};   // of the data
    std::optional<std::uint8_t> scale{};     // a window scale option, in a SYN
    std::vector<std::pair<std::uint32_t, std::uint32_t>> blocks{};   // SACK blocks
    bool                                                 ipv6{false};
    std::optional<std::uint32_t>                         tsVal{};   // a timestamps option (TSecr 0)
    std::uint16_t                                        stationPort{49200};
};

void put16(Bytes&        out,
           std::uint16_t value) {
    out.insert(out.end(),
               {static_cast<std::byte>(value >> 8), static_cast<std::byte>(value & 0xff)});
}

void put32(Bytes&        out,
           std::uint32_t value) {
    put16(out, static_cast<std::uint16_t>(value >> 16));
    put16(out, static_cast<std::uint16_t>(value & 0xffff));
}

// RFC 1071: the one's complement of the one's complement sum of the 16-bit words, on top of `start`.
[[nodiscard]] std::uint16_t checksum(Bytes const&  bytes,
                                     std::size_t   from,
                                     std::size_t   count,
                                     std::uint32_t start = 0) {
    std::uint32_t sum = start;
    for(std::size_t at = from; at + 1 < from + count; at += 2) {
        sum += (std::to_integer<std::uint32_t>(bytes[at]) << 8)
             | std::to_integer<std::uint32_t>(bytes[at + 1]);
    }
    if(count % 2 != 0) { sum += std::to_integer<std::uint32_t>(bytes[from + count - 1]) << 8; }
    while((sum >> 16) != 0) { sum = (sum & 0xffff) + (sum >> 16); }
    return static_cast<std::uint16_t>(~sum & 0xffff);
}

constexpr std::array<std::uint8_t, 6> stationMac{0x02, 0, 0, 0, 0, 0x01};
constexpr std::array<std::uint8_t, 6> peerMac{0x02, 0, 0, 0, 0, 0x02};

[[nodiscard]] Bytes frame(Segment const& segment) {
    // The TCP header and its options first: their size is in both IP headers.
    Bytes options;
    if((segment.flags & syn) != 0) {
        options.insert(options.end(),
                       {std::byte{2}, std::byte{4}, std::byte{0x05}, std::byte{0xb4}});
    }
    if(segment.scale) {
        options.insert(options.end(),
                       {std::byte{1}, std::byte{3}, std::byte{3}, std::byte{*segment.scale}});
    }
    if(segment.tsVal) {
        options.insert(options.end(), {std::byte{1}, std::byte{1}, std::byte{8}, std::byte{10}});
        put32(options, *segment.tsVal);
        put32(options, 0);
    }
    if(!segment.blocks.empty()) {
        options.insert(options.end(), {std::byte{1}, std::byte{1}, std::byte{5}});
        options.push_back(static_cast<std::byte>(2 + (8 * segment.blocks.size())));
        for(auto const& [left, right] : segment.blocks) {
            put32(options, left);
            put32(options, right);
        }
    }
    while(options.size() % 4 != 0) { options.push_back(std::byte{1}); }

    std::size_t const tcpSize = 20 + options.size() + segment.length;

    std::uint16_t const stationPort = segment.stationPort;
    std::uint16_t const peerPort    = 80;
    Bytes               out;
    auto const&         destination = segment.sent ? peerMac : stationMac;
    auto const&         source      = segment.sent ? stationMac : peerMac;
    for(auto const octet : destination) { out.push_back(static_cast<std::byte>(octet)); }
    for(auto const octet : source) { out.push_back(static_cast<std::byte>(octet)); }
    put16(out, segment.ipv6 ? 0x86dd : 0x0800);

    std::uint8_t const from   = segment.sent ? 1 : 2;
    std::uint8_t const to     = segment.sent ? 2 : 1;
    std::uint32_t      pseudo = 6 + static_cast<std::uint32_t>(tcpSize);
    if(!segment.ipv6) {
        out.push_back(std::byte{0x45});
        out.push_back(std::byte{0});
        put16(out, static_cast<std::uint16_t>(20 + tcpSize));
        put16(out, 0);
        put16(out, 0x4000);   // don't fragment
        out.push_back(std::byte{64});
        out.push_back(std::byte{6});
        put16(out, 0);
        out.insert(out.end(),
                   {std::byte{192}, std::byte{0}, std::byte{2}, static_cast<std::byte>(from)});
        out.insert(out.end(),
                   {std::byte{192}, std::byte{0}, std::byte{2}, static_cast<std::byte>(to)});
        auto const sum = checksum(out, 14, 20);
        out[24]        = static_cast<std::byte>(sum >> 8);
        out[25]        = static_cast<std::byte>(sum & 0xff);
        pseudo += 0xc000U + 0x0200U + from + 0xc000U + 0x0200U + to;
    } else {
        put32(out, 0x6000'0000U);
        put16(out, static_cast<std::uint16_t>(tcpSize));
        out.push_back(std::byte{6});
        out.push_back(std::byte{64});
        for(std::uint8_t const last : {from, to}) {
            out.insert(out.end(),
                       {std::byte{0x20}, std::byte{0x01}, std::byte{0x0d}, std::byte{0xb8}});
            out.insert(out.end(), 11, std::byte{0});
            out.push_back(static_cast<std::byte>(last));
        }
        pseudo += 2U * (0x2001U + 0x0db8U) + from + to;
    }

    std::size_t const tcp = out.size();
    put16(out, segment.sent ? stationPort : peerPort);
    put16(out, segment.sent ? peerPort : stationPort);
    put32(out, segment.seq);
    put32(out, (segment.flags & ack) != 0 ? segment.ackNumber : 0U);
    out.push_back(static_cast<std::byte>(((20 + options.size()) / 4) << 4));
    out.push_back(static_cast<std::byte>(segment.flags));
    put16(out, segment.window);
    put16(out, 0);
    put16(out, 0);
    out.insert(out.end(), options.begin(), options.end());
    out.insert(out.end(), segment.length, std::byte{0x61});
    auto const sum = checksum(out, tcp, tcpSize, pseudo);
    out[tcp + 16]  = static_cast<std::byte>(sum >> 8);
    out[tcp + 17]  = static_cast<std::byte>(sum & 0xff);
    return out;
}

[[nodiscard]] bool says(std::optional<std::string_view> const& rule,
                        std::string_view                       text) {
    return rule.has_value() && *rule == text;
}

[[nodiscard]] std::string named(std::optional<std::string_view> const& rule) {
    return rule ? ": " + std::string{*rule} : std::string{};
}

// A conversation of the station (ISS 1000) with its peer (ISS 5000), a millisecond a segment unless told otherwise.
class Talk {
public:
    static constexpr std::uint32_t iss = 1000;
    static constexpr std::uint32_t irs = 5000;

    explicit Talk(FlowCheck::Bounds bounds = {}) : flows{bounds} {}

    FlowCheck       flows;
    FlowCheck::Time now{1s};
    // The first rule a segment of the conversation broke, and with which segment (its number from one).
    std::optional<std::string_view> found{};
    int                             foundAt{0};
    int                             shown{0};

    // The station actively opens; the peer offers `window` (scaled by `theirScale` when both offer the option) and
    // the station `ourWindow`.
    void open(std::uint16_t               window     = 4096,
              std::optional<std::uint8_t> ourScale   = std::nullopt,
              std::optional<std::uint8_t> theirScale = std::nullopt,
              std::uint16_t               ourWindow  = 4096,
              bool                        ipv6       = false) {
        v6_ = ipv6;
        us({.flags = syn, .seq = iss, .window = ourWindow, .scale = ourScale});
        them({.flags     = syn | ack,
              .seq       = irs,
              .ackNumber = iss + 1,
              .window    = window,
              .scale     = theirScale});
        us({.seq = iss + 1, .ackNumber = irs + 1, .window = ourWindow});
    }

    void us(Segment segment) {
        segment.sent = true;
        show(segment);
    }

    void them(Segment segment) {
        segment.sent = false;
        show(segment);
    }

    void after(FlowCheck::Time time) { now += time; }

    // What the check says when asked between frames.
    void ask() {
        auto const rule = flows.overdue(now);
        if(rule && !found) {
            found   = rule;
            foundAt = shown;
        }
    }

    [[nodiscard]] bool clean() const { return !found; }

    // A frame of address resolution (arp(), ndp()), sent by the station or given to it.
    void neighbor(Bytes const& bytes,
                  bool         sent) {
        ++shown;
        now += 1ms;
        if(sent) {
            if(auto const rule = WireCheck::broken(bytes, stationMac)) {
                std::printf("    the test built a frame WireCheck refuses: %.*s\n",
                            static_cast<int>(rule->size()),
                            rule->data());
                ++failures;
            }
        }
        auto const rule = flows.broken(bytes, sent, now);
        if(rule && !found) {
            found   = rule;
            foundAt = shown;
        }
    }

    // A frame of the peer's as the wire changed it: `change` makes it of the frame built from `segment`.
    template<typename Change>
    void themChanged(Segment segment,
                     Change  change) {
        segment.sent = false;
        segment.ipv6 = v6_;
        ++shown;
        now += 1ms;
        Bytes const bytes = change(frame(segment));
        auto const  rule  = flows.broken(bytes, false, now);
        if(rule && !found) {
            found   = rule;
            foundAt = shown;
        }
    }

private:
    void show(Segment segment) {
        segment.ipv6 = v6_;
        ++shown;
        now += 1ms;
        auto const bytes = frame(segment);
        if(auto const rule = WireCheck::broken(bytes, segment.sent ? stationMac : peerMac)) {
            std::printf("    the test built a frame WireCheck refuses: %.*s\n",
                        static_cast<int>(rule->size()),
                        rule->data());
            ++failures;
        }
        auto const rule = flows.broken(bytes, segment.sent, now);
        if(rule && !found) {
            found   = rule;
            foundAt = shown;
        }
    }

    bool v6_{false};
};

// An ARP packet over Ethernet (RFC 826): `operation` 1 a request, 2 a reply; between the station's and the peer's
// IPv4 addresses (192.0.2.`from` to 192.0.2.`to`), to the hardware address `to` - every station's, or one.
[[nodiscard]] Bytes arp(std::uint16_t        operation,
                        std::array<std::uint8_t,
                                   6> const& destination,
                        std::array<std::uint8_t,
                                   6> const& source,
                        std::uint8_t         from,
                        std::uint8_t         to,
                        std::array<std::uint8_t,
                                   6> const& target) {
    Bytes out;
    for(auto const octet : destination) { out.push_back(static_cast<std::byte>(octet)); }
    for(auto const octet : source) { out.push_back(static_cast<std::byte>(octet)); }
    put16(out, 0x0806);
    put16(out, 1);        // Ethernet
    put16(out, 0x0800);   // IPv4
    out.push_back(std::byte{6});
    out.push_back(std::byte{4});
    put16(out, operation);
    for(auto const octet : source) { out.push_back(static_cast<std::byte>(octet)); }
    out.insert(out.end(),
               {std::byte{192}, std::byte{0}, std::byte{2}, static_cast<std::byte>(from)});
    for(auto const octet : target) { out.push_back(static_cast<std::byte>(octet)); }
    out.insert(out.end(), {std::byte{192}, std::byte{0}, std::byte{2}, static_cast<std::byte>(to)});
    out.resize(60, std::byte{0});   // a minimum frame
    return out;
}

constexpr std::array<std::uint8_t, 6> everyone{0xff, 0xff, 0xff, 0xff, 0xff, 0xff};
constexpr std::array<std::uint8_t, 6> unknown{};
constexpr std::array<std::uint8_t, 6> allNodesHardware{0x33,
                                                       0x33,
                                                       0,
                                                       0,
                                                       0,
                                                       1};   // ff02::1 (RFC 2464 section 7)

// Neighbor Discovery (RFC 4861 section 4.3, 4.4): a Solicitation (135) from the station for the peer's address
// 2001:db8::`about` - to its solicited-node multicast address (`multicast`), or to the peer itself - with the
// station's link-layer address; or an Advertisement (136) from the peer - to all nodes (`multicast`: ff02::1 at
// 33:33:00:00:00:01, RFC 2464 section 7), or to the station - with `flags` (0x40 Solicited, 0x20 Override) and its
// link-layer address - as the option of type `option` (2, the target's; RFC 4861 section 4.6.1). Hop limit 255,
// its checksum right.
[[nodiscard]] Bytes ndp(std::uint8_t type,
                        std::uint8_t about,
                        bool         multicast,
                        std::uint8_t flags  = 0x60,
                        std::uint8_t option = 2) {
    bool const sent = type == 135;
    Bytes      out;
    if(sent && multicast) {
        out.insert(out.end(),
                   {std::byte{0x33}, std::byte{0x33}, std::byte{0xff}, std::byte{0}, std::byte{0}});
        out.push_back(static_cast<std::byte>(about));
    } else if(multicast) {
        out.insert(out.end(),
                   {std::byte{0x33},
                    std::byte{0x33},
                    std::byte{0},
                    std::byte{0},
                    std::byte{0},
                    std::byte{1}});
    } else {
        for(auto const octet : sent ? peerMac : stationMac) {
            out.push_back(static_cast<std::byte>(octet));
        }
    }
    for(auto const octet : sent ? stationMac : peerMac) {
        out.push_back(static_cast<std::byte>(octet));
    }
    put16(out, 0x86dd);
    put32(out, 0x6000'0000U);
    put16(out, 32);   // the message and one option
    out.push_back(std::byte{58});
    out.push_back(std::byte{255});
    std::uint32_t pseudo = 32U + 58U;
    auto const    put    = [&](std::array<std::uint8_t, 16> const& address) {
        for(std::size_t i = 0; i < address.size(); i += 2) {
            pseudo += (static_cast<std::uint32_t>(address[i]) << 8) | address[i + 1];
        }
        for(auto const octet : address) { out.push_back(static_cast<std::byte>(octet)); }
    };
    auto const unicast = [](std::uint8_t last) {
        return std::array<std::uint8_t,
                          16>{0x20, 0x01, 0x0d, 0xb8, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, last};
    };
    put(unicast(sent ? 1 : 2));
    std::array<std::uint8_t, 16> const
      allNodes{0xff, 0x02, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1};
    put(
      sent && multicast
        ? std::array<std::uint8_t, 16>{0xff, 0x02, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0xff, 0, 0, about}
        : (multicast ? allNodes : unicast(sent ? 2 : 1)));
    std::size_t const icmp = out.size();
    out.push_back(std::byte{type});
    out.push_back(std::byte{0});
    put16(out, 0);
    out.push_back(sent ? std::byte{0} : std::byte{flags});
    out.insert(out.end(), 3, std::byte{0});
    auto const target = unicast(about);
    for(auto const octet : target) { out.push_back(static_cast<std::byte>(octet)); }
    out.push_back(sent ? std::byte{1} : std::byte{option});   // source / target link-layer address
    out.push_back(std::byte{1});
    for(auto const octet : sent ? stationMac : peerMac) {
        out.push_back(static_cast<std::byte>(octet));
    }
    auto const sum = checksum(out, icmp, 32, pseudo);
    out[icmp + 2]  = static_cast<std::byte>(sum >> 8);
    out[icmp + 3]  = static_cast<std::byte>(sum & 0xff);
    return out;
}

constexpr std::uint32_t ours   = Talk::iss + 1;   // the station's first data octet
constexpr std::uint32_t theirs = Talk::irs + 1;   // the peer's

void testAnOrdinaryConversationIsClean() {
    std::printf("an ordinary conversation\n");
    for(bool const ipv6 : {false, true}) {
        Talk talk;
        talk.open(4096, std::nullopt, std::nullopt, 4096, ipv6);
        talk.us({.flags = ack | psh, .seq = ours, .ackNumber = theirs, .length = 1000});
        talk.us({.flags = ack | psh, .seq = ours + 1000, .ackNumber = theirs, .length = 1000});
        talk.them({.seq = theirs, .ackNumber = ours + 2000, .window = 4096});
        talk.them({.flags = ack | psh, .seq = theirs, .ackNumber = ours + 2000, .length = 500});
        talk.after(40ms);
        talk.us({.seq = ours + 2000, .ackNumber = theirs + 500, .window = 4096});
        // Both close.
        talk.us(
          {.flags = ack | fin, .seq = ours + 2000, .ackNumber = theirs + 500, .window = 4096});
        talk.them({.flags = ack | fin, .seq = theirs + 500, .ackNumber = ours + 2001});
        talk.us({.seq = ours + 2001, .ackNumber = theirs + 501, .window = 4096});
        talk.after(2s);
        talk.ask();
        check(talk.clean() && talk.flows.known() == 1,
              std::string{ipv6 ? "IPv6" : "IPv4"}
                + ": data both ways, a delayed ACK, both FINs: nothing to object to"
                + named(talk.found));
    }
}

void testNewDataStaysInsideTheOfferedWindow() {
    std::printf("new data inside the window the peer offered (RFC 7323 section 2.4)\n");
    {
        Talk talk;
        talk.open(1000);
        talk.us({.flags = ack | psh, .seq = ours, .ackNumber = theirs, .length = 1000});
        check(talk.clean(), "the whole window and no more: clean" + named(talk.found));
        talk.us({.flags = ack | psh, .seq = ours + 1000, .ackNumber = theirs, .length = 1});
        check(says(talk.found, FlowCheck::pastTheWindow),
              "one octet past it: refused" + named(talk.found));
    }
    {
        Talk talk;
        talk.open(1000);
        talk.us({.flags = ack | psh, .seq = ours, .ackNumber = theirs, .length = 1000});
        talk.them({.seq = theirs, .ackNumber = ours + 500, .window = 1000});
        talk.us({.flags = ack | psh, .seq = ours + 1000, .ackNumber = theirs, .length = 500});
        check(talk.clean(),
              "the edge moves on with the acknowledgement: clean" + named(talk.found));
    }
    {
        // Window scaling: 100 << 4 is 1600.
        Talk talk;
        talk.open(65535, 2, 4);
        talk.them({.seq = theirs, .ackNumber = ours, .window = 100});
        talk.us({.flags = ack | psh, .seq = ours, .ackNumber = theirs, .length = 800});
        talk.us({.flags = ack | psh, .seq = ours + 800, .ackNumber = theirs, .length = 800});
        check(talk.clean(), "a scaled window, used whole: clean" + named(talk.found));
        talk.them({.seq = theirs, .ackNumber = ours + 1600, .window = 0});
        talk.us({.seq = ours + 1600, .ackNumber = theirs});
        talk.them({.seq = theirs, .ackNumber = ours + 1600, .window = 1});
        talk.us({.flags = ack | psh, .seq = ours + 1600, .ackNumber = theirs, .length = 4});
        check(talk.clean(), "then a window of 1 << 4: four octets, clean" + named(talk.found));
        talk.them({.seq = theirs, .ackNumber = ours + 1600, .window = 1});
        talk.us({.flags = ack | psh, .seq = ours + 1604, .ackNumber = theirs, .length = 13});
        check(says(talk.found, FlowCheck::pastTheWindow),
              "and one octet more: refused" + named(talk.found));
    }
    {
        // A segment of the peer's older than the one that set the window (a smaller SEG.SEQ, the same SEG.ACK):
        // neither rule takes its window (RFC 9293 section 3.10.7.4, tcp_may_update_window).
        Talk talk;
        talk.open(1000);
        talk.them(
          {.flags = ack | psh, .seq = theirs, .ackNumber = ours, .window = 1000, .length = 100});
        talk.them({.flags     = ack | psh,
                   .seq       = theirs + 100,
                   .ackNumber = ours,
                   .window    = 500,
                   .length    = 100});
        talk.us({.seq = ours, .ackNumber = theirs + 200, .window = 4096});
        talk.them(
          {.flags = ack | psh, .seq = theirs, .ackNumber = ours, .window = 3000, .length = 100});
        talk.us({.seq = ours, .ackNumber = theirs + 200, .window = 4096});
        talk.us({.flags = ack | psh, .seq = ours, .ackNumber = theirs + 200, .length = 501});
        check(says(talk.found, FlowCheck::pastTheWindow),
              "the window of an older segment that arrived late is not the peer's: refused"
                + named(talk.found));
    }
    {
        // A shut window is probed with one octet (RFC 9293 section 3.8.6.1) - and with no more.
        Talk talk;
        talk.open(0);
        talk.us({.flags = ack | psh, .seq = ours, .ackNumber = theirs, .length = 1});
        check(talk.clean(), "one octet into a shut window, a probe: clean" + named(talk.found));
        Talk more;
        more.open(0);
        more.us({.flags = ack | psh, .seq = ours, .ackNumber = theirs, .length = 2});
        check(says(more.found, FlowCheck::pastTheWindow), "two: refused" + named(more.found));
    }
    {
        // What was sent before the peer drew its window back may be sent again (MAY-7); only new octets count.
        Talk talk;
        talk.open(2000);
        talk.us({.flags = ack | psh, .seq = ours, .ackNumber = theirs, .length = 1000});
        talk.us({.flags = ack | psh, .seq = ours + 1000, .ackNumber = theirs, .length = 1000});
        talk.them(
          {.flags = ack | psh, .seq = theirs, .ackNumber = ours, .window = 1000, .length = 10});
        talk.us({.flags = ack | psh, .seq = ours + 1000, .ackNumber = theirs + 10, .length = 1000});
        check(talk.clean(),
              "old data past an edge drawn back, sent again: clean" + named(talk.found));
    }
}

void testTheStationNeverDrawsItsWindowBack() {
    std::printf("the station's right edge never moves left (RFC 9293 section 3.8.6, SHLD-14)\n");
    {
        Talk talk;
        talk.open();
        talk.them({.flags = ack | psh, .seq = theirs, .ackNumber = ours, .length = 1000});
        talk.us({.seq = ours, .ackNumber = theirs + 1000, .window = 3096});
        check(talk.clean(),
              "an acknowledgement of 1000 octets with a window 1000 smaller: clean"
                + named(talk.found));
        talk.them({.flags = ack | psh, .seq = theirs + 1000, .ackNumber = ours, .length = 1000});
        talk.us({.seq = ours, .ackNumber = theirs + 2000, .window = 2000});
        check(says(talk.found, FlowCheck::shrunkWindow),
              "then 1000 more with a window 1096 smaller: refused" + named(talk.found));
    }
    {
        // With a scale of 7, the window counts in 128 octets: less than that back is no shrinking (RFC 7323 2.4).
        Talk talk;
        talk.open(4096, 7, 7, 32);   // 32 << 7: 4096
        talk.them({.flags = ack | psh, .seq = theirs, .ackNumber = ours, .length = 100});
        talk.us({.seq       = ours,
                 .ackNumber = theirs + 100,
                 .window    = 31});   // 3968: the edge 28 octets back
        check(talk.clean(), "with a scale of 7, an edge 28 octets back: clean" + named(talk.found));
        talk.them({.flags = ack | psh, .seq = theirs + 100, .ackNumber = ours, .length = 100});
        talk.us({.seq = ours, .ackNumber = theirs + 200, .window = 29});   // 3712: 156 octets back
        check(says(talk.found, FlowCheck::shrunkWindow),
              "156 octets back: refused" + named(talk.found));
    }
}

void testAPureAcknowledgementIsNotRepeatedForNothing() {
    std::printf("no pure acknowledgement twice for nothing (RFC 5681 sections 2 and 3.2)\n");
    {
        Talk talk;
        talk.open();
        talk.them({.flags = ack | psh, .seq = theirs, .ackNumber = ours, .length = 100});
        talk.us({.seq = ours, .ackNumber = theirs + 100});
        talk.us({.seq = ours, .ackNumber = theirs + 100});
        check(says(talk.found, FlowCheck::repeatedAck),
              "the same acknowledgement twice: refused" + named(talk.found));
    }
    {
        // Read in one batch: the segment, its copy; the answers leave after both.
        Talk talk;
        talk.open();
        talk.them({.flags = ack | psh, .seq = theirs, .ackNumber = ours, .length = 100});
        talk.them({.flags = ack | psh, .seq = theirs, .ackNumber = ours, .length = 100});
        talk.us({.seq = ours, .ackNumber = theirs + 100});
        talk.us({.seq = ours, .ackNumber = theirs + 100});
        check(talk.clean(),
              "a segment and its copy read together, answered twice after them: clean"
                + named(talk.found));
        talk.us({.seq = ours, .ackNumber = theirs + 100});
        check(says(talk.found, FlowCheck::repeatedAck),
              "and a third time: refused" + named(talk.found));
    }
    {
        // All three waited for the peer's hardware address: a keepalive (RFC 9293 section 3.8.4) made before the
        // segment came asks, it does not answer.
        Talk talk;
        talk.open();
        talk.them({.flags = ack | psh, .seq = theirs, .ackNumber = ours, .length = 100});
        talk.them({.flags = ack | psh, .seq = theirs, .ackNumber = ours, .length = 100});
        talk.us({.seq = ours - 1, .ackNumber = theirs});
        talk.us({.seq = ours, .ackNumber = theirs + 100});
        talk.us({.seq = ours, .ackNumber = theirs + 100});
        check(talk.clean(),
              "a keepalive in front of the two answers is none of them: clean" + named(talk.found));
        talk.us({.seq = ours, .ackNumber = theirs + 100});
        check(says(talk.found, FlowCheck::repeatedAck),
              "and a third answer: refused" + named(talk.found));
    }
    {
        Talk talk;
        talk.open();
        talk.them({.flags = ack | psh, .seq = theirs, .ackNumber = ours, .length = 100});
        talk.us({.seq = ours, .ackNumber = theirs + 100});
        talk.them({.flags = ack | psh, .seq = theirs, .ackNumber = ours, .length = 50});
        talk.them({.flags = ack | psh, .seq = theirs, .ackNumber = ours, .length = 50});
        talk.us({.seq = ours - 1, .ackNumber = theirs + 100});
        talk.us({.seq = ours, .ackNumber = theirs + 100});
        talk.us({.seq = ours, .ackNumber = theirs + 100});
        check(talk.clean(),
              "nor of the answers to two repeats it refused: clean" + named(talk.found));
    }
    {
        Talk talk;
        talk.open();
        talk.them({.flags = ack | psh, .seq = theirs + 100, .ackNumber = ours, .length = 100});
        talk.us({.seq = ours, .ackNumber = theirs, .blocks = {{theirs + 100, theirs + 200}}});
        talk.them({.flags = ack | psh, .seq = theirs + 300, .ackNumber = ours, .length = 100});
        talk.us({
          .seq       = ours,
          .ackNumber = theirs,
          .blocks    = {{theirs + 300, theirs + 400}, {theirs + 100, theirs + 200}}
        });
        talk.them({.flags = ack | psh, .seq = theirs + 300, .ackNumber = ours, .length = 100});
        talk.us({
          .seq       = ours,
          .ackNumber = theirs,
          .blocks    = {{theirs + 300, theirs + 400}, {theirs + 100, theirs + 200}}
        });
        check(talk.clean(),
              "duplicate acknowledgements, each for a segment of the peer: clean"
                + named(talk.found));
        talk.us({
          .seq       = ours,
          .ackNumber = theirs,
          .window    = 8192,
          .blocks    = {{theirs + 300, theirs + 400}, {theirs + 100, theirs + 200}}
        });
        check(talk.clean(),
              "the same with a larger window - a window update: clean" + named(talk.found));
    }
    {
        // Without SACK: two segments out of order, each owed a duplicate acknowledgement at once (RFC 5681 section
        // 3.2). The driver wrote the first answer, and read the peer's next segment before it wrote the second: the
        // in-order data was all acknowledged when that segment came, the data out of order was not, and its answer
        // was still owed (seen on the kernel's no-SACK cells, live_matrix.py).
        Talk talk;
        talk.open();
        talk.them({.flags = ack | psh, .seq = theirs + 100, .ackNumber = ours, .length = 100});
        talk.them({.flags = ack | psh, .seq = theirs + 200, .ackNumber = ours, .length = 100});
        talk.us({.seq = ours, .ackNumber = theirs});
        talk.them({.seq = theirs + 300, .ackNumber = ours});
        talk.us({.seq = ours, .ackNumber = theirs});
        talk.us({.seq = ours, .ackNumber = theirs});
        check(talk.clean(),
              "two segments out of order, one answered before the peer's next segment came: two "
              "answers after it "
              "are clean"
                + named(talk.found));
        talk.us({.seq = ours, .ackNumber = theirs});
        check(says(talk.found, FlowCheck::repeatedAck),
              "and a fourth for three segments: refused" + named(talk.found));
    }
    {
        // Two segments in order answered by one acknowledgement (RFC 5681 section 4.2, every second segment): the
        // answer it leaves owed is paid by that acknowledgement, not carried into the next run.
        Talk talk;
        talk.open();
        talk.them({.flags = ack | psh, .seq = theirs, .ackNumber = ours, .length = 100});
        talk.them({.flags = ack | psh, .seq = theirs + 100, .ackNumber = ours, .length = 100});
        talk.us({.seq = ours, .ackNumber = theirs + 200});
        talk.them({.flags = ack | psh, .seq = theirs + 100, .ackNumber = ours, .length = 100});
        talk.us({.seq = ours, .ackNumber = theirs + 200});
        check(talk.clean(),
              "two in order, one answer; the second again, answered: clean" + named(talk.found));
        talk.us({.seq = ours, .ackNumber = theirs + 200});
        check(says(talk.found, FlowCheck::repeatedAck),
              "and once more for nothing: refused" + named(talk.found));
    }
    {
        // An acknowledgement alone, at RCV.NXT and of what the station sent, is not answered (RFC 9293 section
        // 3.10.7.4, fifth: "If the ACK is a duplicate ..., it can be ignored").
        Talk talk;
        talk.open();
        talk.us({.flags = ack | psh, .seq = ours, .ackNumber = theirs, .length = 100});
        talk.us({.seq = ours + 100, .ackNumber = theirs});
        talk.them({.seq = theirs, .ackNumber = ours + 100});
        talk.us({.seq = ours + 100, .ackNumber = theirs});
        check(says(talk.found, FlowCheck::repeatedAck),
              "an acknowledgement alone answered: refused" + named(talk.found));
    }
    // One of something not yet sent is answered (the same step), as is one from too far behind SND.UNA (RFC 5961
    // section 5.2), and one in front of which data the station has not acknowledged may be missing to it (RFC 5681
    // section 3.2).
    for(auto const& [acknowledged, ahead, what] :
        {
          std::tuple{ours + 5000,   0U,                  "of something not yet sent"},
          std::tuple{  ours + 50,   0U,                        "from behind SND.UNA"},
          std::tuple{ ours + 100, 100U, "after data the station did not acknowledge"}
    })
    {
        Talk talk;
        talk.open();
        talk.us({.flags = ack | psh, .seq = ours, .ackNumber = theirs, .length = 100});
        talk.them({.seq = theirs, .ackNumber = ours + 100});
        talk.us({.seq = ours + 100, .ackNumber = theirs, .window = 8192});
        if(ahead != 0) {
            talk.them(
              {.flags = ack | psh, .seq = theirs, .ackNumber = ours + 100, .length = ahead});
            talk.us({.seq = ours + 100, .ackNumber = theirs, .window = 8192});
        }
        talk.them({.seq = theirs + ahead, .ackNumber = acknowledged});
        talk.us({.seq = ours + 100, .ackNumber = theirs, .window = 8192});
        check(talk.clean(),
              "an acknowledgement alone " + std::string{what} + " answered: clean"
                + named(talk.found));
    }
    {
        // Read in one batch after data of the station's: a copy of the peer's SYN-ACK, a segment out of order and its
        // copy - three segments, three answers: an acknowledgement for the SYN-ACK (on a synchronized connection a
        // segment the station cannot take, RFC 9293 section 3.10.7.4), a duplicate one with its SACK block for each
        // copy of the data (RFC 5681 section 3.2). The SYN-ACK begins the run; its answer is owed with the others
        // (fuzz_sim, a SYN-ACK sent twice).
        Talk talk;
        talk.open();
        talk.us({.flags = ack | psh, .seq = ours, .ackNumber = theirs, .length = 100});
        talk.them({.flags = syn | ack, .seq = Talk::irs, .ackNumber = ours, .window = 4096});
        talk.them(
          {.flags = ack | psh, .seq = theirs + 100, .ackNumber = ours + 100, .length = 100});
        talk.them(
          {.flags = ack | psh, .seq = theirs + 100, .ackNumber = ours + 100, .length = 100});
        talk.us({.seq = ours + 100, .ackNumber = theirs});
        talk.us({.seq = ours + 100, .ackNumber = theirs, .blocks = {{theirs + 100, theirs + 200}}});
        talk.us({.seq = ours + 100, .ackNumber = theirs, .blocks = {{theirs + 100, theirs + 200}}});
        check(talk.clean(),
              "a SYN-ACK again, data out of order and its copy, then three answers: clean"
                + named(talk.found));
        talk.us({.seq = ours + 100, .ackNumber = theirs, .blocks = {{theirs + 100, theirs + 200}}});
        check(says(talk.found, FlowCheck::repeatedAck),
              "and a fourth for three segments: refused" + named(talk.found));
    }
    {
        // A keep-alive (RFC 9293 section 3.8.4) numbers one octet below SND.NXT, and is sent again while unanswered.
        Talk talk;
        talk.open();
        talk.after(2h);
        talk.us({.seq = ours - 1, .ackNumber = theirs});
        talk.after(75s);
        talk.us({.seq = ours - 1, .ackNumber = theirs});
        check(talk.clean(), "two keep-alives: clean" + named(talk.found));
    }
}

void testWhatThePeerAcknowledgedIsNotSentAgain() {
    std::printf("nothing below the peer's acknowledgement sent again (RFC 6298 section 5)\n");
    {
        Talk talk;
        talk.open();
        talk.us({.flags = ack | psh, .seq = ours, .ackNumber = theirs, .length = 1000});
        talk.them({.seq = theirs, .ackNumber = ours + 500});
        talk.us({.flags = ack | psh, .seq = ours, .ackNumber = theirs, .length = 1000});
        check(
          talk.clean(),
          "sent again right after the acknowledgement came - a link driver reads several frames "
          "before it writes what the stack made of the first: clean"
            + named(talk.found));
        talk.them({.seq = theirs, .ackNumber = ours + 500});
        talk.us({.flags = ack | psh, .seq = ours + 500, .ackNumber = theirs, .length = 500});
        check(talk.clean(), "from the acknowledgement on: clean" + named(talk.found));
        talk.them({.seq = theirs, .ackNumber = ours + 500});
        talk.us({.flags = ack | psh, .seq = ours, .ackNumber = theirs, .length = 1000});
        check(says(talk.found, FlowCheck::resentBelowAck),
              "from before it, a segment of the peer later: refused" + named(talk.found));
    }
    {
        // An acknowledgement on a segment the station could not take is not processed (RFC 9293 section 3.10.7.4):
        // the peer's resent data, all of which the station had acknowledged.
        Talk talk;
        talk.open();
        talk.them({.flags = ack | psh, .seq = theirs, .ackNumber = ours, .length = 100});
        talk.us({.flags = ack | psh, .seq = ours, .ackNumber = theirs + 100, .length = 1000});
        talk.them({.flags = ack | psh, .seq = theirs, .ackNumber = ours + 1000, .length = 100});
        talk.us({.seq = ours + 1000, .ackNumber = theirs + 100});
        talk.them({.seq = theirs + 100, .ackNumber = ours});
        talk.us({.flags = ack | psh, .seq = ours, .ackNumber = theirs + 100, .length = 1000});
        check(talk.clean(),
              "after an acknowledgement on an old segment: clean" + named(talk.found));
    }
    {
        Talk talk;
        talk.open();
        talk.us({.flags = ack | psh, .seq = ours, .ackNumber = theirs, .length = 10});
        talk.them({.seq = theirs, .ackNumber = ours + 10});
        talk.after(2h);
        talk.us({.flags = ack, .seq = ours + 9, .ackNumber = theirs, .length = 1});
        check(talk.clean(),
              "a keep-alive with one octet of garbage (RFC 9293 section 3.8.4): clean"
                + named(talk.found));
        // The peer answers it, and the next keep-alive is judged by that answer: SND.UNA is ours + 10 for it.
        talk.them({.seq = theirs, .ackNumber = ours + 10});
        talk.after(75s);
        talk.us({.flags = ack, .seq = ours + 9, .ackNumber = theirs, .length = 1});
        check(talk.clean(),
              "the next keep-alive after the peer's answer: clean" + named(talk.found));
        talk.them({.seq = theirs, .ackNumber = ours + 10});
        talk.us({.flags = ack, .seq = ours + 8, .ackNumber = theirs, .length = 1});
        check(says(talk.found, FlowCheck::resentBelowAck),
              "an octet below it is no keep-alive: refused" + named(talk.found));
    }
}

// The peer filled the window and acknowledges from its right edge; the station acknowledged none of those octets, and
// may have dropped them. Whether it took the acknowledgement is its choice of rule (Bounds::takesAtEdge).
void testWhatThePeerAcknowledgesFromTheEdge() {
    std::printf("an acknowledgement at the right edge of a window the peer filled\n");
    constexpr std::uint16_t offered = 1000;
    // Data of the station's, the window filled, `answer`, and the data again as it was.
    auto const sentAgain = [](bool takesAtEdge, Segment const& answer) {
        Talk talk{
          FlowCheck::Bounds{.asMade = true, .takesAtEdge = takesAtEdge}
        };
        talk.open(4096, std::nullopt, std::nullopt, offered);
        Segment const data{.flags     = ack | psh,
                           .seq       = ours,
                           .ackNumber = theirs,
                           .window    = offered,
                           .length    = 100};
        talk.us(data);
        talk.them({.flags = ack | psh, .seq = theirs, .ackNumber = ours, .length = offered});
        talk.them(answer);
        talk.us(data);
        return talk.found;
    };
    Segment const atTheEdge{.seq = theirs + offered, .ackNumber = ours + 100};
    check(says(sentAgain(true, atTheEdge), FlowCheck::resentBelowAck),
          "taken there: what it acknowledges sent again is refused"
            + named(sentAgain(true, atTheEdge)));
    check(!sentAgain(false, atTheEdge),
          "by the RFC's table it is not acceptable: clean" + named(sentAgain(false, atTheEdge)));
    Segment const pastIt{.seq = theirs + offered + 1, .ackNumber = ours + 100};
    check(!sentAgain(true, pastIt), "an octet past it: clean" + named(sentAgain(true, pastIt)));
    Segment const behind{.seq = theirs + offered - 1, .ackNumber = ours + 100};
    check(!sentAgain(true, behind),
          "behind octets the station may have taken: clean" + named(sentAgain(true, behind)));
    Segment const lastAgain{.flags     = ack | psh,
                            .seq       = theirs + 500,
                            .ackNumber = ours + 100,
                            .length    = offered - 500};
    check(says(sentAgain(true, lastAgain), FlowCheck::resentBelowAck),
          "on the window's last octets sent again: refused" + named(sentAgain(true, lastAgain)));
    Segment const beyond{.flags     = ack | psh,
                         .seq       = theirs + offered,
                         .ackNumber = ours + 100,
                         .length    = 10};
    check(!sentAgain(true, beyond),
          "on octets that begin at the edge: clean" + named(sentAgain(true, beyond)));
}

// What a station sends behind a run of segments it was given: seen on the wire it may have been made before the run,
// and is judged by what the station knew then; shown as the stack makes it (Bounds::asMade), by all of it.
void testWhatTheStationKnewWhenItMadeIt() {
    std::printf("a segment made before the run of segments it leaves behind, or after\n");
    auto const sentAgain = [](bool asMade, std::uint32_t runs) {
        Talk talk{FlowCheck::Bounds{.asMade = asMade}};
        talk.open();
        talk.us({.flags = ack | psh, .seq = ours, .ackNumber = theirs, .length = 100});
        for(std::uint32_t run = 1; run <= runs; ++run) {
            // The first run acknowledges nothing new.
            talk.them({.seq = theirs, .ackNumber = ours + (100 * (run - 1))});
            if(run < runs) {
                talk.us({.flags     = ack | psh,
                         .seq       = ours + (100 * run),
                         .ackNumber = theirs,
                         .length    = 100});
            }
        }
        talk.us({.flags = ack | psh, .seq = ours, .ackNumber = theirs, .length = 100});
        return talk.found;
    };
    check(!sentAgain(false, 2),
          "sent again behind the run that acknowledges it: clean" + named(sentAgain(false, 2)));
    check(says(sentAgain(false, 3), FlowCheck::resentBelowAck),
          "a run later refused" + named(sentAgain(false, 3)));
    check(!sentAgain(true, 1),
          "as it was made, before the acknowledgement: clean" + named(sentAgain(true, 1)));
    check(says(sentAgain(true, 2), FlowCheck::resentBelowAck),
          "as it was made, behind it: refused" + named(sentAgain(true, 2)));

    // New data and a window the peer opened and drew back since: the later edge of the two, and as it was made too -
    // the kernel's rule and the RFC's may differ in what the station takes, not in what it was given.
    auto const drawnBack = [](bool asMade, std::uint32_t runs) {
        Talk talk{FlowCheck::Bounds{.asMade = asMade}};
        talk.open(4096);
        for(std::uint32_t run = 0; run < runs; ++run) {
            talk.them({.seq = theirs, .ackNumber = ours + (100 * run), .window = 500});
            talk.us({.flags     = ack | psh,
                     .seq       = ours + (100 * run),
                     .ackNumber = theirs,
                     .length    = run + 1 < runs ? std::size_t{100} : std::size_t{1000}});
        }
        return talk.found;
    };
    check(!drawnBack(false, 1),
          "new data in the window of before the run that drew it back: clean"
            + named(drawnBack(false, 1)));
    check(says(drawnBack(false, 2), FlowCheck::pastTheWindow),
          "a run later refused" + named(drawnBack(false, 2)));
    check(says(drawnBack(true, 1), FlowCheck::pastTheWindow),
          "as it was made: refused" + named(drawnBack(true, 1)));
}

void testOnlyDataItWasGivenIsAcknowledged() {
    std::printf(
      "only data it was given is acknowledged (RFC 9293 section 3.10.7.4, RFC 2018 section 3)\n");
    {
        Talk talk;
        talk.open();
        talk.them({.flags = ack | psh, .seq = theirs, .ackNumber = ours, .length = 100});
        talk.us({.seq = ours, .ackNumber = theirs + 100});
        check(talk.clean(), "what arrived: clean" + named(talk.found));
        talk.us({.seq = ours, .ackNumber = theirs + 101});
        check(says(talk.found, FlowCheck::ackBeyondData),
              "one octet more: refused" + named(talk.found));
    }
    {
        // RFC 5961 section 5.2 (RFC 9293 section 3.10.7.4): data on a segment that acknowledges what the station never
        // sent is dropped.
        Talk talk;
        talk.open();
        talk.them({.flags = ack | psh, .seq = theirs, .ackNumber = ours + 5000, .length = 100});
        talk.us({.seq = ours, .ackNumber = theirs + 100});
        check(says(talk.found, FlowCheck::ackBeyondData),
              "data behind an acknowledgement of nothing sent, taken: refused" + named(talk.found));
    }
    {
        Talk talk;
        talk.open();
        talk.them({.flags = ack | psh, .seq = theirs + 200, .ackNumber = ours, .length = 100});
        talk.us({.seq = ours, .ackNumber = theirs, .blocks = {{theirs + 200, theirs + 300}}});
        check(talk.clean(), "a SACK block over what arrived: clean" + named(talk.found));
        talk.them({.flags = ack | psh, .seq = theirs + 400, .ackNumber = ours, .length = 100});
        talk.us({.seq = ours, .ackNumber = theirs, .blocks = {{theirs + 200, theirs + 500}}});
        check(says(talk.found, FlowCheck::ackBeyondData),
              "one over the gap between: refused" + named(talk.found));
    }
    {
        // A copy of the peer's SYN-ACK that the wire held back or doubled, arriving after data: the handshake is
        // known, the data given stays given (fuzz_sim, a held-back SYN-ACK).
        Talk talk;
        talk.open();
        talk.them({.flags = ack | psh, .seq = theirs, .ackNumber = ours, .length = 100});
        talk.them({.flags = syn | ack, .seq = Talk::irs, .ackNumber = ours, .window = 4096});
        talk.us({.seq = ours, .ackNumber = theirs + 100});
        check(talk.clean(),
              "the peer's SYN-ACK again after its data: the data is given still"
                + named(talk.found));
        talk.us({.seq = ours, .ackNumber = theirs + 101});
        check(says(talk.found, FlowCheck::ackBeyondData),
              "and no more: refused" + named(talk.found));
    }
}

void testAnAcknowledgementIsOwedInTime() {
    std::printf(
      "an acknowledgement in time (RFC 9293 section 3.8.6.3 MUST-40, RFC 5681 section 3.2)\n");
    {
        Talk talk;
        talk.open();
        talk.them({.flags = ack | psh, .seq = theirs, .ackNumber = ours, .length = 100});
        talk.after(450ms);
        talk.us({.seq = ours, .ackNumber = theirs + 100});
        check(talk.clean(), "in-order data acknowledged after 450 ms: clean" + named(talk.found));
        talk.them({.flags = ack | psh, .seq = theirs + 100, .ackNumber = ours, .length = 100});
        talk.after(550ms);
        talk.ask();
        check(says(talk.found, FlowCheck::ackNotInTime),
              "after 550 ms, still none: refused" + named(talk.found));
    }
    {
        Talk talk;
        talk.open();
        talk.them({.flags = ack | psh, .seq = theirs + 100, .ackNumber = ours, .length = 100});
        talk.after(30ms);
        talk.us({.seq = ours, .ackNumber = theirs, .blocks = {{theirs + 100, theirs + 200}}});
        check(talk.clean(), "out-of-order data answered within 30 ms: clean" + named(talk.found));
        talk.them({.flags = ack | psh, .seq = theirs + 300, .ackNumber = ours, .length = 100});
        talk.after(100ms);
        talk.us({
          .seq       = ours,
          .ackNumber = theirs,
          .blocks    = {{theirs + 300, theirs + 400}, {theirs + 100, theirs + 200}}
        });
        check(says(talk.found, FlowCheck::ackNotAtOnce),
              "more out of order, answered after 100 ms: refused" + named(talk.found));
    }
    {
        Talk talk;
        talk.open();
        talk.them({.flags = ack | psh, .seq = theirs, .ackNumber = ours, .length = 100});
        talk.us({.seq = ours, .ackNumber = theirs + 100});
        talk.them({.flags = ack | psh, .seq = theirs, .ackNumber = ours, .length = 100});
        talk.after(200ms);
        talk.ask();
        check(says(talk.found, FlowCheck::ackNotAtOnce),
              "a segment all of which it acknowledged before, not answered within 200 ms: refused"
                + named(talk.found));
    }
    {
        Talk talk;
        talk.open();
        talk.them({.flags = ack | psh, .seq = theirs + 100, .ackNumber = ours, .length = 100});
        talk.us({.seq = ours, .ackNumber = theirs, .blocks = {{theirs + 100, theirs + 200}}});
        talk.them({.flags = ack | psh, .seq = theirs, .ackNumber = ours, .length = 100});
        talk.after(200ms);
        talk.ask();
        check(says(talk.found, FlowCheck::ackNotAtOnce),
              "the segment that fills its gap, not answered within 200 ms: refused"
                + named(talk.found));
    }
    {
        // RFC 9293 section 3.8.6.1: "When the receiving TCP peer has a zero window and a segment arrives, it must
        // still send an acknowledgment" - a probe of the window it shut, in order and not old. A window of 100
        // octets, filled.
        Talk talk;
        talk.open(4096, std::nullopt, std::nullopt, 100);
        talk.them({.flags = ack | psh, .seq = theirs, .ackNumber = ours, .length = 100});
        talk.us({.seq = ours, .ackNumber = theirs + 100, .window = 0});
        talk.them({.flags = ack | psh, .seq = theirs + 100, .ackNumber = ours, .length = 1});
        talk.after(30ms);
        talk.us({.seq = ours, .ackNumber = theirs + 100, .window = 0});
        check(talk.clean(),
              "a probe of its shut window answered within 30 ms: clean" + named(talk.found));
        talk.them({.flags = ack | psh, .seq = theirs + 100, .ackNumber = ours, .length = 1});
        talk.after(200ms);
        talk.ask();
        check(says(talk.found, FlowCheck::ackNotAtOnce),
              "a probe of its shut window not answered within 200 ms: refused" + named(talk.found));
    }
    {
        // What the caller says the station dropped for want of room (excuse) it owes nothing for; what it owed
        // before that (checkpoint) it still owes.
        Talk talk;
        talk.open();
        talk.flows.checkpoint();
        talk.them({.flags = ack | psh, .seq = theirs + 100, .ackNumber = ours, .length = 100});
        talk.flows.excuse();
        talk.after(1s);
        talk.ask();
        check(talk.clean(),
              "out of order, dropped for want of room: nothing owed" + named(talk.found));
        talk.them({.flags = ack | psh, .seq = theirs, .ackNumber = ours, .length = 100});
        talk.flows.checkpoint();
        talk.them({.flags = ack | psh, .seq = theirs + 300, .ackNumber = ours, .length = 100});
        talk.flows.excuse();
        talk.after(1s);
        talk.ask();
        check(says(talk.found, FlowCheck::ackNotInTime),
              "what was owed before the dropped segment is owed still" + named(talk.found));
    }
    {
        // Data out of order the station reported nothing of: it may have dropped it, and what comes in order then
        // fills no gap it knows.
        Talk talk;
        talk.open();
        talk.them({.flags = ack | psh, .seq = theirs + 100, .ackNumber = ours, .length = 100});
        talk.us({.seq = ours, .ackNumber = theirs});
        talk.them({.flags = ack | psh, .seq = theirs, .ackNumber = ours, .length = 100});
        talk.after(200ms);
        talk.ask();
        check(talk.clean(), "in order after data it did not report: the delay" + named(talk.found));
    }
    {
        // RFC 9293 section 3.10.7.4, fifth: "if the ACK bit is off, drop the segment and return" - its data is not
        // taken and nothing answers it. Linux drops one before it asks whether it fits the window
        // (tcp_rcv_established, tcp_rcv_state_process: "!th->ack && !th->rst && !th->syn"), so one outside the
        // window is owed nothing either, and its data is not given.
        // themChanged: WireCheck refuses such a frame from the station, not from its peer.
        Talk       talk;
        auto const asIs = [](Bytes bytes) { return bytes; };
        talk.open();
        talk.themChanged({.flags = psh, .seq = theirs, .length = 100}, asIs);
        talk.themChanged({.flags = psh, .seq = theirs + 50000, .length = 100}, asIs);
        talk.after(1s);
        talk.ask();
        check(talk.clean(), "data without the ACK bit, never answered: clean" + named(talk.found));
        talk.us({.seq = ours, .ackNumber = theirs + 100});
        check(says(talk.found, FlowCheck::ackBeyondData),
              "its data acknowledged: refused, it was not given" + named(talk.found));
    }
    {
        // The bounds are the caller's.
        Talk talk{
          FlowCheck::Bounds{.delayedAck = 200ms, .immediateAck = 1ms}
        };
        talk.open();
        talk.them({.flags = ack | psh, .seq = theirs, .ackNumber = ours, .length = 100});
        talk.after(250ms);
        talk.ask();
        check(says(talk.found, FlowCheck::ackNotInTime),
              "with a bound of 200 ms, after 250: refused" + named(talk.found));
    }
    {
        // An address the station gave up (forget): what its connections owed goes with it - those of another
        // address stay judged.
        Talk talk;
        talk.open();
        talk.them({.flags = ack | psh, .seq = theirs, .ackNumber = ours, .length = 100});
        talk.flows.forget({192, 0, 2, 9});
        talk.after(1s);
        talk.ask();
        check(says(talk.found, FlowCheck::ackNotInTime),
              "another address given up: still owed" + named(talk.found));
        Talk gone;
        gone.open();
        gone.them({.flags = ack | psh, .seq = theirs, .ackNumber = ours, .length = 100});
        gone.flows.forget({192, 0, 2, 1});
        gone.after(1s);
        gone.ask();
        check(gone.clean() && gone.flows.known() == 0,
              "its own address given up: nothing owed, forgotten" + named(gone.found));
    }
    {
        // Past the peer's FIN the station acknowledged, the segment text is ignored and a FIN changes nothing (RFC
        // 9293 section 3.10.7.4, seventh and eighth: CLOSE-WAIT, CLOSING, LAST-ACK, TIME-WAIT) - nothing is owed for
        // what is acceptable there. The FIN sent again is old, and answered at once (first).
        Talk talk;
        talk.open();
        talk.them({.flags = ack | fin, .seq = theirs, .ackNumber = ours});
        talk.us({.seq = ours, .ackNumber = theirs + 1});
        talk.them({.flags = ack | psh, .seq = theirs + 1, .ackNumber = ours, .length = 10});
        talk.them({.flags = ack | psh, .seq = theirs, .ackNumber = ours, .length = 10});
        talk.them({.flags = ack | fin, .seq = theirs + 1, .ackNumber = ours});
        // At the right edge the station offered with its acknowledgement of the FIN: Linux takes it (tcp_sequence).
        talk.them({.flags = ack | psh, .seq = theirs + 1 + 4096, .ackNumber = ours, .length = 10});
        talk.after(1s);
        talk.ask();
        check(talk.clean(),
              "past its FIN, acknowledged: data, data over the FIN and a later FIN owe nothing"
                + named(talk.found));
        talk.them({.flags = ack | fin, .seq = theirs, .ackNumber = ours});
        talk.after(200ms);
        talk.ask();
        check(says(talk.found, FlowCheck::ackNotAtOnce),
              "the FIN sent again, not answered within 200 ms: refused" + named(talk.found));
        // Before the station acknowledged the FIN, what follows it is no exception.
        Talk early;
        early.open();
        early.them({.flags = ack | fin, .seq = theirs, .ackNumber = ours});
        early.them({.flags = ack | psh, .seq = theirs + 1, .ackNumber = ours, .length = 10});
        early.after(1s);
        early.ask();
        check(says(early.found, FlowCheck::ackNotInTime),
              "a FIN not acknowledged, data behind it: owed still" + named(early.found));
        // A FIN beyond a gap is not taken: the station's duplicate ACK says so, and data behind the FIN is data out of
        // order, owed at once.
        Talk gap;
        gap.open();
        gap.them({.flags = ack | fin, .seq = theirs + 100, .ackNumber = ours});
        gap.us({.seq = ours, .ackNumber = theirs});
        gap.them({.flags = ack | psh, .seq = theirs + 200, .ackNumber = ours, .length = 10});
        gap.after(200ms);
        gap.ask();
        check(says(gap.found, FlowCheck::ackNotAtOnce),
              "a FIN beyond a gap, answered by a duplicate ACK, data behind it: not answered "
              "within 200 ms, refused"
                + named(gap.found));
        // Nor is a segment past the FIN outside the window: unacceptable, it is answered (first).
        Talk far;
        far.open();
        far.them({.flags = ack | fin, .seq = theirs, .ackNumber = ours});
        far.us({.seq = ours, .ackNumber = theirs + 1});
        far.them({.flags = ack | psh, .seq = theirs + 50000, .ackNumber = ours, .length = 10});
        far.after(200ms);
        far.ask();
        check(says(far.found, FlowCheck::ackNotAtOnce),
              "past its FIN and outside the window, not answered within 200 ms: refused"
                + named(far.found));
    }
    {
        // A reset answers everything; after it nothing is owed.
        Talk talk;
        talk.open();
        talk.them({.flags = ack | psh, .seq = theirs, .ackNumber = ours, .length = 100});
        talk.us({.flags = rst, .seq = ours});
        talk.after(1s);
        talk.ask();
        check(talk.clean() && talk.flows.known() == 0,
              "a reset instead: clean, and forgotten" + named(talk.found));
    }
    {
        // A station that sent nothing but its SYN-ACK may not hold the connection: the acknowledgement of it refused
        // for want of room, and the data behind it. What it owes counts once it answered with something else.
        Talk talk;
        talk.them({.flags = syn, .seq = Talk::irs, .window = 4096});
        talk.us({.flags = syn | ack, .seq = Talk::iss, .ackNumber = theirs, .window = 4096});
        talk.them({.seq = theirs, .ackNumber = ours, .window = 4096});
        talk.them({.flags = ack | psh, .seq = theirs + 1000, .ackNumber = ours, .length = 100});
        talk.after(1s);
        talk.ask();
        check(talk.clean(),
              "passive, nothing sent since its SYN-ACK: nothing judged" + named(talk.found));
        talk.us({.seq = ours, .ackNumber = theirs, .window = 4096});
        talk.them({.flags = ack | psh, .seq = theirs + 1000, .ackNumber = ours, .length = 100});
        talk.after(1s);
        talk.ask();
        check(says(talk.found, FlowCheck::ackNotAtOnce),
              "once it answered, the same out of order again, not answered: refused"
                + named(talk.found));
    }
    {
        // In SYN-RECEIVED a SYN of the peer's with another sequence number, outside the window: answered with the
        // acknowledgement of the first SYN and dropped (RFC 9293 section 3.10.7.4, first). The handshake stays the
        // first SYN's.
        Talk talk;
        talk.them({.flags = syn, .seq = Talk::irs, .window = 4096});
        talk.us({.flags = syn | ack, .seq = Talk::iss, .ackNumber = theirs, .window = 4096});
        talk.them({.flags = syn, .seq = Talk::irs - 1000, .window = 4096});
        talk.us({.seq = ours, .ackNumber = theirs, .window = 4096});
        talk.them({.flags = ack | psh, .seq = theirs, .ackNumber = ours, .length = 100});
        talk.us({.seq = ours, .ackNumber = theirs + 100, .window = 4096});
        check(talk.clean(),
              "SYN-RECEIVED, a SYN outside the window answered for the first SYN: clean"
                + named(talk.found));
    }
    {
        // Or the station starts over with it: its next SYN-ACK acknowledges the new SYN, and from then on the
        // sequence numbers are the new SYN's.
        Talk                    talk;
        constexpr std::uint32_t again = Talk::irs + 70000;
        talk.them({.flags = syn, .seq = Talk::irs, .window = 4096});
        talk.us({.flags = syn | ack, .seq = Talk::iss, .ackNumber = theirs, .window = 4096});
        talk.them({.flags = syn, .seq = again, .window = 4096});
        talk.us({.flags = syn | ack, .seq = Talk::iss, .ackNumber = again + 1, .window = 4096});
        talk.them({.seq = again + 1, .ackNumber = ours, .window = 4096});
        talk.them({.flags = ack | psh, .seq = again + 1, .ackNumber = ours, .length = 100});
        talk.us({.seq = ours, .ackNumber = again + 101, .window = 4096});
        check(talk.clean(),
              "SYN-RECEIVED, a new SYN taken by a new SYN-ACK: clean" + named(talk.found));
        talk.us({.seq = ours, .ackNumber = again + 201, .window = 4096});
        check(says(talk.found, FlowCheck::ackBeyondData),
              "then an acknowledgement beyond what it was given: refused" + named(talk.found));
    }
}

// RFC 7323 section 5.3, R1: a segment whose TSval is older than TS.Recent is not acceptable - its window with it. The
// window the station may fill is the one the newer segment offered.
// RFC 1122 section 2.3.2.2, RFC 4861 section 7.2.2: a station without its peer's hardware address keeps the packet
// until its question is answered, and sends it then. An answer owed at once waits with it - asked of every station;
// a question to the peer alone is the probe of an address it holds and sends with - and is owed at once after the
// answer, or after a segment the station sent there.
// RFC 5961 section 5.2: data whose acknowledgement lies more than the largest window behind SND.UNA may be discarded,
// its answer one of those section 7 limits: owed, unless the last of them went out a moment ago.
void testTheLimitHoldsAnAnswerBack() {
    std::printf("an acknowledgement from too far behind SND.UNA (RFC 5961 sections 5.2 and 7)\n");
    enum class Before : std::uint8_t { nothing, refusal, longAgo, ordinary, refusalOfAnother };

    struct Case {
        char const*   what;
        Before        before;
        std::uint32_t behind;
        bool          owed;
    };

    for(auto const& [what, before, behind, owed] :
        {
          Case{                       "the first of them",          Before::nothing, 2000,  true},
          Case{      "100 ms after the answer to another",          Before::refusal, 2000, false},
          Case{                         "600 ms after it",          Before::longAgo, 2000,  true},
          Case{"100 ms after an ordinary acknowledgement",         Before::ordinary, 2000,  true},
          Case{             "one window behind, not more",          Before::refusal, 1000,  true},
          Case{     "100 ms after the answer to a repeat", Before::refusalOfAnother, 2000,  true},
    })
    {
        Talk talk;
        talk.open(1000);
        for(std::uint32_t at = 0; at < 2000; at += 1000) {
            talk.us({.flags = ack | psh, .seq = ours + at, .ackNumber = theirs, .length = 1000});
            talk.them({.seq = theirs, .ackNumber = ours + at + 1000, .window = 1000});
        }
        // In order, 100 octets of data - and all of it a repeat of what the station holds.
        std::uint32_t next = theirs;
        if(before != Before::nothing) {
            bool const refused = before == Before::refusal || before == Before::longAgo;
            talk.them({.flags     = ack | psh,
                       .seq       = theirs,
                       .ackNumber = refused ? ours : ours + 2000,
                       .window    = 1000,
                       .length    = 100});
            if(!refused) { next += 100; }
            talk.us({.seq = ours + 2000, .ackNumber = next});
            if(before == Before::refusalOfAnother) {
                talk.them({.flags     = ack | psh,
                           .seq       = theirs,
                           .ackNumber = ours + 2000,
                           .window    = 1000,
                           .length    = 50});
                talk.us({.seq = ours + 2000, .ackNumber = next});
            }
            talk.after(before == Before::longAgo ? 600ms : 100ms);
        }
        talk.them({.flags     = ack | psh,
                   .seq       = next,
                   .ackNumber = ours + 2000 - behind,
                   .window    = 1000,
                   .length    = 100});
        talk.after(600ms);
        talk.ask();
        check(owed ? says(talk.found, FlowCheck::ackNotInTime) : talk.clean(),
              std::string{what} + (owed ? ": unanswered, refused" : ": unanswered, clean")
                + named(talk.found));
    }
}

void testAnAnswerWaitsForTheAddress() {
    std::printf(
      "an answer that waits for the peer's hardware address (RFC 1122 section 2.3.2.2)\n");
    for(bool const ipv6 : {false, true}) {
        std::string const family = ipv6 ? "IPv6: " : "IPv4: ";
        // The question to every station, the same to the peer alone, the answer to it, and frames that do not
        // answer it (others, below).
        Bytes const question
          = ipv6 ? ndp(135, 2, true) : arp(1, everyone, stationMac, 1, 2, unknown);
        Bytes const probe = ipv6 ? ndp(135, 2, false) : arp(1, peerMac, stationMac, 1, 2, unknown);
        Bytes const answer
          = ipv6 ? ndp(136, 2, false) : arp(2, stationMac, peerMac, 2, 1, stationMac);
        // Every answer: for an INCOMPLETE entry an Advertisement with the Solicited flag clear is one too, to the
        // station or to all nodes (RFC 4861 section 7.2.5: the flag picks REACHABLE or STALE only).
        using Others = std::vector<std::pair<char const*, Bytes>>;
        Others const answers
          = ipv6 ? Others{{"a Solicited Advertisement", answer},
                          {"an Advertisement not Solicited", ndp(136, 2, false, 0x20)},
                          {"an Advertisement to all nodes", ndp(136, 2, true, 0x20)}}
                 : Others{{"an ARP reply", answer}};
        // An ARP reply to another address or hardware address (one of a group too), or naming a group hardware
        // address (RFC 1812 section 3.3.2) or none; an Advertisement Solicited to a group, one to all nodes at
        // another station's hardware address (the station's link does not take it), one whose checksum is wrong,
        // one with a hop limit of 254 (RFC 4861 section 7.1.2), one without the target's link-layer address (only
        // the source's, section 4.6.1).
        auto const changed = [](Bytes bytes, std::size_t at, std::uint8_t to) {
            bytes[at] = std::byte{to};
            return bytes;
        };
        auto const toAnother = [](Bytes bytes) {
            std::ranges::transform(peerMac, bytes.begin(), [](std::uint8_t octet) {
                return std::byte{octet};
            });
            return bytes;
        };
        Others const others
          = ipv6 ? Others{{"Solicited to all nodes", ndp(136, 2, true)},
                          {"to all nodes at another hardware address", toAnother(ndp(136, 2, true, 0x20))},
                          {"with its checksum wrong", changed(answer, 14 + 40 + 5, 1)},
                          {"with hop limit 254", changed(answer, 14 + 7, 254)},
                          {"of IP version 4", changed(answer, 14, 0x40)},
                          {"without the target's link-layer address", ndp(136, 2, false, 0x60, 1)}}
                 : Others{{"to another address", arp(2, stationMac, peerMac, 2, 3, stationMac)},
                          {"to another hardware address", arp(2, peerMac, peerMac, 2, 1, stationMac)},
                          {"to the hardware address of all IPv6 nodes",
                           arp(2, allNodesHardware, peerMac, 2, 1, stationMac)},
                          {"naming a group address", changed(answer, 14 + 8, 0x03)},
                          {"naming no station (00:00:00:00:00:00)",
                           arp(2, stationMac, unknown, 2, 1, stationMac)}};
        // A segment all of which the station acknowledged before: owed an answer at once.
        auto const repeat = [&](Talk& talk) {
            talk.open(4096, std::nullopt, std::nullopt, 4096, ipv6);
            talk.them({.flags = ack | psh, .seq = theirs, .ackNumber = ours, .length = 100});
            talk.us({.seq = ours, .ackNumber = theirs + 100});
            talk.them({.flags = ack | psh, .seq = theirs, .ackNumber = ours, .length = 100});
        };
        {
            Talk talk;
            repeat(talk);
            talk.neighbor(question, true);
            talk.after(1s);
            talk.ask();
            talk.neighbor(answer, false);
            talk.us({.seq = ours, .ackNumber = theirs + 100});
            check(talk.clean(),
                  family + "a second unanswered, then answered as the peer's address came: clean"
                    + named(talk.found));
        }
        for(auto const& [what, given] : answers) {
            Talk talk;
            repeat(talk);
            talk.neighbor(question, true);
            talk.neighbor(given, false);
            talk.after(200ms);
            talk.ask();
            check(says(talk.found, FlowCheck::ackNotAtOnce),
                  family + "not answered within 200 ms of " + what + ": refused"
                    + named(talk.found));
        }
        {
            Talk talk;
            repeat(talk);
            talk.neighbor(probe, true);
            talk.after(200ms);
            talk.ask();
            check(says(talk.found, FlowCheck::ackNotAtOnce),
                  family + "a question to the peer alone (a probe) excuses nothing: refused"
                    + named(talk.found));
        }
        for(auto const& [what, other] : others) {
            Talk talk;
            repeat(talk);
            talk.neighbor(question, true);
            talk.neighbor(other, false);
            talk.after(200ms);
            talk.ask();
            check(talk.clean(),
                  family + "an answer " + what + " answers no question: still waiting"
                    + named(talk.found));
        }
        {
            Talk talk;
            repeat(talk);
            talk.neighbor(question, true);
            talk.after(200ms);
            talk.ask();
            talk.neighbor(answer, false);
            talk.after(200ms);
            talk.ask();
            check(says(talk.found, FlowCheck::ackNotAtOnce),
                  family + "then the answer, and no segment within 200 ms: refused"
                    + named(talk.found));
        }
        {
            Talk talk;
            repeat(talk);
            talk.neighbor(question, true);
            talk.us({.seq = ours, .ackNumber = theirs + 100});
            talk.them({.flags = ack | psh, .seq = theirs, .ackNumber = ours, .length = 100});
            talk.after(200ms);
            talk.ask();
            check(
              says(talk.found, FlowCheck::ackNotAtOnce),
              family
                + "a segment sent to the peer ends the wait: the next repeat unanswered, refused"
                + named(talk.found));
        }
        {
            // Without a question, what the station sends on another connection to the peer moves no deadline.
            Talk talk;
            repeat(talk);
            constexpr std::uint16_t other = 49201;
            talk.us({.flags = syn, .seq = Talk::iss, .stationPort = other});
            talk.them(
              {.flags = syn | ack, .seq = Talk::irs, .ackNumber = ours, .stationPort = other});
            for(std::uint32_t sent = 0; sent < 2000; sent += 100) {
                talk.us({.flags       = ack | psh,
                         .seq         = ours + sent,
                         .ackNumber   = theirs,
                         .length      = 100,
                         .stationPort = other});
                talk.after(9ms);
            }
            talk.ask();
            check(says(talk.found, FlowCheck::ackNotAtOnce),
                  family + "segments on another connection, no question: the repeat still refused"
                    + named(talk.found));
        }
        {
            // No answer to any question: the resolution failed and the packets that waited are gone (RFC 4861
            // section 7.2.2). What is given after that is owed an answer as before.
            Talk talk;
            repeat(talk);
            talk.neighbor(question, true);
            talk.after(3s);
            talk.flows.gaveUp();
            talk.after(1s);
            talk.neighbor(answer, false);
            talk.after(200ms);
            talk.ask();
            check(talk.clean(),
                  family + "the resolution given up, the answer with it, another one later: clean"
                    + named(talk.found));
            talk.them({.flags = ack | psh, .seq = theirs, .ackNumber = ours, .length = 100});
            talk.after(200ms);
            talk.ask();
            check(says(talk.found, FlowCheck::ackNotAtOnce),
                  family + "the next repeat unanswered: refused" + named(talk.found));
        }
        {
            Talk talk;
            repeat(talk);
            talk.flows.gaveUp();
            talk.after(200ms);
            talk.ask();
            check(says(talk.found, FlowCheck::ackNotAtOnce),
                  family + "a resolution given up, none of the peer's address: refused"
                    + named(talk.found));
        }
        {
            Talk talk;
            repeat(talk);
            talk.after(200ms);
            talk.neighbor(question, true);
            check(says(talk.found, FlowCheck::ackNotAtOnce),
                  family + "a question asked after the answer was due excuses nothing: refused"
                    + named(talk.found));
        }
    }
}

void testAnOldTimestampOffersNoWindow() {
    std::printf("a timestamp older than TS.Recent (RFC 7323 section 5.3)\n");
    Talk talk;
    talk.us({.flags = syn, .seq = Talk::iss, .tsVal = 7});
    talk.them(
      {.flags = syn | ack, .seq = Talk::irs, .ackNumber = ours, .window = 1000, .tsVal = 100});
    talk.us({.seq = ours, .ackNumber = theirs, .tsVal = 8});
    talk.them({.seq = theirs, .ackNumber = ours, .window = 1000, .tsVal = 200});
    talk.them({.seq = theirs, .ackNumber = ours, .window = 5000, .tsVal = 150});
    talk.us({.flags = ack | psh, .seq = ours, .ackNumber = theirs, .length = 1400, .tsVal = 9});
    check(says(talk.found, FlowCheck::pastTheWindow),
          "the window of the older one is not the peer's: 1400 octets refused" + named(talk.found));
}

// A segment the station refuses, with a newer TSval - a repeat of data whose acknowledgement still waits in the
// driver's ring, or one that acknowledges too far back -, then one the peer sent before that with a wider window: older
// than the refused one, not than TS.Recent, which a refused segment leaves as it was (RFC 7323 section 5.3: R2 before
// R3).
void testARefusedSegmentLeavesTsRecent() {
    std::printf("TS.Recent behind a segment refused in the same run (RFC 7323 section 5.3)\n");
    for(bool const repeat : {true, false}) {
        Talk talk;
        talk.us({.flags = syn, .seq = Talk::iss, .tsVal = 7});
        talk.them(
          {.flags = syn | ack, .seq = Talk::irs, .ackNumber = ours, .window = 1000, .tsVal = 100});
        talk.us({.seq = ours, .ackNumber = theirs, .tsVal = 8});
        for(std::uint32_t at = 0; at < 2000; at += 1000) {
            talk.us({.flags     = ack | psh,
                     .seq       = ours + at,
                     .ackNumber = theirs,
                     .length    = 1000,
                     .tsVal     = 9});
            talk.them({.seq = theirs, .ackNumber = ours + at + 1000, .window = 1000, .tsVal = 150});
        }
        talk.them({.flags     = ack | psh,
                   .seq       = theirs,
                   .ackNumber = ours + 2000,
                   .window    = 1000,
                   .length    = 100,
                   .tsVal     = 200});
        if(repeat) {
            talk.them({.flags     = ack | psh,
                       .seq       = theirs,
                       .ackNumber = ours + 2000,
                       .window    = 1000,
                       .length    = 50,
                       .tsVal     = 220});
        } else {
            // Two windows behind SND.UNA: discarded (RFC 5961 section 5.2).
            talk.us({.seq = ours + 2000, .ackNumber = theirs + 100, .tsVal = 10});
            talk.them({.flags     = ack | psh,
                       .seq       = theirs + 100,
                       .ackNumber = ours,
                       .window    = 1000,
                       .length    = 100,
                       .tsVal     = 220});
        }
        talk.them({.seq = theirs + 100, .ackNumber = ours + 2000, .window = 3000, .tsVal = 210});
        talk.us({.flags     = ack | psh,
                 .seq       = ours + 2000,
                 .ackNumber = theirs + 100,
                 .length    = 1400,
                 .tsVal     = 10});
        check(talk.clean(),
              std::string{repeat ? "behind a repeat" : "behind an acknowledgement too old"}
                + " with a newer timestamp: the wider window is the peer's, 1400 octets clean"
                + named(talk.found));
    }
}

// RFC 7323 section 4.3 (2) as written moves TS.Recent for a repeat refused as old too (this stack's
// Tcp::recordRepeat): the segment the peer sent before the repeat and the repeat overtook is older than TS.Recent then,
// and the station drops it by R1, its acknowledgement unread - sending again what that acknowledged is no finding. A
// burst of small writes on a reordering wire showed it (test_sim_tcp, 'small writes, burst').
void testARefusedRepeatMayMoveTsRecent() {
    std::printf(
      "a repeat refused as old and TS.Recent (RFC 7323 section 4.3 (2), appendix H (f)(1))\n");
    enum class Before : std::uint8_t { aRepeat, nothing, dataAhead, repeatAhead, farBehind };
    for(Before const before : {Before::aRepeat,
                               Before::nothing,
                               Before::dataAhead,
                               Before::repeatAhead,
                               Before::farBehind})
    {
        Talk talk;
        talk.us({.flags = syn, .seq = Talk::iss, .tsVal = 7});
        talk.them(
          {.flags = syn | ack, .seq = Talk::irs, .ackNumber = ours, .window = 4000, .tsVal = 100});
        talk.us({.seq = ours, .ackNumber = theirs, .tsVal = 8});
        talk.us({.flags = ack | psh, .seq = ours, .ackNumber = theirs, .length = 1000, .tsVal = 9});
        talk.them({.flags     = ack | psh,
                   .seq       = theirs,
                   .ackNumber = ours,
                   .window    = 4000,
                   .length    = 100,
                   .tsVal     = 200});
        talk.us({.seq = ours + 1000, .ackNumber = theirs + 100, .tsVal = 10});
        // The peer's next segment, acknowledging all 1000 octets, overtaken by one it sent after it: a repeat of the
        // first cut short (ending behind Last.ACK.sent: Linux's tcp_sequence refuses it and records nothing), or the
        // segment after it (out of order: past Last.ACK.sent, it records nothing by either reading) - or that one
        // begun one octet past RCV.NXT and a repeat of it: data the station holds out of order is past
        // Last.ACK.sent too, however far the data it holds reaches. Nor does a "repeat" that begins 2^16 octets or
        // more behind Last.ACK.sent count: no IP datagram carries a segment that long.
        std::uint32_t taken = theirs + 200;
        if(before == Before::aRepeat) {
            talk.them({.flags     = ack | psh,
                       .seq       = theirs,
                       .ackNumber = ours,
                       .window    = 4000,
                       .length    = 60,
                       .tsVal     = 220});
        } else if(before == Before::dataAhead) {
            talk.them({.flags     = ack | psh,
                       .seq       = theirs + 200,
                       .ackNumber = ours,
                       .window    = 4000,
                       .length    = 100,
                       .tsVal     = 220});
            taken = theirs + 300;
        } else if(before == Before::repeatAhead) {
            // The segment after the next one, one octet past RCV.NXT, and a repeat of it, newer than both.
            for(std::uint32_t const tsVal : {215U, 220U}) {
                talk.them({.flags     = ack | psh,
                           .seq       = theirs + 101,
                           .ackNumber = ours,
                           .window    = 4000,
                           .length    = tsVal == 215U ? 99U : 50U,
                           .tsVal     = tsVal});
            }
        } else if(before == Before::farBehind) {
            talk.them({.flags     = ack | psh,
                       .seq       = theirs + 100 - 0x10000U,
                       .ackNumber = ours,
                       .window    = 4000,
                       .length    = 60,
                       .tsVal     = 220});
        }
        talk.them({.flags     = ack | psh,
                   .seq       = theirs + 100,
                   .ackNumber = ours + 1000,
                   .window    = 4000,
                   .length    = 100,
                   .tsVal     = 210});
        // The run ends (the station's acknowledgement), and one more segment of the peer's, acknowledging nothing new:
        // what the station sends after it is judged by what it knew before it.
        talk.us({.seq = ours + 1000, .ackNumber = taken, .tsVal = 11});
        talk.them({.seq = taken, .ackNumber = ours, .window = 4000, .tsVal = 230});
        talk.us({.flags = ack | psh, .seq = ours, .ackNumber = taken, .length = 1000, .tsVal = 12});
        if(before == Before::aRepeat) {
            check(talk.clean(),
                  "behind the repeat, older than it: its acknowledgement may be unread - sent "
                  "again, clean"
                    + named(talk.found));
        } else {
            check(says(talk.found, FlowCheck::resentBelowAck),
                  std::string{before == Before::nothing     ? "without the repeat"
                              : before == Before::dataAhead ? "behind data out of order"
                              : before == Before::farBehind
                                ? "behind a segment 2^16 octets back"
                                : "behind a repeat of data out of order"}
                    + ": what it acknowledged sent again, refused" + named(talk.found));
        }
    }
}

// The same reading drops the segment whole, its window with it (RFC 7323 section 5.3, R1: "drop the segment"; Linux
// v6.12 tcp_validate_incoming discards it by tcp_paws_discard before tcp_ack). A segment the repeat overtook that
// was sent with a higher SEG.SEQ moves SND.WL1 when taken, and the later segment that fills the hole below it - sent
// after it, with the window of its time - no longer sets the window (RFC 9293 section 3.10.7.4: "If (SND.WL1 <
// SEG.SEQ or ..."): dropped, it leaves SND.WL1 where it was, and the window of the segment that fills the hole is
// the peer's. test_sim_tcp 'small writes, burst, scarce' on a reordering wire showed it (IPv6 seed 45; on later
// draws IPv4 seed 789).
// Each rule of updating the window is held to it alone: data out of order ahead of the hole leaves only Linux's open
// it (the acknowledgement moves SND.UNA: tcp_may_update_window) - the dropped segment's window, smaller, shrank it
// there -, an acknowledgement at the right edge of the station's window, which only Linux's tcp_sequence takes,
// leaves only RFC 9293's. And a station that took the segment (Linux records no TSval of a repeat it refused:
// tcp_validate_incoming drops it before tcp_replace_ts_recent) took its window: one that moves the right edge on is
// the peer's under either reading.
void testARefusedRepeatMayDropAWindow() {
    std::printf(
      "a window in a segment the repeat made older than TS.Recent (RFC 7323 section 5.3)\n");
    enum class Shape : std::uint8_t { bothRules, linuxsAlone, rfcsAlone, windowOn, noRepeat };
    for(Shape const shape :
        {Shape::bothRules, Shape::linuxsAlone, Shape::rfcsAlone, Shape::windowOn, Shape::noRepeat})
    {
        Talk talk;
        talk.us({.flags = syn, .seq = Talk::iss, .tsVal = 7});
        talk.them(
          {.flags = syn | ack, .seq = Talk::irs, .ackNumber = ours, .window = 4000, .tsVal = 100});
        talk.us({.seq = ours, .ackNumber = theirs, .tsVal = 8});
        talk.us({.flags = ack | psh, .seq = ours, .ackNumber = theirs, .length = 1000, .tsVal = 9});
        talk.us({.flags     = ack | psh,
                 .seq       = ours + 1000,
                 .ackNumber = theirs,
                 .length    = 1000,
                 .tsVal     = 10});
        for(std::uint32_t at = 0; at < 200; at += 100) {
            talk.them({.flags     = ack | psh,
                       .seq       = theirs + at,
                       .ackNumber = ours,
                       .window    = 4000,
                       .length    = 100,
                       .tsVal     = 200 + at});
            talk.us({.seq = ours + 2000, .ackNumber = theirs + at + 100, .tsVal = 11});
        }
        if(shape == Shape::linuxsAlone) {
            // Out of order, beyond the hole to come, with a small window: SND.WL1 past the segment that fills it,
            // by both rules - RFC 9293's keeps that window then, from whatever SND.UNA the peer acknowledges.
            talk.them({.flags     = ack | psh,
                       .seq       = theirs + 400,
                       .ackNumber = ours,
                       .window    = 1500,
                       .length    = 100,
                       .tsVal     = 300});
            talk.us({.seq       = ours + 2000,
                     .ackNumber = theirs + 200,
                     .blocks    = {{theirs + 400, theirs + 500}},
                     .tsVal     = 12});
        } else if(shape == Shape::rfcsAlone) {
            // At the right edge of the station's window (it offers 4096): Linux's test takes it, RFC 9293's does not
            // - SND.UNA and SND.WL1 moved by Linux's rule alone.
            talk.them(
              {.seq = theirs + 200 + 4096, .ackNumber = ours + 1000, .window = 1200, .tsVal = 300});
            talk.us({.seq = ours + 2000, .ackNumber = theirs + 200, .tsVal = 12});
        }
        // A repeat of octets the station holds, ending behind Last.ACK.sent: refused as old, and by section 4.3 (2)
        // as written TS.Recent moves to its TSval. Then a segment the peer sent before it, past a hole: older.
        if(shape != Shape::noRepeat) {
            talk.them({.flags     = ack | psh,
                       .seq       = theirs + 100,
                       .ackNumber = ours + 1000,
                       .window    = 1200,
                       .length    = 50,
                       .tsVal     = 400});
            talk.us({.seq = ours + 2000, .ackNumber = theirs + 200, .tsVal = 13});
        }
        talk.them({.flags     = ack | psh,
                   .seq       = theirs + 300,
                   .ackNumber = ours + 1000,
                   .window    = shape == Shape::linuxsAlone ? std::uint16_t{400}
                              : shape == Shape::windowOn    ? std::uint16_t{4500}
                                                            : std::uint16_t{1200},
                   .length    = 100,
                   .tsVal     = 390});
        talk.us({.seq       = ours + 2000,
                 .ackNumber = theirs + 200,
                 .blocks    = {{theirs + 300, theirs + 400}},
                 .tsVal     = 14});
        // The hole filled, sent last: its window reaches ours + 4500, past the edge the peer's SYN-ACK offered.
        talk.them({.flags     = ack | psh,
                   .seq       = theirs + 200,
                   .ackNumber = ours + 1000,
                   .window    = 3500,
                   .length    = 100,
                   .tsVal     = 410});
        for(std::uint32_t at = 2000; at < 4400; at += 1200) {
            talk.us({.flags     = ack | psh,
                     .seq       = ours + at,
                     .ackNumber = theirs + 300,
                     .length    = 1200,
                     .tsVal     = 15});
        }
        if(shape == Shape::windowOn) {
            // Into the window of the segment behind the repeat, to ours + 5500: past the hole filler's edge.
            talk.us({.flags     = ack | psh,
                     .seq       = ours + 4400,
                     .ackNumber = theirs + 300,
                     .length    = 1000,
                     .tsVal     = 16});
            check(talk.clean(),
                  "behind the repeat, older than it, a window that moves the right edge on: taken, "
                  "1000 octets more into it, clean"
                    + named(talk.found));
        } else if(shape == Shape::noRepeat) {
            check(says(talk.found, FlowCheck::pastTheWindow),
                  "without the repeat: the window of the segment furthest on is the peer's - 2400 "
                  "octets refused"
                    + named(talk.found));
        } else {
            check(talk.clean(),
                  std::string{shape == Shape::bothRules     ? "by either rule"
                              : shape == Shape::linuxsAlone ? "by Linux's rule alone"
                                                            : "by RFC 9293's rule alone"}
                    + ": behind the repeat, older than it, its window may be unread - 2400 octets "
                      "into the window of the segment that filled the hole, clean"
                    + named(talk.found));
        }
    }
}

// The segment the repeat made older may move the right edge on, and SND.WL1 with it - for a station that took it. One
// that refused it takes the window of a segment sent later that begins before it: a repeat that ends at RCV.NXT, which
// Linux's test and this stack take. Seen in test_sim_tcp 'scarce' on a reordering wire (IPv6 seed 1, on another draw
// of the timing).
void testAWindowMayFollowARefusedOne() {
    std::printf(
      "a window behind one that may have been refused (RFC 7323 section 5.3, RFC 9293 3.10.7.4)\n");
    for(bool const repeat : {true, false}) {
        Talk talk;
        talk.us({.flags = syn, .seq = Talk::iss, .tsVal = 7});
        talk.them(
          {.flags = syn | ack, .seq = Talk::irs, .ackNumber = ours, .window = 1000, .tsVal = 100});
        talk.us({.seq = ours, .ackNumber = theirs, .tsVal = 8});
        talk.us({.flags = ack | psh, .seq = ours, .ackNumber = theirs, .length = 1000, .tsVal = 9});
        for(std::uint32_t at = 0; at < 200; at += 100) {
            talk.them({.flags     = ack | psh,
                       .seq       = theirs + at,
                       .ackNumber = ours + 1000,
                       .window    = 200,
                       .length    = 100,
                       .tsVal     = 200 + at});
            talk.us({.seq = ours + 1000, .ackNumber = theirs + at + 100, .tsVal = 10});
        }
        // Sent again, with a window that opened since: the station holds it and refuses it, but TS.Recent moves.
        if(repeat) {
            talk.them({.flags     = ack | psh,
                       .seq       = theirs + 50,
                       .ackNumber = ours + 1000,
                       .window    = 2000,
                       .length    = 100,
                       .tsVal     = 400});
        }
        // New octets the peer sent before that, the window half as far open: older than TS.Recent now.
        talk.them({.flags     = ack | psh,
                   .seq       = theirs + 200,
                   .ackNumber = ours + 1000,
                   .window    = 1000,
                   .length    = 100,
                   .tsVal     = 390});
        // The end of what it repeats, up to RCV.NXT of a station that refused the new octets.
        talk.them({.flags     = ack | psh,
                   .seq       = theirs + 150,
                   .ackNumber = ours + 1000,
                   .window    = 2000,
                   .length    = 50,
                   .tsVal     = 400});
        talk.us({.flags     = ack | psh,
                 .seq       = ours + 1000,
                 .ackNumber = theirs + (repeat ? 200 : 300),
                 .length    = 1400,
                 .tsVal     = 11});
        if(repeat) {
            check(talk.clean(),
                  "behind the repeat: 1400 octets into the window sent last, clean"
                    + named(talk.found));
        } else {
            check(says(talk.found, FlowCheck::pastTheWindow),
                  "without it the new octets are taken, and their window is the peer's: refused"
                    + named(talk.found));
        }
    }
}

// Last.ACK.sent is the station's, and in a run of segments it was given its acknowledgement of the first may not be
// on the wire yet (a link driver reads several frames before it writes what the stack made of the first): a repeat
// behind what the segments before it in the run filled is at or before Last.ACK.sent and may move TS.Recent by
// section 4.3 (2) as written, though it begins after the last acknowledgement the wire showed. test_sim_tcp 'small
// writes, burst' on a reordering wire showed it (IPv4 seed 78, on another draw of the wire).
void testARepeatInARunMayMoveTsRecent() {
    std::printf("a repeat behind a hole filled in the same run (RFC 7323 section 4.3 (2))\n");
    for(bool const repeat : {true, false}) {
        Talk talk;
        talk.us({.flags = syn, .seq = Talk::iss, .tsVal = 7});
        talk.them(
          {.flags = syn | ack, .seq = Talk::irs, .ackNumber = ours, .window = 4000, .tsVal = 100});
        talk.us({.seq = ours, .ackNumber = theirs, .tsVal = 8});
        talk.us({.flags = ack | psh, .seq = ours, .ackNumber = theirs, .length = 1000, .tsVal = 9});
        talk.us({.flags     = ack | psh,
                 .seq       = ours + 1000,
                 .ackNumber = theirs,
                 .length    = 1000,
                 .tsVal     = 10});
        talk.them({.flags     = ack | psh,
                   .seq       = theirs,
                   .ackNumber = ours,
                   .window    = 4000,
                   .length    = 100,
                   .tsVal     = 200});
        talk.us({.seq = ours + 2000, .ackNumber = theirs + 100, .tsVal = 11});
        talk.them({.flags     = ack | psh,
                   .seq       = theirs + 200,
                   .ackNumber = ours,
                   .window    = 4000,
                   .length    = 100,
                   .tsVal     = 202});
        talk.us({.seq       = ours + 2000,
                 .ackNumber = theirs + 100,
                 .blocks    = {{theirs + 200, theirs + 300}},
                 .tsVal     = 12});
        // One run: the hole filled (the station acknowledges up to theirs + 300 at once), a repeat of octets it now
        // holds, and a segment the peer sent before the repeat, acknowledging all it sent.
        talk.them({.flags     = ack | psh,
                   .seq       = theirs + 100,
                   .ackNumber = ours + 1000,
                   .window    = 4000,
                   .length    = 100,
                   .tsVal     = 203});
        if(repeat) {
            talk.them({.flags     = ack | psh,
                       .seq       = theirs + 200,
                       .ackNumber = ours + 1000,
                       .window    = 4000,
                       .length    = 50,
                       .tsVal     = 210});
        }
        talk.them({.flags     = ack | psh,
                   .seq       = theirs + 300,
                   .ackNumber = ours + 2000,
                   .window    = 4000,
                   .length    = 100,
                   .tsVal     = 205});
        talk.us({.seq = ours + 2000, .ackNumber = theirs + 400, .tsVal = 13});
        // The next run, and the station's timeout: it sends again the first octet it holds unacknowledged.
        talk.them({.flags     = ack | psh,
                   .seq       = theirs + 500,
                   .ackNumber = ours + 2000,
                   .window    = 4000,
                   .length    = 50,
                   .tsVal     = 206});
        talk.us({.seq       = ours + 2000,
                 .ackNumber = theirs + 400,
                 .blocks    = {{theirs + 500, theirs + 550}},
                 .tsVal     = 14});
        talk.us({.flags     = ack | psh,
                 .seq       = ours + 1000,
                 .ackNumber = theirs + 400,
                 .length    = 1000,
                 .tsVal     = 15});
        if(repeat) {
            check(talk.clean(),
                  "behind the repeat in the run, older than it: its acknowledgement may be unread "
                  "- sent again, clean"
                    + named(talk.found));
        } else {
            check(says(talk.found, FlowCheck::resentBelowAck),
                  "without the repeat: what it acknowledged sent again, refused"
                    + named(talk.found));
        }
    }
}

// A segment older than TS.Recent is refused, and owed an acknowledgement in reply of its own (RFC 7323 section 5.3,
// R1; Linux v6.12 tcp_validate_incoming: tcp_paws_discard, then tcp_send_dupack) - the same acknowledgement and window
// as the one before when nothing changed. A link driver that writes late still holds that answer when the peer's next
// segment comes, after the station's acknowledgement of everything it was given is on the wire: the next run does not
// forgive it. Not for longer than an answer may take (Bounds::immediateAck), nor for a segment that is taken. Seen in
// test_sim_ring_radio, `theRadiosStagingRing` (a window update, then the answer to a reordered older pure ACK). The
// update, made before the segment came, is no answer to it: it leaves the answer owed, in the same run too.
void testARefusalIsAnsweredAfterTheRun() {
    std::printf(
      "the answer to a segment refused as old, after the run (RFC 7323 section 5.3, R1)\n");
    enum class Then : std::uint8_t { refused, taken, late };
    for(Then const then : {Then::refused, Then::taken, Then::late}) {
        Talk talk;
        talk.us({.flags = syn, .seq = Talk::iss, .tsVal = 7});
        talk.them(
          {.flags = syn | ack, .seq = Talk::irs, .ackNumber = ours, .window = 4000, .tsVal = 100});
        talk.us({.seq = ours, .ackNumber = theirs, .tsVal = 8});
        talk.us({.flags = ack | psh, .seq = ours, .ackNumber = theirs, .length = 1000, .tsVal = 9});
        talk.them({.flags     = ack | psh,
                   .seq       = theirs,
                   .ackNumber = ours,
                   .window    = 4000,
                   .length    = 100,
                   .tsVal     = 200});
        talk.us({.seq = ours + 1000, .ackNumber = theirs + 100, .window = 3996, .tsVal = 10});
        // One run: the peer's acknowledgements of the station's data, overtaken on the way - the older one second.
        talk.them({.seq = theirs + 100, .ackNumber = ours + 1000, .window = 4000, .tsVal = 205});
        talk.them({.seq       = theirs + 100,
                   .ackNumber = ours + 500,
                   .window    = 4000,
                   .tsVal     = then == Then::taken ? 207U : 203U});
        talk.us({.flags     = ack | psh,
                 .seq       = ours + 1000,
                 .ackNumber = theirs + 100,
                 .window    = 3996,
                 .length    = 100,
                 .tsVal     = 11});
        if(then == Then::late) { talk.after(100ms); }
        // The next run: the station reads it before it writes the window update and the answer it owes.
        talk.them({.seq = theirs + 100, .ackNumber = ours + 1100, .window = 4000, .tsVal = 208});
        talk.us({.seq = ours + 1100, .ackNumber = theirs + 100, .window = 8192, .tsVal = 12});
        talk.us({.seq = ours + 1100, .ackNumber = theirs + 100, .window = 8192, .tsVal = 12});
        switch(then) {
        case Then::refused:
            check(talk.clean(),
                  "a window update, then the answer to the segment refused as old: clean"
                    + named(talk.found));
            talk.us({.seq = ours + 1100, .ackNumber = theirs + 100, .window = 8192, .tsVal = 12});
            check(says(talk.found, FlowCheck::repeatedAck),
                  "and a third for two segments: refused" + named(talk.found));
            break;
        case Then::taken:
            check(says(talk.found, FlowCheck::repeatedAck),
                  "an old acknowledgement taken (not older than TS.Recent) is owed nothing: the "
                  "second refused"
                    + named(talk.found));
            break;
        case Then::late:
            check(says(talk.found, FlowCheck::repeatedAck),
                  "the answer later than an answer may take: refused" + named(talk.found));
            break;
        }
    }
    {
        // The refused segment alone, the window update still in the driver's ring when it was read.
        Talk talk;
        talk.open();
        talk.them({.flags = ack | psh, .seq = theirs, .ackNumber = ours, .length = 100});
        talk.us({.flags = ack | psh, .seq = ours, .ackNumber = theirs + 100, .length = 100});
        talk.them({.seq = theirs + 50000, .ackNumber = ours});
        talk.us({.seq = ours + 100, .ackNumber = theirs + 100, .window = 8192});
        talk.us({.seq = ours + 100, .ackNumber = theirs + 100, .window = 8192});
        check(talk.clean(),
              "a window update, then the answer to a segment refused alone: clean"
                + named(talk.found));
        talk.us({.seq = ours + 100, .ackNumber = theirs + 100, .window = 8192});
        check(says(talk.found, FlowCheck::repeatedAck),
              "and once more: refused" + named(talk.found));
    }
    {
        // Answered beside a segment that may be answered as well - an acknowledgement from behind SND.UNA -: the
        // answer that says nothing new is the refused one's, and what else the run was owed ends with it.
        Talk talk;
        talk.open();
        talk.them({.flags = ack | psh, .seq = theirs, .ackNumber = ours, .length = 100});
        talk.us({.flags = ack | psh, .seq = ours, .ackNumber = theirs + 100, .length = 100});
        talk.them({.seq = theirs + 100, .ackNumber = ours + 50});
        talk.them({.seq = theirs + 100, .ackNumber = ours + 20});
        talk.them({.seq = theirs + 50000, .ackNumber = ours});
        talk.us({.seq = ours + 100, .ackNumber = theirs + 100});
        talk.us({.flags = ack | psh, .seq = ours + 100, .ackNumber = theirs + 100, .length = 100});
        talk.them({.seq = theirs + 100, .ackNumber = ours + 200});
        talk.us({.seq = ours + 200, .ackNumber = theirs + 100, .window = 8192});
        talk.us({.seq = ours + 200, .ackNumber = theirs + 100, .window = 8192});
        check(says(talk.found, FlowCheck::repeatedAck),
              "a refusal answered beside another segment's answer, then the next run's update "
              "twice: refused"
                + named(talk.found));
    }
    {
        // Answered in its own run, a refusal is owed nothing more after it.
        Talk talk;
        talk.open();
        talk.them({.flags = ack | psh, .seq = theirs, .ackNumber = ours, .length = 100});
        talk.us({.seq = ours, .ackNumber = theirs + 100});
        talk.them({.seq = theirs + 50000, .ackNumber = ours});
        talk.us({.seq = ours, .ackNumber = theirs + 100});
        talk.us({.flags = ack | psh, .seq = ours, .ackNumber = theirs + 100, .length = 100});
        talk.them({.seq = theirs + 100, .ackNumber = ours + 100});
        talk.us({.seq = ours + 100, .ackNumber = theirs + 100, .window = 8192});
        talk.us({.seq = ours + 100, .ackNumber = theirs + 100, .window = 8192});
        check(says(talk.found, FlowCheck::repeatedAck),
              "a refusal answered before the next run, then two answers to one segment: refused"
                + named(talk.found));
    }
    {
        // A copy of the peer's SYN-ACK is a segment the station cannot take (RFC 9293 section 3.10.7.4, first): its
        // answer too.
        Talk talk;
        talk.open();
        talk.them({.flags = ack | psh, .seq = theirs, .ackNumber = ours, .length = 100});
        talk.us({.seq = ours, .ackNumber = theirs + 100});
        talk.them({.flags = syn | ack, .seq = Talk::irs, .ackNumber = ours, .window = 4096});
        talk.us({.flags = ack | psh, .seq = ours, .ackNumber = theirs + 100, .length = 100});
        talk.them({.seq = theirs + 100, .ackNumber = ours + 100});
        talk.us({.seq = ours + 100, .ackNumber = theirs + 100, .window = 8192});
        talk.us({.seq = ours + 100, .ackNumber = theirs + 100, .window = 8192});
        check(talk.clean(),
              "a SYN-ACK again, then the next run: a window update and its answer, clean"
                + named(talk.found));
    }
    {
        // The copy begins its run itself: read with what came later than an answer may take, the run's answers are
        // owed all the same.
        Talk talk;
        talk.open();
        talk.us({.flags = ack | psh, .seq = ours, .ackNumber = theirs, .length = 100});
        talk.them({.flags = syn | ack, .seq = Talk::irs, .ackNumber = ours, .window = 4096});
        talk.after(100ms);
        talk.them(
          {.flags = ack | psh, .seq = theirs + 100, .ackNumber = ours + 100, .length = 100});
        talk.us({.seq = ours + 100, .ackNumber = theirs});
        talk.us({.seq = ours + 100, .ackNumber = theirs});
        check(talk.clean(),
              "a SYN-ACK again, data out of order later in the same run, the same answer twice, "
              "one for each: clean"
                + named(talk.found));
    }
    {
        // And a segment outside the window (RFC 9293 section 3.10.7.4, first).
        Talk talk;
        talk.open();
        talk.them({.flags = ack | psh, .seq = theirs, .ackNumber = ours, .length = 100});
        talk.us({.seq = ours, .ackNumber = theirs + 100});
        talk.them({.seq = theirs + 50000, .ackNumber = ours});
        talk.us({.flags = ack | psh, .seq = ours, .ackNumber = theirs + 100, .length = 100});
        talk.them({.seq = theirs + 100, .ackNumber = ours + 100});
        talk.us({.seq = ours + 100, .ackNumber = theirs + 100, .window = 8192});
        talk.us({.seq = ours + 100, .ackNumber = theirs + 100, .window = 8192});
        check(talk.clean(),
              "a segment outside the window, then the next run: a window update and its answer, "
              "clean"
                + named(talk.found));
    }
}

// What the station was given counts when the station took it: by its checksums. A bit flipped where a checksum covers
// it makes the frame no evidence - the window it offered is not the peer's; one flipped in the padding behind a short
// frame, which no checksum covers, leaves it evidence (no host may send such padding, and a stack takes it all the
// same).
void testAFrameCountsByItsChecksums() {
    std::printf("a frame the wire changed\n");
    for(bool const ipv6 : {false, true}) {
        Talk talk;
        talk.open(1000, std::nullopt, std::nullopt, 4096, ipv6);
        talk.themChanged({.seq = theirs, .ackNumber = ours, .window = 3000}, [](Bytes bytes) {
            bytes.back() ^= std::byte{0x01};
            return bytes;
        });
        talk.us({.flags = ack | psh, .seq = ours, .ackNumber = theirs, .length = 1400});
        check(says(talk.found, FlowCheck::pastTheWindow),
              std::string{ipv6 ? "IPv6" : "IPv4"}
                + ": a window update with a bit flipped is not the peer's" + named(talk.found));
    }
    {
        // A bit flipped in an IPv6 header's version field, which no checksum covers: the station drops it.
        Talk talk;
        talk.open(4096, std::nullopt, std::nullopt, 4096, true);
        talk.themChanged({.flags = ack | fin, .seq = theirs, .ackNumber = ours}, [](Bytes bytes) {
            bytes[14] ^= std::byte{0x80};
            return bytes;
        });
        talk.after(1s);
        talk.ask();
        check(talk.clean(),
              "a FIN in an IPv6 packet of another version is owed no answer" + named(talk.found));
    }
    {
        // To another hardware address: the station's link drops it.
        Talk talk;
        talk.open(1000);
        talk.themChanged({.seq = theirs, .ackNumber = ours, .window = 3000}, [](Bytes bytes) {
            bytes[5] ^= std::byte{0x10};
            return bytes;
        });
        talk.us({.flags = ack | psh, .seq = ours, .ackNumber = theirs, .length = 1400});
        check(says(talk.found, FlowCheck::pastTheWindow),
              "a window update to another hardware address is not the peer's" + named(talk.found));
    }
    Talk talk;
    talk.open(1000);
    talk.themChanged({.seq = theirs, .ackNumber = ours, .window = 3000}, [](Bytes const& built) {
        Bytes bytes{built};
        bytes.resize(60, std::byte{0});   // a minimum frame: padding behind the 54 octets
        bytes.back() = std::byte{0x80};
        return bytes;
    });
    talk.us({.flags = ack | psh, .seq = ours, .ackNumber = theirs, .length = 1400});
    check(talk.clean(), "one with a bit set in its padding is" + named(talk.found));
}

// As it is made (Bounds::asMade), and yet not: a segment parked behind the question for the peer's hardware address is
// handed on when the answer comes (NeighborCache), made before what the station was given meanwhile.
void testWhatWaitedForTheAddressWasMadeBefore() {
    std::printf("what waited for the peer's hardware address, shown as it is made\n");
    for(bool const ipv6 : {false, true}) {
        std::string const family = ipv6 ? "IPv6: " : "IPv4: ";
        Bytes const       question
          = ipv6 ? ndp(135, 2, true) : arp(1, everyone, stationMac, 1, 2, unknown);
        Bytes const answer
          = ipv6 ? ndp(136, 2, false) : arp(2, stationMac, peerMac, 2, 1, stationMac);
        // Data sent, the question while its acknowledgement is under way, and what `then` does.
        auto const run = [&](auto&& then) {
            Talk talk{FlowCheck::Bounds{.asMade = true}};
            talk.open(4096, std::nullopt, std::nullopt, 4096, ipv6);
            Segment const data{.flags = ack | psh, .seq = ours, .ackNumber = theirs, .length = 100};
            Segment const acknowledged{.seq = theirs, .ackNumber = ours + 100};
            talk.us(data);
            then(talk, data, acknowledged);
            return talk.found;
        };
        auto const parked = run([&](Talk& talk, Segment const& data, Segment const& acknowledged) {
            talk.neighbor(question, true);
            talk.them(acknowledged);
            talk.neighbor(answer, false);
            talk.us(data);
        });
        check(!parked,
              family + "sent again behind the acknowledgement as the address came: clean"
                + named(parked));
        auto const early = run([&](Talk& talk, Segment const& data, Segment const& acknowledged) {
            talk.neighbor(question, true);
            talk.them(acknowledged);
            talk.us(data);
        });
        check(!early,
              family + "or without an answer seen (the peer's own question says it too): clean"
                + named(early));
        auto const later = run([&](Talk& talk, Segment const& data, Segment const& acknowledged) {
            talk.neighbor(question, true);
            talk.neighbor(answer, false);
            talk.them(acknowledged);
            talk.us(data);
        });
        check(says(later, FlowCheck::resentBelowAck),
              family + "sent again behind one given after the address came: refused"
                + named(later));
        auto const none = run([&](Talk& talk, Segment const& data, Segment const& acknowledged) {
            talk.them(acknowledged);
            talk.us(data);
        });
        check(says(none, FlowCheck::resentBelowAck),
              family + "and with no question asked: refused" + named(none));
    }
}

// Whether there was anything to judge.
void testItSaysWhetherItSawAConnection() {
    std::printf("whether there was anything to judge\n");
    Talk both;
    check(both.flows.judged() == 0 && !both.flows.blind(),
          "nothing sent: nothing judged, not blind");
    both.open();
    check(both.flows.judged() == 1 && !both.flows.blind(),
          "behind a handshake seen both ways a segment is judged");
    Talk deaf;
    deaf.us({.flags = syn, .seq = Talk::iss});
    check(!deaf.flows.blind(), "a SYN alone, nobody answers: not blind");
    deaf.us({.seq = ours, .ackNumber = theirs});
    deaf.us({.flags = ack | psh, .seq = ours, .ackNumber = theirs, .length = 100});
    check(deaf.clean() && deaf.flows.judged() == 0 && deaf.flows.blind(),
          "the peer's segments not shown: nothing judged, and it says so");
    // A half-open connection and a reset the station refuses (RFC 5961 section 3.2): its challenge ACK stands behind a
    // connection the check gave up with the reset.
    Talk halfOpen;
    halfOpen.them({.flags = syn, .seq = Talk::irs});
    halfOpen.us({.flags = syn | ack, .seq = Talk::iss, .ackNumber = theirs});
    halfOpen.them({.flags = rst, .seq = theirs + 100});
    halfOpen.us({.seq = ours, .ackNumber = theirs});
    check(halfOpen.clean() && halfOpen.flows.judged() == 0 && !halfOpen.flows.blind(),
          "nothing judged behind a refused reset, with the peer's SYN shown: not blind");
}

// MadeFrames: what the driver took from the stack leaves, in the order it was made.
void testWhatWasMadeLeaves() {
    std::printf("what the stack made and the driver took reaches the wire\n");
    using WireCheck::MadeFrames;
    auto const data = [](std::uint32_t from, std::uint16_t port = 49200) {
        return frame({.flags       = ack | psh,
                      .seq         = from,
                      .ackNumber   = theirs,
                      .length      = 100,
                      .stationPort = port});
    };
    auto const pure = [](std::uint32_t acknowledged, std::uint16_t port = 49200) {
        return frame({.seq = ours, .ackNumber = acknowledged, .stationPort = port});
    };
    // The frames of `out` leave of those in `in`, of which the ring held `held` (all of them: 0), then it is empty: the
    // first finding.
    auto const run
      = [](std::vector<Bytes> const& in, std::vector<Bytes> const& out, std::size_t held = 0) {
            MadeFrames made{1};
            for(auto const& each : in) { made.made(each); }
            made.holds(held == 0 ? in.size() : held);
            std::optional<std::string_view> found;
            for(auto const& each : out) {
                auto const rule = made.left(each);
                if(!found) { found = rule; }
            }
            auto const rule = made.passed(true, false);
            return found ? found : rule;
        };
    Bytes const one   = data(ours);
    Bytes const two   = data(ours + 100);
    Bytes const three = data(ours + 200);
    check(!run({one, two, three}, {one, two, three}), "all of them, in order: clean");
    check(says(run({one, two, three}, {one, three}), MadeFrames::lost),
          "one passed over by the next: refused" + named(run({one, two, three}, {one, three})));
    check(says(run({one, two}, {one}), MadeFrames::lost),
          "the last one gone, the ring empty: refused" + named(run({one, two}, {one})));
    check(says(run({one, two}, {two, one}), MadeFrames::lost), "two that changed places: refused");
    check(says(run({one}, {one, two}), MadeFrames::unmade), "one nobody made: refused");
    check(says(run({one}, {one, one}), MadeFrames::unmade), "one that left twice: refused");

    // TxStagingRing::supersede.
    Bytes const older = pure(theirs + 100);
    Bytes const newer = pure(theirs + 200);
    check(!run({one, older, two, newer}, {one, newer, two}, 3),
          "an acknowledgement in the place of an older one of its connection: clean"
            + named(run({one, older, two, newer}, {one, newer, two}, 3)));
    check(!run({one, older, two, older}, {one, older, two}, 3),
          "one that says the same, octet for octet: clean"
            + named(run({one, older, two, older}, {one, older, two}, 3)));
    check(!run({one, older, two, newer}, {one, older, two, newer}), "each in its own: clean");
    check(says(run({one, older, two, newer}, {one, newer, two}), MadeFrames::lost),
          "ahead of its place, the ring as full as before: refused");
    check(says(run({older, two, newer}, {newer, two}, 2), MadeFrames::lost),
          "in the place of the front: refused");
    check(says(run({one, two, newer}, {one, newer, two}, 2), MadeFrames::lost),
          "ahead of data, with no older one there: refused");
    check(says(run({one, newer, two, older}, {one, older, two}, 3), MadeFrames::lost),
          "the older in the place of the newer: refused");
    check(says(run({one, pure(theirs + 100, 49201), two, newer}, {one, newer, two}, 3),
               MadeFrames::lost),
          "in the place of another connection's: refused");
    Bytes const blocks
      = frame({.seq = ours, .ackNumber = theirs + 100, .blocks = {{theirs + 200, theirs + 300}}});
    check(says(run({one, blocks, two, newer}, {one, newer, two}, 3), MadeFrames::lost),
          "in the place of one with a SACK block: refused");

    // Kept: a full ring is empty after two passes here, and the pass a frame is made in may have written before.
    MadeFrames made{2};
    made.made(one);
    bool quiet = true;
    for(int pass = 0; pass < 20; ++pass) { quiet = quiet && !made.passed(false, true); }
    check(quiet, "a frame that waits while the link takes nothing: clean");
    for(int pass = 0; pass < 3; ++pass) { quiet = quiet && !made.passed(false, false); }
    check(quiet, "and as long as a full ring takes to empty");
    check(says(made.passed(false, false), MadeFrames::kept), "a pass more: refused");
    made.dropped();
    check(!made.passed(true, false), "dropped and counted: clean");
    check(made.most() == 1, "the most that waited at once is known");

    // TxStagingRing::drop: of one, two and three, the ones named.
    auto const without = [&](std::vector<Bytes> const& gone, std::vector<Bytes> const& out) {
        MadeFrames some{1};
        for(auto const& each : {one, two, three}) { some.made(each); }
        some.dropped([&](std::span<std::byte const> frame) {
            return std::ranges::any_of(gone, [&](Bytes const& each) {
                return std::ranges::equal(each, frame);
            });
        });
        std::optional<std::string_view> found;
        for(auto const& each : out) {
            auto const rule = some.left(each);
            if(!found) { found = rule; }
        }
        auto const rule = some.passed(true, false);
        return found ? found : rule;
    };
    check(!without({one}, {two, three}) && !without({two}, {one, three})
            && !without({three}, {one, two}) && !without({one, two, three}, {}),
          "some dropped and counted, the others leave: clean");
    check(says(without({two}, {three}), MadeFrames::lost)
            && says(without({two}, {one}), MadeFrames::lost),
          "one that was not dropped does not leave: refused");
    check(says(without({two}, {one, two, three}), MadeFrames::unmade),
          "one that was leaves: refused");
}

void testWhatItDoesNotKnowItDoesNotJudge() {
    std::printf("what it does not know\n");
    Talk talk;
    // No handshake seen: anything goes.
    talk.us({.flags = ack | psh, .seq = ours, .ackNumber = theirs, .length = 1000});
    talk.us({.seq = ours, .ackNumber = theirs + 7000});
    talk.us({.seq = ours, .ackNumber = theirs + 7000});
    talk.them({.flags = ack | psh, .seq = theirs, .ackNumber = ours, .length = 100});
    talk.after(2s);
    talk.ask();
    check(talk.clean() && talk.flows.known() == 0,
          "a connection whose handshake it did not see: not judged" + named(talk.found));
}

// The frames of a capture, judged from each end that sent a TCP segment in it: every rule, against the Linux kernel's
// own conversations.
void testCapturesOfTheKernelAreClean(std::span<char const* const> paths) {
    std::printf("captures\n");
    for(char const* path : paths) {
        std::vector<std::pair<FlowCheck::Time, Bytes>> frames;
        NetSim::PcapReader                             capture;
        if(!capture.open(path)) {
            check(false, std::string{path} + ": readable");
            continue;
        }
        std::set<std::array<std::uint8_t, 6>> senders;
        while(capture.next()) {
            auto const bytes = capture.frame();
            frames.emplace_back(capture.when(), Bytes{bytes.begin(), bytes.end()});
            if(FlowCheck::read(bytes) && bytes.size() >= 12) {
                std::array<std::uint8_t, 6> mac{};
                for(std::size_t i = 0; i < mac.size(); ++i) {
                    mac[i] = std::to_integer<std::uint8_t>(bytes[6 + i]);
                }
                senders.insert(mac);
            }
        }
        std::size_t judged = 0;
        std::string first;
        for(auto const& mac : senders) {
            FlowCheck flows;
            for(auto const& [when, bytes] : frames) {
                bool const sent
                  = std::equal(mac.begin(), mac.end(), bytes.begin() + 6, [](auto a, auto b) {
                        return a == std::to_integer<std::uint8_t>(b);
                    });
                bool const to
                  = (std::to_integer<std::uint8_t>(bytes[0]) & 1) != 0
                 || std::equal(mac.begin(), mac.end(), bytes.begin(), [](auto a, auto b) {
                        return a == std::to_integer<std::uint8_t>(b);
                    });
                if(!sent && !to) { continue; }
                if(auto const rule = flows.broken(bytes, sent, when); rule && first.empty()) {
                    first = std::string{*rule};
                }
                judged = std::max(judged, flows.known());
            }
        }
        check(first.empty() && judged != 0,
              std::string{path}.substr(std::string{path}.rfind('/') + 1) + ": "
                + std::to_string(senders.size()) + " ends judged, nothing to object to"
                + (first.empty() ? "" : ": " + first));
    }
}

}   // namespace

int main(int   argc,
         char* argv[]) {
    std::printf("FlowCheck\n");
    testAnOrdinaryConversationIsClean();
    testNewDataStaysInsideTheOfferedWindow();
    testTheStationNeverDrawsItsWindowBack();
    testAPureAcknowledgementIsNotRepeatedForNothing();
    testWhatThePeerAcknowledgedIsNotSentAgain();
    testWhatThePeerAcknowledgesFromTheEdge();
    testWhatTheStationKnewWhenItMadeIt();
    testOnlyDataItWasGivenIsAcknowledged();
    testAnAcknowledgementIsOwedInTime();
    testTheLimitHoldsAnAnswerBack();
    testAnAnswerWaitsForTheAddress();
    testAnOldTimestampOffersNoWindow();
    testARefusedSegmentLeavesTsRecent();
    testARefusedRepeatMayMoveTsRecent();
    testARefusedRepeatMayDropAWindow();
    testAWindowMayFollowARefusedOne();
    testARepeatInARunMayMoveTsRecent();
    testARefusalIsAnsweredAfterTheRun();
    testAFrameCountsByItsChecksums();
    testWhatWaitedForTheAddressWasMadeBefore();
    testItSaysWhetherItSawAConnection();
    testWhatWasMadeLeaves();
    testWhatItDoesNotKnowItDoesNotJudge();
    testCapturesOfTheKernelAreClean(
      std::span<char const* const>{argv, static_cast<std::size_t>(argc)}.subspan(1));

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

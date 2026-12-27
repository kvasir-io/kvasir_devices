// OptionCheck: the check that a station uses the TCP options its handshake agreed on, and no others.
//
// The frames are built here, octet by octet from the header layouts (RFC 791 section 3.1, RFC 8200 section 3,
// RFC 9293 section 3.1) with this file's own checksum arithmetic - nothing of the stack and nothing of the check
// is asked what a segment looks like. Every frame built is first shown to WireCheck: a test frame the checker would
// not believe proves nothing.

#include "OptionCheck.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace {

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

// One segment between the station (192.0.2.1, 2001:db8::1, port 49200) and its peer (192.0.2.2, 2001:db8::2,
// port 80).
struct Segment {
    bool          sent{true};   // by the station; otherwise to it
    std::uint8_t  flags{ack};
    bool          timestamps{false};
    bool          sackPermitted{false};
    bool          sackBlock{false};
    bool          ipv6{false};
    bool          damaged{false};   // one bit of the payload flipped after the checksum
    std::uint16_t peerPort{80};
    std::uint32_t seq{100};
    std::size_t   length{4};        // of the data, when `flags` has PSH
    std::uint32_t ackNumber{200};   // when `flags` has ACK
    std::uint32_t sackLeft{5000};   // the block, with `sackBlock`
    std::uint32_t sackRight{6000};
    std::uint32_t tsVal{1000};   // the TSval, with `timestamps`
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
    if(segment.sackPermitted) { options.insert(options.end(), {std::byte{4}, std::byte{2}}); }
    if(segment.timestamps) {
        options.insert(options.end(), {std::byte{8}, std::byte{10}});
        put32(options, segment.tsVal);
        put32(options, (segment.flags & ack) != 0 ? 2000U : 0U);
    }
    if(segment.sackBlock) {
        options.insert(options.end(), {std::byte{5}, std::byte{10}});
        put32(options, segment.sackLeft);
        put32(options, segment.sackRight);
    }
    while(options.size() % 4 != 0) { options.push_back(std::byte{1}); }

    bool const        data    = (segment.flags & psh) != 0;
    std::size_t const tcpSize = 20 + options.size() + (data ? segment.length : 0U);

    std::uint16_t const stationPort = 49200;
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
    put16(out, segment.sent ? stationPort : segment.peerPort);
    put16(out, segment.sent ? segment.peerPort : stationPort);
    put32(out, segment.seq);
    put32(out, (segment.flags & ack) != 0 ? segment.ackNumber : 0U);
    out.push_back(static_cast<std::byte>(((20 + options.size()) / 4) << 4));
    out.push_back(static_cast<std::byte>(segment.flags));
    put16(out, 4096);
    put16(out, 0);
    put16(out, 0);
    out.insert(out.end(), options.begin(), options.end());
    if(data) { out.insert(out.end(), segment.length, std::byte{0x61}); }
    auto const sum = checksum(out, tcp, tcpSize, pseudo);
    out[tcp + 16]  = static_cast<std::byte>(sum >> 8);
    out[tcp + 17]  = static_cast<std::byte>(sum & 0xff);
    if(segment.damaged) { out[tcp + 5] ^= std::byte{0x10}; }
    return out;
}

// What the check says of this segment, shown to it as the station's frame or as one it was given.
[[nodiscard]] std::optional<std::string_view> shown(WireCheck::OptionCheck& options,
                                                    Segment const&          segment) {
    return options.broken(frame(segment), segment.sent);
}

[[nodiscard]] bool says(std::optional<std::string_view> const& rule,
                        std::string_view                       text) {
    return rule.has_value() && rule->contains(text);
}

void testTheFramesBuiltHereAreOnesAHostMaySend() {
    std::printf("the frames of this test\n");
    for(bool const ipv6 : {false, true}) {
        for(bool const sent : {false, true}) {
            auto const& mac   = sent ? stationMac : peerMac;
            auto const  all   = frame({.sent       = sent,
                                       .flags      = ack | psh,
                                       .timestamps = true,
                                       .sackBlock  = true,
                                       .ipv6       = ipv6});
            auto const  first = frame({.sent          = sent,
                                       .flags         = syn,
                                       .timestamps    = true,
                                       .sackPermitted = true,
                                       .ipv6          = ipv6});
            auto const  rule  = WireCheck::broken(all, mac);
            auto const  other = WireCheck::broken(first, mac);
            check(!rule && !other,
                  std::string{ipv6 ? "IPv6" : "IPv4"} + (sent ? ", sent" : ", received")
                    + ": a SYN and a data segment with every option pass WireCheck"
                    + (rule ? ": " + std::string{*rule} : "")
                    + (other ? ": " + std::string{*other} : ""));
        }
        auto const damaged = frame(
          {.sent = false, .flags = syn | ack, .timestamps = true, .ipv6 = ipv6, .damaged = true});
        check(says(WireCheck::broken(damaged, peerMac), "checksum"),
              std::string{ipv6 ? "IPv6" : "IPv4"} + ": and the damaged one does not");
    }
}

void testAConnectionThatAgreedOnTimestampsCarriesThemOnEverySegment() {
    std::printf("timestamps agreed (RFC 7323 section 3.2)\n");
    for(bool const ipv6 : {false, true}) {
        std::string const      family = ipv6 ? "IPv6: " : "IPv4: ";
        WireCheck::OptionCheck options;
        check(!shown(options, {.flags = syn, .timestamps = true, .ipv6 = ipv6})
                && !shown(options,
                          {.sent = false, .flags = syn | ack, .timestamps = true, .ipv6 = ipv6})
                && options.known() == 1,
              family
                + "our SYN and the peer's SYN-ACK both carry the option: a connection it knows");
        check(!shown(options, {.flags = ack, .timestamps = true, .ipv6 = ipv6})
                && !shown(options, {.flags = ack | psh, .timestamps = true, .ipv6 = ipv6}),
              family + "our segments with the option pass");
        check(
          says(shown(options, {.flags = ack | psh, .ipv6 = ipv6}), "without the timestamp option"),
          family + "a data segment without it does not");
        check(says(shown(options, {.flags = ack, .ipv6 = ipv6}), "without the timestamp option")
                && says(shown(options, {.flags = ack | fin, .ipv6 = ipv6}),
                        "without the timestamp option"),
              family + "nor a pure acknowledgement, nor a FIN");
        check(!shown(options, {.flags = rst, .ipv6 = ipv6})
                && !shown(options, {.flags = rst | ack, .ipv6 = ipv6}),
              family + "a reset may go without (\"every non-<RST> segment\")");
        check(!shown(options, {.sent = false, .flags = ack | psh, .ipv6 = ipv6}),
              family + "what the peer sends is the peer's affair: not judged");
    }
}

void testWithoutAgreementNoSegmentCarriesATimestamp() {
    std::printf("timestamps not agreed\n");
    {
        // We offered; the peer did not answer the offer.
        WireCheck::OptionCheck options;
        (void)shown(options, {.flags = syn, .timestamps = true});
        (void)shown(options, {.sent = false, .flags = syn | ack});
        check(!shown(options, {.flags = ack}) && !shown(options, {.flags = ack | psh}),
              "our offer was not taken up: segments without the option pass");
        check(says(shown(options, {.flags = ack | psh, .timestamps = true}), "did not agree"),
              "and one that carries it anyway does not");
    }
    {
        // The peer offered; we did not.
        WireCheck::OptionCheck options;
        (void)shown(options, {.sent = false, .flags = syn, .timestamps = true});
        check(!shown(options, {.flags = syn | ack}), "the peer offers, our SYN-ACK declines: fine");
        (void)shown(options, {.sent = false, .flags = ack, .timestamps = true});
        check(says(shown(options, {.flags = ack, .timestamps = true}), "did not agree"),
              "then our segments carry none, whatever the peer goes on sending");
    }
    {
        // The peer did not offer, and our SYN-ACK carries the option all the same.
        WireCheck::OptionCheck options;
        (void)shown(options, {.sent = false, .flags = syn});
        check(says(shown(options, {.flags = syn | ack, .timestamps = true}),
                   "in answer to a SYN without it"),
              "a SYN-ACK with the option in answer to a SYN without it is refused");
    }
    {
        // Crossing SYNs: "both sides MAY send a TSopt in the <SYN,ACK> segment".
        WireCheck::OptionCheck options;
        (void)shown(options, {.flags = syn, .timestamps = true});
        (void)shown(options, {.sent = false, .flags = syn});
        check(!shown(options, {.flags = syn | ack, .timestamps = true}),
              "crossing SYNs, one with and one without: our SYN-ACK may carry it");
    }
}

void testSelectiveAcknowledgementsNeedThePeersPermission() {
    std::printf("selective acknowledgements (RFC 2018 section 4)\n");
    for(bool const ipv6 : {false, true}) {
        std::string const family = ipv6 ? "IPv6: " : "IPv4: ";
        {
            WireCheck::OptionCheck options;
            (void)shown(options, {.flags = syn, .sackPermitted = true, .ipv6 = ipv6});
            (void)shown(options,
                        {.sent = false, .flags = syn | ack, .sackPermitted = true, .ipv6 = ipv6});
            check(!shown(options, {.flags = ack, .sackBlock = true, .ipv6 = ipv6}),
                  family + "permitted by the peer's SYN-ACK: our SACK blocks pass");
        }
        {
            WireCheck::OptionCheck options;
            (void)shown(options, {.flags = syn, .sackPermitted = true, .ipv6 = ipv6});
            (void)shown(options, {.sent = false, .flags = syn | ack, .ipv6 = ipv6});
            check(says(shown(options, {.flags = ack, .sackBlock = true, .ipv6 = ipv6}),
                       "did not permit"),
                  family + "we permitted, the peer did not: our SACK blocks do not");
            check(!shown(options, {.flags = ack, .ipv6 = ipv6}),
                  family + "and a plain acknowledgement does");
        }
        {
            // What counts is the peer's permission, not ours.
            WireCheck::OptionCheck options;
            (void)shown(options,
                        {.sent = false, .flags = syn, .sackPermitted = true, .ipv6 = ipv6});
            (void)shown(options, {.flags = syn | ack, .ipv6 = ipv6});
            check(!shown(options, {.flags = ack, .sackBlock = true, .ipv6 = ipv6}),
                  family + "the peer permitted and we did not: the blocks we send are allowed");
        }
    }
}

// RFC 2018 section 8 permits reneging and discourages it; this stack promises never to (OooBlock::told), so the check
// holds it to that: what a block reported is acknowledged once the acknowledgement gets there.
void testWhatABlockReportedIsAcknowledgedWhenTheAcknowledgementGetsThere() {
    std::printf("reneging (RFC 2018 section 8)\n");
    for(bool const ipv6 : {false, true}) {
        std::string const family = ipv6 ? "IPv6: " : "IPv4: ";
        // Both SYNs permitted it, and [5000, 6000) was reported over an acknowledgement of 1000.
        auto const reported = [ipv6](WireCheck::OptionCheck& options) {
            (void)shown(options, {.flags = syn, .sackPermitted = true, .ipv6 = ipv6});
            (void)shown(options,
                        {.sent = false, .flags = syn | ack, .sackPermitted = true, .ipv6 = ipv6});
            return shown(options,
                         {.flags = ack, .sackBlock = true, .ipv6 = ipv6, .ackNumber = 1000});
        };
        {
            WireCheck::OptionCheck options;
            check(!reported(options),
                  family + "precondition: a block above the acknowledgement passes");
            check(
              !shown(options, {.flags = ack, .sackBlock = true, .ipv6 = ipv6, .ackNumber = 3000}),
              family + "part of the hole filled, the block reported again: passes");
            check(!shown(options, {.flags = ack, .ipv6 = ipv6, .ackNumber = 6000}),
                  family + "the hole filled: an acknowledgement past the block passes");
            check(!shown(options, {.flags = ack, .ipv6 = ipv6, .ackNumber = 6000}),
                  family + "and the block, acknowledged, is not judged again");
        }
        for(std::uint32_t const at : {5000U, 5500U}) {
            WireCheck::OptionCheck options;
            (void)reported(options);
            check(says(shown(options, {.flags = ack, .ipv6 = ipv6, .ackNumber = at}), "reneging"),
                  family + "an acknowledgement that stops "
                    + (at == 5000 ? "where the block began" : "inside the block") + ": reneging");
        }
        {
            // The rest of the block reported again from the acknowledgement on - what the stack sent - is no
            // excuse: a block that begins at the acknowledgement is no block (RFC 2018 section 3, "isolated").
            WireCheck::OptionCheck options;
            (void)reported(options);
            check(says(shown(options,
                             {.flags     = ack,
                              .sackBlock = true,
                              .ipv6      = ipv6,
                              .ackNumber = 5500,
                              .sackLeft  = 5500}),
                       "reneging"),
                  family
                    + "nor is the rest of the block reported again from the acknowledgement on");
        }
        {
            // A block at or below the acknowledgement is a D-SACK (RFC 2883): duplicate data, nothing held.
            WireCheck::OptionCheck options;
            (void)reported(options);
            check(!shown(options,
                         {.flags     = ack,
                          .sackBlock = true,
                          .ipv6      = ipv6,
                          .ackNumber = 7000,
                          .sackLeft  = 6500,
                          .sackRight = 7000}),
                  family + "a D-SACK below the acknowledgement passes");
            check(!shown(options, {.flags = ack, .ipv6 = ipv6, .ackNumber = 7000}),
                  family + "and holds nothing to be acknowledged");
        }
        {
            // The same sockets again: a new handshake, nothing reported on it yet.
            WireCheck::OptionCheck options;
            (void)reported(options);
            (void)shown(options, {.flags = syn, .sackPermitted = true, .ipv6 = ipv6});
            (void)shown(options,
                        {.sent = false, .flags = syn | ack, .sackPermitted = true, .ipv6 = ipv6});
            check(!shown(options, {.flags = ack, .ipv6 = ipv6, .ackNumber = 5500}),
                  family + "a new handshake on the same sockets forgets what the old one reported");
        }
        {
            // A reset ends the connection: what it acknowledges promises nothing.
            WireCheck::OptionCheck options;
            (void)reported(options);
            check(!shown(options, {.flags = rst | ack, .ipv6 = ipv6, .ackNumber = 5500}),
                  family + "a reset is not judged");
        }
    }
}

// RFC 6675 section 5.1: "In order to avoid memory deadlocks, the TCP receiver is allowed to discard data that has
// already been selectively acknowledged." The stack's one exception to its promise: it holds the octet at its
// acknowledgement back while the reported data behind does not fit, and once the peer, told so, sends that octet
// again, it takes what fits - the acknowledgement may stop inside the reported data then, and only then.
void testAHoldTheStationEndsWhenThePeerSendsAgain() {
    std::printf("the hold-back, and its end (RFC 6675 section 5.1)\n");
    for(bool const ipv6 : {false, true}) {
        std::string const family = ipv6 ? "IPv6: " : "IPv4: ";
        // [5000, 6000) reported over an acknowledgement of 1000, as above.
        auto const reported = [ipv6](WireCheck::OptionCheck& options) {
            (void)shown(options, {.flags = syn, .sackPermitted = true, .ipv6 = ipv6});
            (void)shown(options,
                        {.sent = false, .flags = syn | ack, .sackPermitted = true, .ipv6 = ipv6});
            (void)shown(options,
                        {.flags = ack, .sackBlock = true, .ipv6 = ipv6, .ackNumber = 1000});
        };
        // The peer's data [seq, seq + length), given to the station in segments of at most 1000 octets.
        auto const given
          = [ipv6](WireCheck::OptionCheck& options, std::uint32_t seq, std::size_t length) {
                for(std::size_t at = 0; at < length; at += 1000) {
                    (void)shown(options,
                                {.sent   = false,
                                 .flags  = ack | psh,
                                 .ipv6   = ipv6,
                                 .seq    = seq + static_cast<std::uint32_t>(at),
                                 .length = std::min<std::size_t>(1000, length - at)});
                }
            };
        auto const acknowledging = [ipv6](WireCheck::OptionCheck& options, std::uint32_t at) {
            return shown(options, {.flags = ack, .ipv6 = ipv6, .ackNumber = at});
        };
        {
            WireCheck::OptionCheck options;
            reported(options);
            given(options, 1000, 4000);
            check(!acknowledging(options, 4999),
                  family
                    + "the hole given, acknowledged one octet short of the reported data: passes");
            given(options, 4999, 1);
            check(
              !acknowledging(options, 5500),
              family
                + "that octet sent again: the acknowledgement may stop inside the reported data");
            check(!acknowledging(options, 6000), family + "and goes past it later");
            (void)shown(options,
                        {.flags     = ack,
                         .sackBlock = true,
                         .ipv6      = ipv6,
                         .ackNumber = 6000,
                         .sackLeft  = 7000,
                         .sackRight = 8000});
            check(says(acknowledging(options, 7500), "reneging"),
                  family + "past every range reported by then, the licence has ended: reneging");
        }
        {
            WireCheck::OptionCheck options;
            reported(options);
            given(options, 1000, 4000);
            (void)acknowledging(options, 4999);
            check(says(acknowledging(options, 5500), "reneging"),
                  family + "held, but the octet not sent again: reneging");
        }
        {
            WireCheck::OptionCheck options;
            reported(options);
            given(options, 1000, 4000);
            (void)acknowledging(options, 4999);
            given(options, 6000, 100);
            check(says(acknowledging(options, 5500), "reneging"),
                  family + "held, and other data given instead of that octet: reneging");
        }
        {
            WireCheck::OptionCheck options;
            reported(options);
            given(options, 1000, 4000);
            given(options, 4999, 1);
            (void)acknowledging(options, 4999);
            check(says(acknowledging(options, 5500), "reneging"),
                  family + "a copy given before the acknowledgement that held back: the peer did not know yet");
        }
        {
            WireCheck::OptionCheck options;
            reported(options);
            given(options, 1000, 3999);
            (void)acknowledging(options, 4999);
            given(options, 4999, 1);
            check(
              says(acknowledging(options, 5500), "reneging"),
              family
                + "an acknowledgement at the end of what was given holds nothing back: reneging");
        }
        {
            WireCheck::OptionCheck options;
            reported(options);
            given(options, 1000, 3999);
            given(options, 5000, 100);
            (void)acknowledging(options, 4999);
            given(options, 4999, 1);
            check(says(acknowledging(options, 5500), "reneging"),
                  family + "nor does one at the end of what came in order, with data beyond it given: reneging");
        }
        {
            // Inside given data, but not one octet short of the reported data: the station had no room for the rest,
            // it held nothing back. Taken from there into reported data on the resend, that is reneging.
            WireCheck::OptionCheck options;
            reported(options);
            given(options, 1000, 4000);
            (void)acknowledging(options, 4500);
            given(options, 4500, 500);
            check(says(acknowledging(options, 5500), "reneging"),
                  family
                    + "an acknowledgement inside given data that holds nothing back, that octet sent again: "
                      "reneging");
        }
        {
            // Two ranges reported, [5000, 6000) and [7000, 8000): the octet held back at 4999 sent again reaches the
            // first, and what is parked behind it. The second is reached only through the gap before it - and there
            // the stack holds back again, so the licence ends with the first.
            WireCheck::OptionCheck options;
            reported(options);
            (void)shown(options,
                        {.flags     = ack,
                         .sackBlock = true,
                         .ipv6      = ipv6,
                         .ackNumber = 1000,
                         .sackLeft  = 7000,
                         .sackRight = 8000});
            given(options, 1000, 4000);
            (void)acknowledging(options, 4999);
            given(options, 4999, 1);
            check(
              !acknowledging(options, 5500),
              family
                + "two ranges, the octet sent again: the acknowledgement may stop inside the "
                  "first");
            given(options, 6000, 1000);
            check(says(acknowledging(options, 7500), "reneging"),
                  family + "but not inside the second, which that octet does not reach: reneging");
        }
    }
}

void testWhatItDoesNotKnowItDoesNotJudge() {
    std::printf("what the check has not seen\n");
    {
        WireCheck::OptionCheck options;
        check(!shown(options, {.flags = ack | psh, .timestamps = true, .sackBlock = true})
                && options.known() == 0 && options.remembered() == 0,
              "a segment of a connection whose handshake it never saw: nothing said, nothing kept");
    }
    {
        // The peer's SYN-ACK arrives damaged: the stack drops it, and so does the check.
        WireCheck::OptionCheck options;
        (void)shown(options, {.flags = syn, .timestamps = true});
        (void)shown(options,
                    {.sent = false, .flags = syn | ack, .timestamps = true, .damaged = true});
        check(options.known() == 0 && !shown(options, {.flags = ack}),
              "a damaged SYN-ACK is no handshake");
        (void)shown(options, {.sent = false, .flags = syn | ack});
        check(options.known() == 1
                && says(shown(options, {.flags = ack, .timestamps = true}), "did not agree"),
              "the one that arrives whole is - and it carried no option");
    }
    {
        // Two connections to two ports of the peer: each has its own handshake.
        WireCheck::OptionCheck options;
        (void)shown(options, {.flags = syn, .timestamps = true});
        (void)shown(options, {.sent = false, .flags = syn | ack, .timestamps = true});
        (void)shown(options, {.flags = syn, .timestamps = true, .peerPort = 81});
        (void)shown(options, {.sent = false, .flags = syn | ack, .peerPort = 81});
        check(options.known() == 2 && !shown(options, {.flags = ack, .timestamps = true})
                && says(shown(options, {.flags = ack, .timestamps = true, .peerPort = 81}),
                        "did not agree")
                && says(shown(options, {.flags = ack}), "without the timestamp option")
                && !shown(options, {.flags = ack, .peerPort = 81}),
              "two connections are judged each by its own SYNs");
    }
}

void testAStationThatIsScannedForgets() {
    std::printf("more connections than it keeps\n");
    WireCheck::OptionCheck options;
    std::size_t            most = 0;
    for(std::uint32_t port = 1; port <= 10'000; ++port) {
        (void)shown(options,
                    {.sent = false, .flags = syn, .peerPort = static_cast<std::uint16_t>(port)});
        most = std::max(most, options.remembered());
    }
    check(most == WireCheck::OptionCheck::mostConnections + 1,
          "ten thousand SYNs from as many ports: never more than its bound are kept");
    // What it has forgotten it does not judge - and what comes afterwards it does.
    (void)shown(options, {.flags = syn, .timestamps = true, .peerPort = 20'000});
    (void)shown(options, {.sent = false, .flags = syn | ack, .peerPort = 20'000});
    check(
      says(shown(options, {.flags = ack, .timestamps = true, .peerPort = 20'000}), "did not agree"),
      "a handshake after that is judged like any other");
}

void testOurTimestampNeverGoesBack() {
    std::printf("our timestamp never goes back (RFC 7323 section 5.4)\n");
    for(bool const ipv6 : {false, true}) {
        std::string const      family = ipv6 ? "IPv6: " : "IPv4: ";
        WireCheck::OptionCheck options;
        (void)shown(options, {.flags = syn, .timestamps = true, .ipv6 = ipv6, .tsVal = 1000});
        (void)shown(options, {.sent = false, .flags = syn | ack, .timestamps = true, .ipv6 = ipv6});
        check(!shown(options, {.flags = ack, .timestamps = true, .ipv6 = ipv6, .tsVal = 1000})
                && !shown(options,
                          {.flags = ack | psh, .timestamps = true, .ipv6 = ipv6, .tsVal = 1500}),
              family + "the same TSval again, then a later one: pass");
        check(says(shown(options,
                         {.flags = ack | psh, .timestamps = true, .ipv6 = ipv6, .tsVal = 1499}),
                   "went back"),
              family + "one earlier than the last does not");
        check(!shown(options, {.flags = rst, .timestamps = true, .ipv6 = ipv6, .tsVal = 1}),
              family + "a reset is not judged (PAWS never judges one, section 5.2)");
        check(!shown(options, {.flags = ack, .timestamps = true, .ipv6 = ipv6, .tsVal = 1500}),
              family + "and leaves the clock where it was");
        check(
          !shown(options,
                 {.sent = false, .flags = ack | psh, .timestamps = true, .ipv6 = ipv6, .tsVal = 1}),
          family + "the peer's clock is the peer's affair");
    }
    {
        // Modulo 2^32 (section 5.2): a clock that wraps goes on, and one that goes back over the wrap does not.
        WireCheck::OptionCheck options;
        (void)shown(options, {.flags = syn, .timestamps = true, .tsVal = 0xffff'ff00U});
        (void)shown(options, {.sent = false, .flags = syn | ack, .timestamps = true});
        check(!shown(options, {.flags = ack, .timestamps = true, .tsVal = 0x100U}),
              "the clock wraps: pass");
        check(says(shown(options, {.flags = ack, .timestamps = true, .tsVal = 0xffff'fff0U}),
                   "went back"),
              "and back over the wrap: does not");
    }
    {
        // Our SYN sent again with an earlier stamp: the handshake is judged too.
        WireCheck::OptionCheck options;
        (void)shown(options, {.flags = syn, .timestamps = true, .tsVal = 5000});
        check(says(shown(options, {.flags = syn, .timestamps = true, .tsVal = 4000}), "went back"),
              "a SYN sent again with an earlier TSval does not pass");
    }
}

void testTheSameSocketsAgainAreANewHandshake() {
    std::printf("a pair of sockets used again\n");
    WireCheck::OptionCheck options;
    (void)shown(options, {.sent = false, .flags = syn, .timestamps = true});
    (void)shown(options, {.flags = syn | ack, .timestamps = true});
    check(!shown(options, {.flags = ack, .timestamps = true})
            && says(shown(options, {.flags = ack}), "without the timestamp option"),
          "the first connection agreed on timestamps");
    // The peer opens again from the same port, this time without the option.
    (void)shown(options, {.sent = false, .flags = syn});
    check(!shown(options, {.flags = ack}),
          "between the new SYN and our answer nothing is known, so nothing is judged");
    (void)shown(options, {.flags = syn | ack});
    check(!shown(options, {.flags = ack})
            && says(shown(options, {.flags = ack, .timestamps = true}), "did not agree"),
          "and then by the new handshake: no timestamps");
}

}   // namespace

int main() {
    std::printf("OptionCheck\n");
    testTheFramesBuiltHereAreOnesAHostMaySend();
    testAConnectionThatAgreedOnTimestampsCarriesThemOnEverySegment();
    testWithoutAgreementNoSegmentCarriesATimestamp();
    testSelectiveAcknowledgementsNeedThePeersPermission();
    testWhatABlockReportedIsAcknowledgedWhenTheAcknowledgementGetsThere();
    testAHoldTheStationEndsWhenThePeerSendsAgain();
    testWhatItDoesNotKnowItDoesNotJudge();
    testOurTimestampNeverGoesBack();
    testAStationThatIsScannedForgets();
    testTheSameSocketsAgainAreANewHandshake();

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

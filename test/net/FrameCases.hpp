#pragma once
// A data-driven corpus of Ethernet frames and what the stack must make of them.
//
// WHY THIS IS DATA AND NOT C++
//
// A test that builds its own packets checks the parser against the test
// author's understanding of the protocol - which is the same understanding
// that wrote the parser, so the two agree even where both are wrong. The
// frames here come off a real wire instead, and what each one MEANS is written
// down separately from the code that checks it.
//
// Keeping the corpus as files rather than as a table in a translation unit is
// what makes it extensible: adding a case is dropping a `.json` file into
// `frames/`, with no C++ to edit, nothing to regenerate and nothing to
// recompile beyond the runner itself. A capture can be turned into hundreds of
// cases by `tools/net_capture_to_frames.py`, and a human can hand-write the
// pathological ones a capture will never contain.
//
// The files are read with glaze, by pure reflection off the structures below -
// so those structures ARE the schema, and there is nothing to keep in sync
// with them. Glaze rejects an unknown key rather than ignoring it, which is
// what turns a mistyped expectation into a failing test rather than into an
// assertion that quietly never runs.
//
// THE SCHEMA
//
// One file holds an array of cases (or a single case object). Everything
// except `name` and `frame` is optional, and an absent expectation is not
// checked - so a case asserts exactly what its author meant to assert.
//
//   {
//     "name":        "arp-request-for-us",         // required, unique
//     "description": "what this frame is and why it is interesting",
//     "origin":      "where these bytes came from",
//     "frame":       "ff ff ff ff ...",            // required, hex
//     "setup": {                                   // state before the frame
//       "udp":       [9000, 9001],                 // ports to bind
//       "tcpListen": [8080],                       // ports to listen on
//       "before":    ["ff ff ..."]                 // frames to play first
//     },
//     "expect": {
//       "malformed":      false,   // exact delta on frames_dropped_malformed
//       "checksumError":  false,   // ... on frames_dropped_checksum
//       "notForUs":       false,   // ... on frames_dropped_not_for_us
//       "replies":        1,       // exact number of frames emitted
//       "repliesAtMost":  2,       // or just a bound
//       "counters":  {"udp_dropped_no_socket": 1}, // exact deltas, by name
//       "reply": {                 // assertions on the FIRST frame emitted
//         "etherType":  "0x0806",
//         "arpOpcode":  "2",
//         "ipProtocol": "1",
//         "icmpType":   "0",
//         "tcpFlags":   ["rst", "ack"],
//         "minLength":  42
//       }
//     },
//     "mutate": true,              // run the corruption battery on this frame
//     "reachesNetwork":   true,    // does IPv4/IPv6 ever see this frame?
//     "reachesTransport": true,    // does TCP/UDP ever see this frame?
//     "device": {                  // who the stack should BE for this case
//       "mac":  "00:11:22:33:44:55",
//       "ipv4": "192.0.2.7",
//       "ipv6": "fe80::1"
//     }
//   }
//
// COUNTS ARE NUMBERS, PROTOCOL FIELDS ARE STRINGS. `replies` and the entries
// of `counters` are quantities and are written as JSON numbers. The fields
// inside `reply` are values out of a protocol header, and are written as
// strings so they can be spelled the way the document a reader would check
// them against spells them - `"0x0806"`, not `2054`. Decimal in a string
// works too.
//
// `setup.before` matters more than it looks. The stack answers an IP request
// only once it knows the peer's MAC, so a bare ICMP echo request produces an
// ARP request first and the echo reply later - and a case asserting "a ping is
// answered with a ping" fails on a stack that is behaving perfectly. Playing
// an ARP reply first puts the peer in the neighbour cache and lets the case
// assert what it actually meant.
//
// `mutate` defaults to true for any case that expects to be well formed. The
// runner then derives truncations and targeted corruptions from the frame and
// requires the stack to reject or ignore each one without reading out of
// bounds - which is where most of the value is, because those inputs are the
// ones no capture contains and no author thinks to write down.

#include "HostEnvironment.hpp"
#include "TestKey.hpp"
#include "kvasir/Net/NetStack.hpp"

#include <algorithm>
#include <charconv>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <glaze/glaze.hpp>
#include <map>
#include <optional>
#include <span>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

namespace FrameCorpus {

using namespace Kvasir::Net;

// ---------------------------------------------------------------------------
// The schema, as structures. Glaze reflects over these; there is no separate
// description of the file format anywhere.
// ---------------------------------------------------------------------------

struct ReplyExpectation {
    std::optional<std::string>              etherType;
    std::optional<std::string>              arpOpcode;
    std::optional<std::string>              ipProtocol;
    std::optional<std::string>              icmpType;
    std::optional<std::string>              icmpv6Type;
    std::optional<std::string>              sourcePort;
    std::optional<std::string>              destinationPort;
    std::optional<int>                      minLength;
    std::optional<std::vector<std::string>> tcpFlags;
};

struct Expectation {
    std::optional<bool>                       malformed;
    std::optional<bool>                       checksumError;
    std::optional<bool>                       notForUs;
    std::optional<int>                        replies;
    std::optional<int>                        repliesAtMost;
    std::optional<std::map<std::string, int>> counters;
    std::optional<ReplyExpectation>           reply;
};

struct Setup {
    std::optional<std::vector<int>>         udp;
    std::optional<std::vector<int>>         tcpListen;
    std::optional<std::vector<std::string>> before;
};

// `device.json`: who the corpus was captured from. Kept as data so a corpus
// taken from a different board is a file change rather than a code change.
struct DeviceFile {
    std::optional<std::string> mac;
    std::optional<std::string> ipv4;
    std::optional<std::string> ipv6;
    std::optional<std::string> gateway;
    std::optional<std::string> netmask;
};

struct DeviceIdentity {
    std::string mac{"de:ad:be:ef:00:01"};
    std::string ipv4{"198.51.100.65"};
    // Empty means "derive the link-local address from the MAC", which is what
    // the stack itself does. A case that names one overrides it, and a global
    // address is installed as the global rather than the link-local.
    std::string ipv6;
    std::string gateway{"198.51.100.1"};
    std::string netmask{"255.255.255.0"};

    // A case's own `device` block, over whatever `device.json` said.
    [[nodiscard]] DeviceIdentity merged(DeviceFile const& over) const {
        DeviceIdentity out = *this;
        if(over.mac) { out.mac = *over.mac; }
        if(over.ipv4) { out.ipv4 = *over.ipv4; }
        if(over.ipv6) { out.ipv6 = *over.ipv6; }
        if(over.gateway) { out.gateway = *over.gateway; }
        if(over.netmask) { out.netmask = *over.netmask; }
        return out;
    }
};

struct CaseFile {
    std::string                name;
    std::optional<std::string> description;
    std::optional<std::string> origin;
    std::string                frame;
    std::optional<Setup>       setup;
    std::optional<Expectation> expect;
    std::optional<bool>        mutate;
    std::optional<bool>        reachesNetwork;
    std::optional<bool>        reachesTransport;
    // Who this frame was addressed to.
    //
    // This is what lets a capture from somebody else's network be used
    // VERBATIM. Rather than rewriting the frame to point at our device - which
    // means inventing bytes and recomputing checksums until it is no longer
    // the frame that was captured - the case says which addresses the frame is
    // for, and the stack is configured to BE that device for the duration of
    // the case. The frame stays exactly as it came off the wire.
    //
    // It also buys something the single-address corpus could not: the stack
    // gets exercised against hundreds of different addresses, netmasks and
    // link-local/global combinations instead of one.
    std::optional<DeviceFile> device;
};

// A protocol field value: "0x0806", "2054" and "2" all read the same.
[[nodiscard]] inline std::optional<long> fieldValue(std::optional<std::string> const& text) {
    if(!text) { return std::nullopt; }
    std::string_view view{*text};
    bool const       negative = !view.empty() && view.front() == '-';
    if(negative) { view.remove_prefix(1); }
    int base = 10;
    if(view.size() > 2 && view[0] == '0' && (view[1] == 'x' || view[1] == 'X')) {
        view.remove_prefix(2);
        base = 16;
    }
    long value           = 0;
    auto const [ptr, ec] = std::from_chars(view.data(), view.data() + view.size(), value, base);
    if(ec != std::errc{} || ptr != view.data() + view.size()) { return std::nullopt; }
    return negative ? -value : value;
}

// ---------------------------------------------------------------------------
// Host environment for the corpus
// ---------------------------------------------------------------------------

struct CorpusSizing : Kvasir::Net::BaseNetTraits {
    static constexpr Kvasir::Net::TcpSizing     tcp{.connections = 8,
                                                    .listeners   = 4,
                                                    .rxBytes     = 4096,
                                                    .txBytes     = 4096,
                                                    .oooBlocks   = 8};
    static constexpr Kvasir::Net::PacketSizing  packets{.count = 16, .largeSlots = 2};
    static constexpr Kvasir::Net::UdpSizing     udp{.sockets = 8, .rxDatagrams = 8};
    static constexpr Kvasir::Net::ServiceSizing services{.txStagingFrames = 8};
};

using CorpusTraits = Kvasir::Net::ResolvedTraits<CorpusSizing>;

// The addresses are installed at run time from `device.json`, so this only has
// to name a placeholder.
struct CorpusConfig {
    using Traits = CorpusTraits;

    static constexpr Kvasir::Net::MacAddress mac = "de:ad:be:ef:00:01"_mac;

    static constexpr std::string_view hostname = "corpus";

    static constexpr Kvasir::Net::StaticIpConfig ipConfig{"198.51.100.65"_ip,
                                                          "198.51.100.1"_gateway,
                                                          "255.255.255.0"_subnet_mask};
};

// A manually advanced clock, so a case that depends on time is reproducible.
struct CorpusClock {
    using duration   = std::chrono::milliseconds;
    using time_point = std::chrono::time_point<CorpusClock, duration>;

    static inline time_point current{};

    static time_point now() { return current; }

    static void advance(std::chrono::milliseconds by) { current += by; }

    static void reset() { current = time_point{}; }
};

// A link that keeps every frame the stack emits, rather than only counting
// them: a case that says "answer this with an ARP reply" has to be able to
// look at the answer.
class CorpusLink {
public:
    using Clock  = CorpusClock;
    using Stack  = Kvasir::Net::NetStack<CorpusClock, CorpusConfig>;
    using Traits = CorpusTraits;

    explicit CorpusLink(DeviceIdentity const& identity) : stack{NetFuzz::testKey()} {
        stack.host.packetSink
          = Kvasir::Net::PacketSink<Traits>::template bind<&CorpusLink::sink>(*this);
        stack.host.mac = Kvasir::Net::MacAddress{std::string_view{identity.mac}};
        stack.host.ip  = Kvasir::Net::Ipv4Address{std::string_view{identity.ipv4}};
        // Gateway and SubnetMask derive from Ipv4Address without inheriting its
        // constructors, so they are built as the aggregates they are.
        stack.host.gateway
          = Kvasir::Net::Gateway{Kvasir::Net::Ipv4Address{std::string_view{identity.gateway}}};
        stack.host.subnet
          = Kvasir::Net::SubnetMask{Kvasir::Net::Ipv4Address{std::string_view{identity.netmask}}};
        // The link-local address is derived from the MAC, exactly as the stack
        // does for itself; a case that names an IPv6 address overrides that
        // when it is link-local, and installs a global address otherwise.
        stack.host.v6LinkLocal = Kvasir::Net::linkLocalFromMac(stack.host.mac);
        if(!identity.ipv6.empty()) {
            Kvasir::Net::Ipv6Address const address{std::string_view{identity.ipv6}};
            if(address.isLinkLocal()) {
                stack.host.v6LinkLocal = address;
            } else {
                (void)stack.host.setStaticV6Address(address);
            }
        }
        // Nothing to talk to, and a client that keeps retrying would emit
        // frames the case files did not ask about.
        stack.dhcpClient.enabled = false;
        stack.dhcpv6.enabled     = false;
    }

    CorpusLink(CorpusLink const&)            = delete;
    CorpusLink& operator=(CorpusLink const&) = delete;

    Stack stack;

    std::vector<std::vector<std::byte>> emitted;

    bool sink(Kvasir::Net::Packet<Traits>&& frame) {
        auto const bytes = frame.data();
        // Whatever the case asked about, the answer is a frame a host may send (WireCheck.hpp).
        NetFuzz::requireWellFormed(bytes, stack.host.mac);
        sent.saw(bytes);
        emitted.emplace_back(bytes.begin(), bytes.end());
        return true;
    }

    // What the stack claims to have sent against what it handed this link (HostEnvironment.hpp SendAccount).
    NetFuzz::SendAccount<Stack> sent{};

    // on_frame takes a writable span - the stack narrows and rewrites in place
    // - so every case gets a private copy of its own bytes.
    void receive(std::span<std::byte const> frame) {
        std::vector<std::byte> copy{frame.begin(), frame.end()};
        // One frame in, one outcome (HostEnvironment.hpp), whatever the case expects besides.
        NetFuzz::receiveAccounted(stack, std::span<std::byte>{copy}, CorpusClock::now());
        sent.check(stack);
    }

    void tick(std::chrono::milliseconds by) {
        CorpusClock::advance(by);
        stack.serviceFast(CorpusClock::now());
        stack.serviceSlow(CorpusClock::now());
        sent.check(stack);
    }
};

// ---------------------------------------------------------------------------
// Reading a frame back
//
// A deliberately separate, deliberately naive reader for the frames the stack
// emits. It shares no code with the stack, so a case asserting "this reply is
// an ARP reply" is not asking the same implementation that built it.
// ---------------------------------------------------------------------------

class FrameReader {
public:
    explicit FrameReader(std::span<std::byte const> frame) : frame_{frame} {}

    [[nodiscard]] std::size_t size() const { return frame_.size(); }

    [[nodiscard]] std::uint8_t byteAt(std::size_t at) const {
        return at < frame_.size() ? static_cast<std::uint8_t>(frame_[at]) : 0;
    }

    [[nodiscard]] std::uint16_t wordAt(std::size_t at) const {
        return static_cast<std::uint16_t>((byteAt(at) << 8) | byteAt(at + 1));
    }

    [[nodiscard]] std::uint16_t etherType() const { return wordAt(12); }

    [[nodiscard]] std::uint16_t arpOpcode() const { return wordAt(20); }

    [[nodiscard]] bool isIpv4() const { return etherType() == 0x0800 && (byteAt(14) >> 4) == 4; }

    [[nodiscard]] bool isIpv6() const { return etherType() == 0x86dd; }

    [[nodiscard]] std::size_t ipv4HeaderBytes() const {
        return static_cast<std::size_t>(byteAt(14) & 0x0f) * 4;
    }

    [[nodiscard]] std::uint8_t ipProtocol() const {
        if(isIpv4()) { return byteAt(23); }
        if(isIpv6()) { return byteAt(20); }   // next header, no extensions
        return 0;
    }

    [[nodiscard]] std::size_t transportOffset() const {
        if(isIpv4()) { return 14 + ipv4HeaderBytes(); }
        if(isIpv6()) { return 54; }
        return frame_.size();
    }

    [[nodiscard]] std::uint8_t icmpType() const { return byteAt(transportOffset()); }

    [[nodiscard]] std::uint8_t tcpFlags() const { return byteAt(transportOffset() + 13); }

    [[nodiscard]] std::uint16_t sourcePort() const { return wordAt(transportOffset()); }

    [[nodiscard]] std::uint16_t destinationPort() const { return wordAt(transportOffset() + 2); }

private:
    std::span<std::byte const> frame_;
};

// ---------------------------------------------------------------------------
// Loading
// ---------------------------------------------------------------------------

struct Case {
    CaseFile                            file;
    std::string                         source;   // which .json it came from
    std::vector<std::byte>              frame;
    std::vector<std::vector<std::byte>> before;

    [[nodiscard]] std::string const& name() const { return file.name; }

    [[nodiscard]] Expectation const& expect() const {
        static Expectation const nothing{};
        return file.expect ? *file.expect : nothing;
    }

    [[nodiscard]] Setup const& setup() const {
        static Setup const nothing{};
        return file.setup ? *file.setup : nothing;
    }

    [[nodiscard]] bool mutate() const {
        // Corrupting a frame that is already expected to be rejected proves
        // nothing, so the battery defaults on only for well-formed cases.
        bool const wellFormed
          = !expect().malformed.value_or(false) && !expect().checksumError.value_or(false);
        return file.mutate.value_or(wellFormed);
    }

    // A frame unicast to somebody else's MAC is dropped by the software
    // address filter before any IP code runs, so corrupting its IP header and
    // demanding the corruption be noticed is asserting about code that never
    // executes. True of most frames in a capture from another network.
    [[nodiscard]] bool reachesNetwork() const { return file.reachesNetwork.value_or(true); }

    [[nodiscard]] bool reachesTransport() const {
        return reachesNetwork() && file.reachesTransport.value_or(true);
    }

    // The identity the stack should have while this case runs.
    [[nodiscard]] DeviceIdentity identity(DeviceIdentity const& base) const {
        return file.device ? base.merged(*file.device) : base;
    }
};

// Hex with any separators - spaces, colons, newlines - so a case can be pasted
// from `tshark -x`, from a data sheet, or written by a generator.
[[nodiscard]] inline std::optional<std::vector<std::byte>> parseHex(std::string_view text) {
    std::vector<std::byte> out;
    int                    high = -1;
    for(char const c : text) {
        int digit = -1;
        if(c >= '0' && c <= '9') {
            digit = c - '0';
        } else if(c >= 'a' && c <= 'f') {
            digit = c - 'a' + 10;
        } else if(c >= 'A' && c <= 'F') {
            digit = c - 'A' + 10;
        } else if(c == ' ' || c == ':' || c == '-' || c == '\n' || c == '\r' || c == '\t'
                  || c == ',')
        {
            continue;
        } else {
            return std::nullopt;
        }
        if(high < 0) {
            high = digit;
        } else {
            out.push_back(static_cast<std::byte>((high << 4) | digit));
            high = -1;
        }
    }
    if(high >= 0) { return std::nullopt; }   // an odd number of nibbles
    return out;
}

struct LoadResult {
    std::vector<Case>        cases;
    std::vector<std::string> problems;
    DeviceIdentity           device;
};

namespace Detail {

    // Comments are not JSON, and are enabled because these files are
    // documentation as much as data: a case that cannot explain itself beside
    // the bytes it describes tends not to get explained at all.
    inline constexpr glz::opts corpusOptions{.comments = true};

    inline bool accept(CaseFile&&         file,
                       std::string const& source,
                       LoadResult&        into) {
        Case entry;
        entry.source = source;
        entry.file   = std::move(file);
        if(entry.file.name.empty()) {
            into.problems.push_back(source + ": a case has no `name`");
            return false;
        }
        auto const bytes = parseHex(entry.file.frame);
        if(!bytes) {
            into.problems.push_back(source + ": " + entry.file.name + " has no readable `frame`");
            return false;
        }
        entry.frame = *bytes;
        if(entry.file.setup && entry.file.setup->before) {
            for(auto const& preamble : *entry.file.setup->before) {
                auto const decoded = parseHex(preamble);
                if(!decoded) {
                    into.problems.push_back(source + ": " + entry.file.name
                                            + " has an unreadable `setup.before` frame");
                    return false;
                }
                entry.before.push_back(*decoded);
            }
        }
        into.cases.push_back(std::move(entry));
        return true;
    }

}   // namespace Detail

// Every `.json` under `directory`, in sorted order so a run is reproducible.
// `device.json` is the identity, not a case.
[[nodiscard]] inline LoadResult load(std::filesystem::path const& directory) {
    LoadResult result;
    if(!std::filesystem::exists(directory)) {
        result.problems.push_back("no corpus directory at " + directory.string());
        return result;
    }

    std::vector<std::filesystem::path> files;
    for(auto const& entry : std::filesystem::recursive_directory_iterator{directory}) {
        if(entry.is_regular_file() && entry.path().extension() == ".json") {
            files.push_back(entry.path());
        }
    }
    std::ranges::sort(files);

    for(auto const& path : files) {
        std::ifstream const stream{path};
        std::stringstream   buffer;
        buffer << stream.rdbuf();
        std::string const text  = buffer.str();
        auto const        shown = std::filesystem::relative(path, directory).string();

        if(path.filename() == "device.json") {
            DeviceFile device{};
            if(auto const error = glz::read<Detail::corpusOptions>(device, text)) {
                result.problems.push_back(shown + ": " + glz::format_error(error, text));
                continue;
            }
            if(device.mac) { result.device.mac = *device.mac; }
            if(device.ipv4) { result.device.ipv4 = *device.ipv4; }
            if(device.gateway) { result.device.gateway = *device.gateway; }
            if(device.netmask) { result.device.netmask = *device.netmask; }
            continue;
        }

        // A file is an array of cases, or a single one.
        //
        // Which it is decides which error is worth reporting. Trying the array
        // first and printing the *object* parser's complaint when both fail
        // says "expected a brace" about a file that correctly starts with a
        // bracket, and sends the reader looking in the wrong place - so the
        // shape is settled from the first non-space character and only that
        // parser's error is shown.
        auto const first = text.find_first_not_of(" \t\r\n");
        if(first != std::string::npos && text[first] == '[') {
            std::vector<CaseFile> many;
            if(auto const error = glz::read<Detail::corpusOptions>(many, text)) {
                result.problems.push_back(shown + ": " + glz::format_error(error, text));
                continue;
            }
            for(auto& file : many) { (void)Detail::accept(std::move(file), shown, result); }
            continue;
        }
        CaseFile one{};
        if(auto const error = glz::read<Detail::corpusOptions>(one, text)) {
            result.problems.push_back(shown + ": " + glz::format_error(error, text));
            continue;
        }
        (void)Detail::accept(std::move(one), shown, result);
    }
    return result;
}

}   // namespace FrameCorpus

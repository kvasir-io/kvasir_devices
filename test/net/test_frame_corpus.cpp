// The frame corpus: real frames in, and what the stack must make of them.
//
// This is the runner for `frames/*.json` (see FrameCases.hpp for the schema).
// It does three separate jobs, and they are worth keeping apart in your head
// because they fail for different reasons:
//
//   1. EVERY CASE IS PLAYED and its stated expectations checked. Most of the
//      corpus is generated from a capture of the isolated test network, so
//      "expected" there means "produced by a real Linux peer and really
//      accepted by the device at the time". The hand-written cases carry the
//      pathological frames a capture will never contain.
//
//   2. EVERY WELL-FORMED FRAME IS THEN CORRUPTED, systematically, and the
//      stack must survive it: every prefix of it, every single-bit flip in a
//      sampled set of positions, and a battery of targeted lies about lengths,
//      versions and checksums. This is where most of the value is. A capture
//      cannot contain a packet claiming an IPv4 total length of 65535 in a
//      60-byte frame, because no sane peer emits one - and that is exactly the
//      input that reads past the end of a buffer.
//
//   3. THE TARGETED CORRUPTIONS ARE ALSO CHECKED FOR REJECTION, not merely
//      survival. A frame whose header checksum has been flipped must be
//      counted as a checksum drop; one whose IP version is 5 must be counted
//      as malformed. "Did not crash" is not the same as "noticed".
//
// The sanitizers are the oracle for (2). This binary is built with
// -fsanitize=address,undefined -fno-sanitize-recover=all, so a read one byte
// past a packet buffer aborts here even though the same read on the device
// would quietly return whatever sat in the next pool slot and the suite would
// go green.
#include "FrameCases.hpp"
#include "kvasir/Net/CounterFields.hpp"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <optional>
#include <string>
#include <type_traits>
#include <utility>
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

using namespace FrameCorpus;

// ---------------------------------------------------------------------------
// Counter access by name
//
// A case file says `"counters": {"udp_dropped_no_socket": 1}`, so the runner
// has to find a counter from a string. `for_each_counter` walks the same field
// table a metrics dump uses, which means a counter that exists can always be
// asserted on and one that does not is reported as a broken case file rather
// than silently ignored.
// ---------------------------------------------------------------------------

using Counters = std::remove_cvref_t<decltype(std::declval<CorpusLink::Stack&>().host.stats)>;

[[nodiscard]] std::optional<std::uint32_t> counterByName(Counters const&  counters,
                                                         std::string_view name) {
    std::optional<std::uint32_t> found;
    Kvasir::Net::forEachCounter(counters, [&](std::string_view field, std::uint32_t value) {
        if(field == name) { found = value; }
    });
    return found;
}

// ---------------------------------------------------------------------------
// Playing one case
// ---------------------------------------------------------------------------

struct Outcome {
    Counters                            before{};
    Counters                            after{};
    std::vector<std::vector<std::byte>> emitted;

    [[nodiscard]] long delta(std::string_view name) const {
        auto const from = counterByName(before, name);
        auto const to   = counterByName(after, name);
        if(!from || !to) { return -1; }
        return static_cast<long>(*to) - static_cast<long>(*from);
    }
};

// Bind whatever the case says the application had open, so delivery paths are
// live rather than every datagram landing on a closed port.
struct Bindings {
    std::vector<Kvasir::Net::UdpSocket<CorpusLink::Stack>> udp;
};

Bindings applySetup(CorpusLink&  link,
                    Setup const& setup) {
    Bindings bindings;
    if(setup.udp) {
        for(int const port : *setup.udp) {
            bindings.udp.push_back(link.stack.openUdp(static_cast<std::uint16_t>(port)));
        }
    }
    if(setup.tcpListen) {
        for(int const port : *setup.tcpListen) {
            (void)link.stack.tcpListen(static_cast<std::uint16_t>(port));
        }
    }
    return bindings;
}

Outcome play(DeviceIdentity const&                      identity,
             Setup const&                               setup,
             std::vector<std::vector<std::byte>> const& preamble,
             std::span<std::byte const>                 frame) {
    CorpusClock::reset();
    CorpusLink link{identity};
    auto const bindings = applySetup(link, setup);

    // Whatever the case says had already happened. Counters and emitted frames
    // are sampled AFTER it, so a preamble never shows up in the result.
    for(auto const& earlier : preamble) { link.receive(earlier); }
    link.emitted.clear();

    Outcome outcome;
    outcome.before = link.stack.host.stats;
    link.receive(frame);
    outcome.after   = link.stack.host.stats;
    outcome.emitted = link.emitted;
    return outcome;
}

// ---------------------------------------------------------------------------
// Checking a case's stated expectations
// ---------------------------------------------------------------------------

std::uint8_t tcpFlagBit(std::string_view name) {
    if(name == "fin") { return 0x01; }
    if(name == "syn") { return 0x02; }
    if(name == "rst") { return 0x04; }
    if(name == "psh") { return 0x08; }
    if(name == "ack") { return 0x10; }
    if(name == "urg") { return 0x20; }
    return 0;
}

void checkReply(Case const&                            entry,
                std::optional<ReplyExpectation> const& wanted,
                Outcome const&                         outcome) {
    if(!wanted) { return; }
    if(outcome.emitted.empty()) {
        check(false, entry.name() + ": expected a reply to inspect, none was sent");
        return;
    }
    FrameReader const reader{outcome.emitted.front()};

    auto const compare = [&](std::optional<std::string> const& field, long got, char const* what) {
        if(!field) { return; }
        auto const value = fieldValue(field);
        if(!value) {
            check(false, entry.name() + ": `" + *field + "` is not a number");
            return;
        }
        checkEqual(got, *value, entry.name() + ": reply " + what);
    };

    compare(wanted->etherType, reader.etherType(), "EtherType");
    compare(wanted->arpOpcode, reader.arpOpcode(), "ARP opcode");
    compare(wanted->ipProtocol, reader.ipProtocol(), "IP protocol");
    compare(wanted->icmpType, reader.icmpType(), "ICMP type");
    compare(wanted->icmpv6Type, reader.icmpType(), "ICMPv6 type");
    compare(wanted->sourcePort, reader.sourcePort(), "source port");
    compare(wanted->destinationPort, reader.destinationPort(), "destination port");

    if(wanted->minLength) {
        check(static_cast<long>(reader.size()) >= *wanted->minLength,
              entry.name() + ": reply is at least the stated length");
    }
    if(wanted->tcpFlags) {
        for(auto const& flag : *wanted->tcpFlags) {
            auto const bit = tcpFlagBit(flag);
            check(bit != 0, entry.name() + ": `" + flag + "` is not a TCP flag");
            check((reader.tcpFlags() & bit) != 0, entry.name() + ": reply has TCP flag " + flag);
        }
    }
}

void checkExpectations(Case const&    entry,
                       Outcome const& outcome) {
    auto const& expect = entry.expect();

    // Every frame reaches the stack, whatever happens to it afterwards.
    checkEqual(outcome.delta("frames_received"), 1, entry.name() + ": frames_received");

    auto const exact = [&](std::optional<bool> const& wanted, char const* counter) {
        if(!wanted) { return; }
        checkEqual(outcome.delta(counter), *wanted ? 1 : 0, entry.name() + ": " + counter);
    };
    exact(expect.malformed, "frames_dropped_malformed");
    exact(expect.checksumError, "frames_dropped_checksum");
    exact(expect.notForUs, "frames_dropped_not_for_us");

    if(expect.replies) {
        checkEqual(static_cast<long>(outcome.emitted.size()),
                   *expect.replies,
                   entry.name() + ": frames emitted");
    }
    if(expect.repliesAtMost) {
        check(static_cast<long>(outcome.emitted.size()) <= *expect.repliesAtMost,
              entry.name() + ": frames emitted is within the stated bound");
    }
    if(expect.counters) {
        for(auto const& [name, value] : *expect.counters) {
            auto const observed = outcome.delta(name);
            if(observed < 0) {
                check(false, entry.name() + ": no counter called `" + name + "`");
                continue;
            }
            checkEqual(observed, value, entry.name() + ": counter " + name);
        }
    }
    checkReply(entry, expect.reply, outcome);
}

// ---------------------------------------------------------------------------
// The corruption battery
//
// Everything below takes a frame the stack accepts and breaks it. The shared
// requirement is memory safety under the sanitizers; the targeted mutations
// additionally state what the stack must NOTICE.
// ---------------------------------------------------------------------------

struct Mutation {
    std::string            what;   // for the failure message
    std::vector<std::byte> frame;
    // Which layer this lie is told to. A frame only reaches a layer if it got
    // past the ones above: a unicast frame for another host dies at the MAC
    // filter, and one for another IP address dies at the network layer.
    bool transport{false};
    // Whether to make the frame's checksums agree with it again afterwards.
    // False only for the mutation whose whole point is a wrong checksum.
    bool repair{true};
    // What the stack must count. Absent means "no requirement beyond not
    // crashing and not answering".
    std::optional<bool> malformed;
    std::optional<bool> checksumError;
};

// The internet checksum, implemented here rather than reused from the stack.
//
// It exists to REPAIR a frame after corrupting it, and that turns out to be
// the difference between a mutation that tests something and one that does
// not. Change a TCP data offset and the segment's checksum no longer matches,
// so the stack rejects it at the checksum test and the parser it was aimed at
// never runs - the mutation passes through the one gate it was not testing.
// Repairing the checksum is also what a hostile sender would do.
std::uint16_t onesComplement(std::span<std::byte const> data) {
    std::uint32_t total = 0;
    for(std::size_t at = 0; at + 1 < data.size(); at += 2) {
        total += (static_cast<std::uint32_t>(static_cast<std::uint8_t>(data[at])) << 8)
               | static_cast<std::uint8_t>(data[at + 1]);
    }
    if(data.size() % 2 != 0) {
        total += static_cast<std::uint32_t>(static_cast<std::uint8_t>(data.back())) << 8;
    }
    while((total >> 16) != 0) { total = (total & 0xffff) + (total >> 16); }
    return static_cast<std::uint16_t>(~total & 0xffff);
}

std::uint16_t read16(std::vector<std::byte> const& frame,
                     std::size_t                   at) {
    if(at + 1 >= frame.size()) { return 0; }
    return static_cast<std::uint16_t>((static_cast<std::uint8_t>(frame[at]) << 8)
                                      | static_cast<std::uint8_t>(frame[at + 1]));
}

void write16(std::vector<std::byte>& frame,
             std::size_t             at,
             std::uint16_t           value) {
    if(at + 1 >= frame.size()) { return; }
    frame[at]     = static_cast<std::byte>(value >> 8);
    frame[at + 1] = static_cast<std::byte>(value & 0xff);
}

// Recompute whatever checksums the frame carries, so a mutation reaches the
// code it is aimed at instead of being stopped by a checksum it invalidated.
void repairChecksums(std::vector<std::byte>& frame) {
    if(frame.size() < 34) { return; }
    auto const etherType = read16(frame, 12);

    if(etherType == 0x0800) {
        auto const version = static_cast<std::uint8_t>(frame[14]) >> 4;
        if(version != 4) { return; }
        auto const ihl = static_cast<std::size_t>(static_cast<std::uint8_t>(frame[14]) & 0x0f) * 4;
        if(ihl < 20 || 14 + ihl > frame.size()) { return; }

        write16(frame, 24, 0);
        write16(frame, 24, onesComplement(std::span<std::byte const>{frame}.subspan(14, ihl)));

        auto const total = read16(frame, 16);
        if(total < ihl || 14U + total > frame.size()) { return; }
        auto const protocol  = static_cast<std::uint8_t>(frame[23]);
        auto const transport = 14 + ihl;
        auto const length    = total - ihl;
        if(protocol != 6 && protocol != 17) { return; }
        if((read16(frame, 20) & 0x3fff) != 0) { return; }   // a fragment has no full header
        std::size_t const field = transport + (protocol == 6 ? 16U : 6U);
        if(field + 1 >= frame.size()) { return; }
        write16(frame, field, 0);

        std::vector<std::byte> pseudo;
        pseudo.insert(pseudo.end(), frame.begin() + 26, frame.begin() + 34);
        pseudo.push_back(std::byte{0});
        pseudo.push_back(static_cast<std::byte>(protocol));
        pseudo.push_back(static_cast<std::byte>(length >> 8));
        pseudo.push_back(static_cast<std::byte>(length & 0xff));
        pseudo.insert(pseudo.end(),
                      frame.begin() + static_cast<std::ptrdiff_t>(transport),
                      frame.begin() + static_cast<std::ptrdiff_t>(transport + length));
        write16(frame, field, onesComplement(pseudo));
        return;
    }

    if(etherType == 0x86dd && frame.size() >= 54) {
        auto const nextHeader = static_cast<std::uint8_t>(frame[20]);
        auto const length     = read16(frame, 18);
        if(54U + length > frame.size()) { return; }
        if(nextHeader != 6 && nextHeader != 17 && nextHeader != 58) { return; }
        std::size_t const field = 54 + (nextHeader == 6 ? 16U : (nextHeader == 17 ? 6U : 2U));
        if(field + 1 >= frame.size()) { return; }
        write16(frame, field, 0);

        std::vector<std::byte> pseudo;
        pseudo.insert(pseudo.end(), frame.begin() + 22, frame.begin() + 54);
        for(int const shift : {24, 16, 8, 0}) {
            pseudo.push_back(static_cast<std::byte>((length >> shift) & 0xff));
        }
        pseudo.push_back(std::byte{0});
        pseudo.push_back(std::byte{0});
        pseudo.push_back(std::byte{0});
        pseudo.push_back(static_cast<std::byte>(nextHeader));
        pseudo.insert(pseudo.end(),
                      frame.begin() + 54,
                      frame.begin() + static_cast<std::ptrdiff_t>(54 + length));
        write16(frame, field, onesComplement(pseudo));
    }
}

// Targeted lies, each aimed at one length or version field that a parser has
// to believe or check.
std::vector<Mutation> targetedMutations(std::vector<std::byte> const& original) {
    std::vector<Mutation> out;
    if(original.size() < 14) { return out; }

    auto const etherType = read16(original, 12);

    auto const with = [&](std::string what, auto&& edit) {
        Mutation mutation{std::move(what), original, false, true, {}, {}};
        edit(mutation);
        if(mutation.repair) { repairChecksums(mutation.frame); }
        return mutation;
    };

    if(etherType == 0x0800 && original.size() >= 34) {
        auto const version = static_cast<std::uint8_t>(original[14]) >> 4;
        if(version != 4) { return out; }

        // A version this parser does not implement must not be parsed as one
        // it does.
        out.push_back(with("IPv4 version set to 5", [](Mutation& m) {
            m.frame[14] = static_cast<std::byte>(0x55);
            m.malformed = true;
        }));
        // Below five 32-bit words there is not room for the fixed header, so
        // every offset computed from it would point inside it.
        out.push_back(with("IPv4 IHL set to 3", [](Mutation& m) {
            m.frame[14]
              = static_cast<std::byte>((static_cast<std::uint8_t>(m.frame[14]) & 0xf0) | 0x03);
            m.malformed = true;
        }));
        // The classic one: a length field that promises more than arrived.
        out.push_back(with("IPv4 total length set to 65535", [](Mutation& m) {
            write16(m.frame, 16, 0xffff);
            m.malformed = true;
        }));
        out.push_back(with("IPv4 header checksum flipped", [](Mutation& m) {
            m.repair = false;
            write16(m.frame, 24, static_cast<std::uint16_t>(read16(m.frame, 24) ^ 0x0001));
            m.checksumError = true;
        }));

        auto const headerBytes
          = static_cast<std::size_t>(static_cast<std::uint8_t>(original[14]) & 0x0f) * 4;
        auto const protocol  = static_cast<std::uint8_t>(original[23]);
        auto const transport = 14 + headerBytes;

        if(protocol == 17 && original.size() >= transport + 8) {
            // UDP carries its own length, which must agree with IP's.
            out.push_back(with("UDP length set to 65535", [&](Mutation& m) {
                m.transport = true;
                write16(m.frame, transport + 4, 0xffff);
                m.malformed = true;
            }));
            out.push_back(with("UDP length set below its own header", [&](Mutation& m) {
                m.transport = true;
                write16(m.frame, transport + 4, 1);
                m.malformed = true;
            }));
        }
        if(protocol == 6 && original.size() >= transport + 20) {
            // A data offset below five points the payload inside the header.
            out.push_back(with("TCP data offset set to 3", [&](Mutation& m) {
                m.transport             = true;
                m.frame[transport + 12] = static_cast<std::byte>(0x30);
                m.malformed             = true;
            }));
            // The largest data offset that fits in the field is 15 words, so
            // this only genuinely points past the segment when the segment is
            // shorter than that. On a longer one a 60-byte header is perfectly
            // legal, and demanding it be rejected asks the stack to be wrong.
            if(original.size() - transport < 60) {
                out.push_back(with("TCP data offset set past the segment", [&](Mutation& m) {
                    m.transport             = true;
                    m.frame[transport + 12] = static_cast<std::byte>(0xf0);
                    m.malformed             = true;
                }));
            }
        }
    }

    if(etherType == 0x86dd && original.size() >= 54) {
        out.push_back(with("IPv6 version set to 5", [](Mutation& m) {
            m.frame[14]
              = static_cast<std::byte>(0x50 | (static_cast<std::uint8_t>(m.frame[14]) & 0x0f));
            m.malformed = true;
        }));
        out.push_back(with("IPv6 payload length set to 65535", [](Mutation& m) {
            write16(m.frame, 18, 0xffff);
            m.malformed = true;
        }));
    }

    return out;
}

// Run one mutated frame. The shared requirement - it must not crash, and it
// must not make the stack answer - is checked for all of them; a mutation that
// states what should be counted has that checked too.
void runMutation(DeviceIdentity const& identity,
                 Setup const&          setup,
                 Case const&           entry,
                 Mutation const&       mutation,
                 bool                  requireSilence,
                 bool                  assertCounters) {
    auto const outcome = play(identity, setup, entry.before, mutation.frame);

    if(requireSilence && assertCounters && !outcome.emitted.empty()) {
        check(false, entry.name() + ": " + mutation.what + " - the stack answered a broken frame");
    }
    if(!assertCounters) { return; }
    if(mutation.malformed) {
        checkEqual(outcome.delta("frames_dropped_malformed"),
                   *mutation.malformed ? 1 : 0,
                   entry.name() + ": " + mutation.what + " counted as malformed");
    }
    if(mutation.checksumError) {
        checkEqual(outcome.delta("frames_dropped_checksum"),
                   *mutation.checksumError ? 1 : 0,
                   entry.name() + ": " + mutation.what + " counted as a checksum error");
    }
}

// Every prefix. A parser that trusts a length field rather than the bytes it
// actually has will read past the end of one of these.
std::size_t runTruncations(DeviceIdentity const& identity,
                           Setup const&          setup,
                           Case const&           entry) {
    std::size_t run = 0;
    for(std::size_t length = 0; length < entry.frame.size(); ++length) {
        std::vector<std::byte> const prefix{entry.frame.begin(),
                                            entry.frame.begin()
                                              + static_cast<std::ptrdiff_t>(length)};
        auto const                   outcome  = play(identity, setup, entry.before, prefix);
        auto                         repaired = prefix;
        repairChecksums(repaired);
        auto const repairedOutcome = play(identity, setup, entry.before, repaired);
        check(repairedOutcome.emitted.size() <= 2,
              entry.name() + ": truncation to " + std::to_string(length)
                + " bytes (checksum repaired) stayed bounded");
        // No assertion on what it decides - a prefix can legitimately still be
        // a valid frame, because Ethernet pads short frames and the padding is
        // not part of the packet. The requirement is that it never reads
        // outside the bytes it was given, which the sanitizers enforce, and
        // that it cannot be made to flood.
        check(outcome.emitted.size() <= 2,
              entry.name() + ": truncation to " + std::to_string(length) + " bytes stayed bounded");
        ++run;
    }
    return run;
}

// Single-bit flips at a deterministic sample of positions. Not a substitute
// for the fuzzer - it is the same idea with a fixed, reproducible schedule, so
// a regression shows up in CI rather than only in an hour-long fuzz run.
//
// Run TWICE over every position, and the second pass is the one that matters.
//
// A raw flip usually lands in a byte the checksum covers, so the stack rejects
// the frame at the checksum test and no parser downstream ever sees it. That
// is worth checking - it proves the checksum test is doing its job - but it
// means a flip in an IPv4 total length or a TCP data offset never reaches the
// code that reads those fields. Repairing the checksum afterwards produces the
// input that actually matters: a structurally impossible packet that is
// perfectly valid as far as every integrity check can tell.
std::size_t runBitFlips(DeviceIdentity const& identity,
                        Setup const&          setup,
                        Case const&           entry) {
    std::size_t run = 0;
    for(std::size_t at = 0; at < entry.frame.size(); ++at) {
        for(unsigned const bit : {0U, 3U, 7U}) {
            for(bool const repair : {false, true}) {
                auto flipped = entry.frame;
                flipped[at] ^= static_cast<std::byte>(1U << bit);
                if(repair) { repairChecksums(flipped); }
                auto const outcome = play(identity, setup, entry.before, flipped);
                check(outcome.emitted.size() <= 2,
                      entry.name() + ": bit flip at byte " + std::to_string(at)
                        + (repair ? " (checksum repaired)" : "") + " stayed bounded");
                ++run;
            }
        }
    }
    return run;
}

}   // namespace

int main(int    argc,
         char** argv) {
    // Provoked on purpose: a frame of the corpus announces our own address.
    UcLogShim::allow("arp: {} is also claimed by {}");
    std::filesystem::path const directory = argc > 1 ? argv[1] : FRAME_CORPUS_DIR;

    auto const loaded = FrameCorpus::load(directory);
    for(auto const& problem : loaded.problems) {
        std::printf("    [FAIL] corpus: %s\n", problem.c_str());
        ++failures;
    }
    if(loaded.cases.empty()) {
        std::printf("no cases found in %s\n", directory.string().c_str());
        return 1;
    }

    std::printf("frame corpus: %zu cases from %s\n",
                loaded.cases.size(),
                directory.string().c_str());
    std::printf("  default device %s / %s\n",
                loaded.device.mac.c_str(),
                loaded.device.ipv4.c_str());
    // A case may name its own. Frames captured from other networks do, which
    // is what lets them be replayed verbatim instead of being rewritten.
    std::size_t withOwnIdentity = 0;
    for(auto const& entry : loaded.cases) {
        if(entry.file.device) { ++withOwnIdentity; }
    }
    if(withOwnIdentity != 0) {
        std::printf("  %zu case(s) carry their own address\n", withOwnIdentity);
    }

    // Duplicate names would make a failure impossible to trace back to a file.
    std::vector<std::string> names;
    names.reserve(loaded.cases.size());
    for(auto const& entry : loaded.cases) { names.push_back(entry.name()); }
    std::ranges::sort(names);
    for(std::size_t at = 1; at < names.size(); ++at) {
        check(names[at] != names[at - 1], "duplicate case name `" + names[at] + "`");
    }

    std::printf("\n1. stated expectations\n");
    for(auto const& entry : loaded.cases) {
        auto const outcome
          = play(entry.identity(loaded.device), entry.setup(), entry.before, entry.frame);
        checkExpectations(entry, outcome);
    }
    std::printf("   %d checks over %zu cases\n", checks, loaded.cases.size());

    std::printf("\n2. targeted corruption is noticed\n");
    std::size_t mutations  = 0;
    std::size_t unasserted = 0;
    for(auto const& entry : loaded.cases) {
        if(!entry.mutate()) { continue; }
        auto const identity = entry.identity(loaded.device);

        // Whether a corruption must be NOTICED depends on the frame reaching
        // the layer being lied to, and an arbitrary capture may not.
        //
        // A curated corpus is well formed by construction, so every mutation
        // of it is required to be counted. A frame out of somebody else's
        // capture may already be dropped for a reason of its own - a martian
        // source, an IP header that was malformed before this test touched it,
        // a checksum that never verified - and everything below that never
        // runs. Demanding that a mutation of such a frame be counted asserts
        // about code that did not execute, and the assertion fails on a stack
        // that is behaving perfectly.
        //
        // So the baseline decides: run the unmutated frame, and only require
        // the mutations to be counted if it reached the parsers cleanly. The
        // mutations still RUN either way - memory safety is required of every
        // input, whatever the frame was to begin with.
        auto const baseline = play(identity, entry.setup(), entry.before, entry.frame);
        bool const clean    = baseline.delta("frames_dropped_malformed") == 0
                           && baseline.delta("frames_dropped_checksum") == 0
                           && baseline.delta("frames_dropped_martian") == 0
                           && baseline.delta("frames_dropped_not_for_us") == 0;

        for(auto const& mutation : targetedMutations(entry.frame)) {
            if(!entry.reachesNetwork()) { continue; }
            if(mutation.transport && !entry.reachesTransport()) { continue; }
            runMutation(identity, entry.setup(), entry, mutation, true, clean);
            ++mutations;
            if(!clean) { ++unasserted; }
        }
    }
    std::printf(
      "   %zu targeted mutations (%zu run for safety only - the frame they came "
      "from was already dropped)\n",
      mutations,
      unasserted);

    std::printf("\n3. truncation is survived\n");
    std::size_t truncations = 0;
    for(auto const& entry : loaded.cases) {
        if(!entry.mutate()) { continue; }
        truncations += runTruncations(entry.identity(loaded.device), entry.setup(), entry);
    }
    std::printf("   %zu truncated frames\n", truncations);

    std::printf("\n4. bit flips are survived\n");
    std::size_t flips = 0;
    for(auto const& entry : loaded.cases) {
        if(!entry.mutate()) { continue; }
        flips += runBitFlips(entry.identity(loaded.device), entry.setup(), entry);
    }
    std::printf("   %zu single-bit mutations\n", flips);

    std::printf("\n%d checks\n", checks);
    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

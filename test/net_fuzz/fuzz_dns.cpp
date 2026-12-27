// Fuzz the DNS resolver by answering its questions.
//
// This target used to include only DnsMessage.hpp and walk the reader
// primitives directly. That was worth doing and is now finished: a soak ran
// it 35.5 million times, it reached 52 edges, and its corpus - 127
// inputs totalling four kilobytes - did not grow once. A saturated fuzzer, on a
// target far smaller than the comment above it claimed.
//
// The claim was that this is "the parser most worth fuzzing in the whole stack:
// it consumes unauthenticated UDP from a server anyone can impersonate". True,
// and the old target never fed a reply to a resolver. Everything that makes
// that sentence interesting - matching a reply to an outstanding query, the
// transaction id, the answer walk, the cache and its TTLs - lives in Dns.hpp,
// which no fuzz target reached at all.
//
// So this drives the real client: start a lookup, take the query off the wire,
// and hand the fuzzer's bytes back as the reply. The reader primitives are
// still covered, because the resolver parses its replies with them - this
// strictly subsumes what the target did before.

#include "HostEnvironment.hpp"
#include "kvasir/Net/Dns.hpp"

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <span>
#include <vector>

using namespace Kvasir::Net;
using NetFuzz::FuzzClock;
using NetFuzz::FuzzTraits;

namespace {

using Stack = NetFuzz::NullLink::Stack;

Ipv4Address const ourIp{"192.0.2.50"};
Ipv4Address const serverIp{"192.0.2.1"};
MacAddress const  ourMac{"02:00:00:00:00:01"};
MacAddress const  serverMac{"02:00:00:00:00:aa"};

// Where the client's question went out from, and the transaction id it used.
// Read off the wire rather than out of the client, because DnsClient::Query is
// private - and because it is what a server actually has to work from.
struct Question {
    bool          present{false};
    std::uint16_t clientPort{};
    std::uint16_t id{};
};

[[nodiscard]] Question questionFrom(std::vector<std::byte> const& frame) {
    Question q{};
    if(frame.size() < 14 + 20 + 8 + 12) { return q; }
    if(frame[14 + 9] != static_cast<std::byte>(std::to_underlying(IpProto::udp))) { return q; }
    auto const view = std::span<std::byte const>{frame};
    if(loadBigEndian<std::uint16_t>(view, 14 + 20 + 2) != 53) { return q; }
    q.present    = true;
    q.clientPort = loadBigEndian<std::uint16_t>(view, 14 + 20 + 0);
    q.id         = loadBigEndian<std::uint16_t>(view, 14 + 20 + 8);
    return q;
}

// Ethernet + IPv4 + UDP from the server, carrying `payload`.
[[nodiscard]] std::vector<std::byte> replyFrame(std::span<std::byte const> payload,
                                                std::uint16_t              toPort) {
    std::vector<std::byte> udp(8 + payload.size(), std::byte{0});
    storeBigEndian<std::uint16_t>(udp, 0, 53);
    storeBigEndian<std::uint16_t>(udp, 2, toPort);
    storeBigEndian<std::uint16_t>(udp, 4, static_cast<std::uint16_t>(udp.size()));
    std::ranges::copy(payload, udp.begin() + 8);
    storeBigEndian<std::uint16_t>(udp, 6, l4Checksum(serverIp, ourIp, 17, udp));

    std::vector<std::byte> frame(14 + 20 + udp.size(), std::byte{0});
    std::ranges::copy(ourMac.octets, frame.begin());
    std::ranges::copy(serverMac.octets, frame.begin() + 6);
    storeBigEndian<std::uint16_t>(frame, 12, 0x0800);
    frame[14] = std::byte{0x45};
    storeBigEndian<std::uint16_t>(frame, 14 + 2, static_cast<std::uint16_t>(20 + udp.size()));
    frame[14 + 8] = std::byte{64};
    frame[14 + 9] = static_cast<std::byte>(std::to_underlying(IpProto::udp));
    std::ranges::copy(serverIp.octets, frame.begin() + 14 + 12);
    std::ranges::copy(ourIp.octets, frame.begin() + 14 + 16);
    storeBigEndian<std::uint16_t>(frame,
                                  14 + 10,
                                  ipChecksum(std::span<std::byte const>{frame}.subspan(14, 20)));
    std::ranges::copy(udp, frame.begin() + 14 + 20);
    return frame;
}

}   // namespace

extern "C" int LLVMFuzzerTestOneInput(std::uint8_t const* data,
                                      std::size_t         size) {
    FuzzClock::reset();
    NetFuzz::NullLink link{};
    auto&             stack = link.stack;
    stack.host.secret       = NetFuzz::testKey(0xd45U);
    stack.arp.insert(serverIp, serverMac, FuzzClock::now());

    DnsClient<Stack, FuzzClock, FuzzTraits> dns{stack};
    dns.setServer(IpAddr{serverIp});
    dns.start();

    link.lastFrame.clear();
    auto const handle   = dns.resolve("example.test");
    auto const question = questionFrom(link.lastFrame);
    if(!question.present) { return 0; }   // no socket: nothing to answer

    std::vector<std::byte> payload(size);
    if(size > 0) { std::memcpy(payload.data(), data, size); }

    // Splice the transaction id in, the way a real server echoes it.
    //
    // Without this every input is rejected by the id check and the fuzzer
    // spends its whole budget on that one branch - which is precisely how this
    // target came to sit at 52 edges. Whether a MISMATCHED id is refused is a
    // question about one comparison, and test_dns_sntp.cpp answers it; what is
    // worth millions of runs is everything the resolver does after it.
    if(payload.size() >= 2) { storeBigEndian<std::uint16_t>(payload, 0, question.id); }

    auto frame = replyFrame(payload, question.clientPort);
    stack.onFrame(std::span<std::byte>{frame}, FuzzClock::now());
    dns.service(NetFuzz::tick());

    // Read whatever the resolver decided, so a wrong answer that only shows up
    // on access is reachable, and let it retry and time out.
    (void)dns.status(handle);
    (void)dns.address(handle);

    // And what the reply left in the cache - an address, or a negative answer for the name or for one type (RFC
    // 2308 section 5) - asked for again in both families. An answer that is not cached asks again on the wire.
    for(bool const wantV6 : {false, true}) {
        auto const again = dns.resolve("example.test", wantV6);
        (void)dns.status(again);
        (void)dns.address(again);
        dns.release(again);
    }
    for(int i = 0; i < 3; ++i) {
        FuzzClock::advance(std::chrono::milliseconds{2500});
        stack.serviceFast(FuzzClock::now());
        stack.serviceSlow(FuzzClock::now());
        dns.service(NetFuzz::tick());
    }
    (void)dns.status(handle);
    dns.release(handle);

    // A different entry point with a different threat model: names that arrive
    // from configuration rather than from the wire.
    if(size > 1) {
        std::string_view const text{reinterpret_cast<char const*>(data), size};
        (void)DnsName::fromText(text);
    }
    return 0;
}

// The iperf2 servers over the host stack: UDP datagrams with iperf's header delivered as
// frames, the sequence arithmetic (loss, reordering), the report that answers the last
// datagram and its wire format; a TCP connection's bytes counted through the pool.
#include "HostEnvironment.hpp"
#include "kvasir/Net/Checksum.hpp"
#include "kvasir/Net/Iperf.hpp"
#include "kvasir/Net/UdpPort.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <limits>
#include <string>
#include <utility>
#include <vector>

using namespace Kvasir::Net;
using NetFuzz::FuzzClock;
using NetFuzz::FuzzTraits;

namespace {

int failures = 0;
int checks   = 0;

void check(bool               ok,
           std::string const& what) {
    ++checks;
    std::printf("  %-70s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

using Stack = NetFuzz::NullLink::Stack;

Ipv4Address const ourIp{NetFuzz::FuzzConfig::ipConfig.ownIp};
Ipv4Address const clientIp{"192.0.2.9"};
MacAddress const  clientMac{"02:00:00:00:00:aa"};

struct HostEth {
    using Stack     = NetFuzz::NullLink::Stack;
    using Clock     = FuzzClock;
    using UdpSocket = Kvasir::Net::UdpSocket<Stack>;

    Stack* stack{};

    UdpSocket openUdp(std::uint16_t port,
                      PortClass     which) {
        return stack->openUdp(port, which);
    }
};

struct Board {
    NetFuzz::NullLink link;
    HostEth           eth{};

    Board() {
        FuzzClock::reset();
        eth.stack           = &link.stack;
        link.stack.host.mac = MacAddress{"02:00:00:00:00:01"};
        link.stack.arp.insert(clientIp, clientMac, FuzzClock::now());
    }

    Board(Board const&)            = delete;
    Board& operator=(Board const&) = delete;

    void tick(std::chrono::milliseconds by) {
        FuzzClock::advance(by);
        link.stack.serviceFast(FuzzClock::now());
        link.stack.serviceSlow(FuzzClock::now());
    }

    void deliverUdp(std::vector<std::byte> const& payload,
                    std::uint16_t                 fromPort,
                    std::uint16_t                 toPort) {
        std::vector<std::byte> udp(8 + payload.size(), std::byte{0});
        storeBigEndian<std::uint16_t>(udp, 0, fromPort);
        storeBigEndian<std::uint16_t>(udp, 2, toPort);
        storeBigEndian<std::uint16_t>(udp, 4, static_cast<std::uint16_t>(udp.size()));
        std::ranges::copy(payload, udp.begin() + 8);
        storeBigEndian<std::uint16_t>(udp, 6, l4Checksum(clientIp, ourIp, 17, udp));

        std::vector<std::byte> frame(14 + 20 + udp.size(), std::byte{0});
        std::ranges::copy(link.stack.host.mac.octets, frame.begin());
        std::ranges::copy(clientMac.octets, frame.begin() + 6);
        storeBigEndian<std::uint16_t>(frame, 12, 0x0800);
        frame[14] = std::byte{0x45};
        storeBigEndian<std::uint16_t>(frame, 14 + 2, static_cast<std::uint16_t>(20 + udp.size()));
        frame[14 + 8] = std::byte{64};
        frame[14 + 9] = static_cast<std::byte>(std::to_underlying(IpProto::udp));
        std::ranges::copy(clientIp.octets, frame.begin() + 14 + 12);
        std::ranges::copy(ourIp.octets, frame.begin() + 14 + 16);
        storeBigEndian<std::uint16_t>(
          frame,
          14 + 10,
          ipChecksum(std::span<std::byte const>{frame}.subspan(14, 20)));
        std::ranges::copy(udp, frame.begin() + 14 + 20);
        link.stack.onFrame(std::span<std::byte>{frame}, FuzzClock::now());
    }

    // An iperf datagram as iperf 2.2.1 sends it (include/payloads.h, `struct UDP_datagram`): id, tv_sec, tv_usec,
    // id2 - sixteen bytes - and padding to `size`. id2 is the sequence number's high half: all ones behind a
    // negative id, as a 64-bit negative number splits.
    std::vector<std::byte> datagram(std::int32_t id,
                                    std::size_t  size = 64) {
        return datagramSentAt(id,
                              std::chrono::duration_cast<std::chrono::microseconds>(
                                FuzzClock::now().time_since_epoch()),
                              size);
    }

    // Stamped with a send time of the test's choosing: the client's clock, which only has to
    // tick at the same rate as ours (jitter compares transits, so the offset cancels).
    static std::vector<std::byte> datagramSentAt(std::int32_t              id,
                                                 std::chrono::microseconds sentAt,
                                                 std::size_t               size = 64) {
        std::vector<std::byte> d(size, std::byte{0});
        storeBigEndian<std::uint32_t>(d, 0, static_cast<std::uint32_t>(id));
        storeBigEndian<std::uint32_t>(d, 4, static_cast<std::uint32_t>(sentAt.count() / 1'000'000));
        storeBigEndian<std::uint32_t>(d, 8, static_cast<std::uint32_t>(sentAt.count() % 1'000'000));
        storeBigEndian<std::uint32_t>(d, 12, id < 0 ? 0xffff'ffffU : 0U);
        return d;
    }

    // The UDP payload of the last frame sent, if it went to the client's port.
    std::vector<std::byte> lastUdpPayload(std::uint16_t toPort) {
        auto const& f = link.lastFrame;
        if(f.size() < 14 + 20 + 8) { return {}; }
        if(f[14 + 9] != static_cast<std::byte>(std::to_underlying(IpProto::udp))) { return {}; }
        auto const view = std::span<std::byte const>{f};
        if(loadBigEndian<std::uint16_t>(view, 14 + 20 + 2) != toPort) { return {}; }
        auto const payload = view.subspan(14 + 20 + 8);
        return {payload.begin(), payload.end()};
    }
};

void udpRun() {
    std::printf("udp: a run with a gap and a late arrival, then the report\n");
    Board                              board{};
    iperf::UdpServer<UdpPort<HostEth>> server{
      UdpPort<HostEth>{board.eth, iperf::defaultPort}
    };

    server.service(NetFuzz::tick());   // binds

    constexpr std::uint16_t clientPort = 40000;
    // What an iperf 2.2.1 client sends starts at 1 (src/Client.cpp: `reportstruct->packetID = 1`).
    // 1 2 3 (4 missing) 5 6, then 4 arrives late, then 7 8
    for(auto const id : {1, 2, 3, 5, 6, 4, 7, 8}) {
        board.deliverUdp(board.datagram(id, 100), clientPort, iperf::defaultPort);
        server.service(NetFuzz::tick());
        board.tick(std::chrono::milliseconds{10});
    }
    check(server.totals().reports == 0, "no report before the last datagram");
    check(server.takeInterval() == 800, "800 bytes in the interval");

    board.link.lastFrame.clear();
    board.deliverUdp(board.datagram(-9, 100), clientPort, iperf::defaultPort);
    server.service(NetFuzz::tick());

    auto const& t = server.totals();
    check(t.reports == 1, "one report sent");
    check(t.datagrams == 9, "nine datagrams counted (the last one included)");
    check(t.lost == 0, "the late datagram took its loss back");
    check(t.outOfOrder == 1, "one out of order");
    check(t.bytes == 900, "900 bytes");

    auto const reply = board.lastUdpPayload(clientPort);
    // iperf 2.2.1: the client reads the report at `(UDP_datagram*)buffer + 1` (src/Client.cpp), that is behind
    // sixteen bytes, and `struct server_hdr_v1` is ten 32-bit words (include/payloads.h). The numbers are spelled
    // here and not read from Iperf.hpp: the test must be able to disagree with it.
    check(reply.size() == 16 + 10 * 4,
          "the report is 56 bytes: the 16-byte datagram header and ten words");
    if(reply.size() == 16 + 10 * 4) {
        auto const word = [&](std::size_t n) {
            return loadBigEndian<std::uint32_t>(std::span<std::byte const>{reply}, 16 + 4 * n);
        };
        check(static_cast<std::int32_t>(
                loadBigEndian<std::uint32_t>(std::span<std::byte const>{reply}, 0))
                == -9,
              "the last header is echoed");
        check(loadBigEndian<std::uint32_t>(std::span<std::byte const>{reply}, 12) == 0xffff'ffffU,
              "its fourth word (id2) included");
        check(word(0) == iperf::headerVersion1, "flags = HEADER_VERSION1");
        check(word(1) == 0 && word(2) == 900, "total bytes");
        check(word(3) == 0 && word(4) >= 80'000, "stop time about 80 ms");
        check(word(5) == 0, "error count 0");
        check(word(6) == 1, "out of order 1");
        check(word(7) == 9, "datagram count 9");
    }
    check(server.takeInterval() == 100, "the last datagram's 100 bytes are in the next interval");

    // A second run starts fresh: 1, (2 missing), 3, and the last one is the fourth.
    for(auto const id : {1, 3}) {
        board.deliverUdp(board.datagram(id, 100), clientPort, iperf::defaultPort);
        server.service(NetFuzz::tick());
    }
    board.deliverUdp(board.datagram(-4, 100), clientPort, iperf::defaultPort);
    server.service(NetFuzz::tick());
    check(server.totals().reports == 2 && server.lastReport().lost == 1, "second run: one lost");
    // iperf 2.2.1 src/Reporter.c: `stats->cntDatagrams = stats->PacketID` - the count in the report is the highest
    // sequence number, what the client sent, not what arrived.
    check(server.lastReport().datagrams == 4,
          "the report's count is the highest sequence number, 4");
    check(server.totals().datagrams == 9 + 3, "while three datagrams arrived");
}

// The accounting of iperf 2.2.1's own server (src/Reporter.c, reporter_handle_packet_oneway_transit, and the end of
// a run further down), which is what the client's "Lost/Total" line is made for:
//   - sequence numbers start at 1; a 0 is not accounted;
//   - a number at or below the highest seen arrived out of order; a jump past the next one is a gap;
//   - the last datagram (negative id) is a datagram with the number -id (src/Server.cpp, ReadPacketID);
//   - lost = gaps - out of order, not below zero; the datagram count is the highest number seen.
struct Run {
    std::vector<std::int32_t> ids;
    std::uint32_t             lost;
    std::uint32_t             outOfOrder;
    std::uint32_t             datagrams;
    char const*               what;
};

void udpAccounting() {
    std::printf("udp: loss and reordering as iperf's own server counts them\n");
    for(auto const& run :
        {
          Run{{1, 2, 3, 4, 5, -6},
              0, 0,
              6,    "a clean run from 1 has no loss (a first id of 1 is not a gap)"                           },
          Run{      {0, 1, 2, -3}, 0, 0, 3,          "an id of 0, as old clients start with, is not accounted"},
          Run{      {1, 2, 3, -7}, 3, 0, 7,        "datagrams missing before the last one are seen through it"},
          Run{               {-1}, 0, 0, 1,                                  "a run of only the last datagram"},
          Run{   {1, 2, 2, 5, -6},
              1, 1,
              6, "a duplicate before a gap of two: lost is gaps less late arrivals"                           },
          Run{      {1, 1, 1, -2}, 0, 2, 2,                          "more late arrivals than gaps: lost is 0"},
          Run{      {3, 1, 2, -4}, 0, 2, 4,       "the first two arriving late close the gap the third opened"},
          Run{{5, 4, 3, 2, 1, -6}, 0, 4, 6,                                                 "a run in reverse"}
    })
    {
        Board                              board{};
        iperf::UdpServer<UdpPort<HostEth>> server{
          UdpPort<HostEth>{board.eth, iperf::defaultPort}
        };
        server.service(NetFuzz::tick());   // binds
        for(auto const id : run.ids) {
            board.deliverUdp(board.datagram(id), 40000, iperf::defaultPort);
            server.service(NetFuzz::tick());
        }
        auto const& report = server.lastReport();
        check(server.totals().reports == 1 && report.lost == run.lost
                && report.outOfOrder == run.outOfOrder && report.datagrams == run.datagrams,
              run.what);
        check(server.totals().datagrams == run.ids.size(),
              "  and every datagram that arrived is counted");
    }
}

void udpRepeatedLastDatagram() {
    std::printf("udp: the client repeats its last datagram until it sees the report\n");
    Board                              board{};
    iperf::UdpServer<UdpPort<HostEth>> server{
      UdpPort<HostEth>{board.eth, iperf::defaultPort}
    };
    server.service(NetFuzz::tick());   // binds
    constexpr std::uint16_t clientPort = 40000;
    for(auto const id : {1, 2, 4}) {
        board.deliverUdp(board.datagram(id, 100), clientPort, iperf::defaultPort);
        server.service(NetFuzz::tick());
    }
    auto const last = board.datagram(-5, 100);
    board.deliverUdp(last, clientPort, iperf::defaultPort);
    server.service(NetFuzz::tick());
    auto const first = board.lastUdpPayload(clientPort);
    check(server.totals().reports == 1 && first.size() == 56, "the run ends in a report");

    // The reply got lost: the client sends the very same datagram again (src/Client.cpp, AwaitServerFinPacket).
    board.link.lastFrame.clear();
    board.tick(std::chrono::milliseconds{250});
    board.deliverUdp(last, clientPort, iperf::defaultPort);
    server.service(NetFuzz::tick());
    check(board.lastUdpPayload(clientPort) == first,
          "the same datagram again gets the same report again");
    check(server.totals().reports == 1 && server.totals().reportsRepeated == 1,
          "counted as a repeat, not as a second run");
    check(server.totals().datagrams == 4 && server.lastReport().lost == 1,
          "and the run's numbers are untouched");

    // The same last datagram from another port is another client's: a run of its own.
    board.link.lastFrame.clear();
    board.deliverUdp(last, 40001, iperf::defaultPort);
    server.service(NetFuzz::tick());
    check(server.totals().reports == 2 && !board.lastUdpPayload(40001).empty(),
          "from another port it is a run of its own");

    // iperf 2.2.1 numbers its repeats on, one higher each time: still the old run's end, its numbers untouched.
    // Taken for runs of their own, each had all the datagrams before it lost.
    for(auto const id : {-6, -7, -8}) {
        board.link.lastFrame.clear();
        board.deliverUdp(board.datagram(id, 100), 40001, iperf::defaultPort);
        server.service(NetFuzz::tick());
        check(!board.lastUdpPayload(40001).empty() && server.lastReport().datagrams == 5
                && server.lastReport().lost == 4,
              "a repeat numbered on gets the report again");
    }
    check(server.totals().reports == 2 && server.totals().reportsRepeated == 4
            && server.totals().lost == 5,
          "counted as repeats, not as runs with all before them lost");

    // A last datagram with a lower number than the one reported is no repeat: a run of only it.
    board.deliverUdp(board.datagram(-3, 100), 40001, iperf::defaultPort);
    server.service(NetFuzz::tick());
    check(server.totals().reports == 3 && server.totals().reportsRepeated == 4
            && server.lastReport().datagrams == 3 && server.lastReport().lost == 2,
          "a last datagram with a lower number is a run of its own, two missing before it");

    // And once new data has arrived, a last datagram ends that new run.
    board.deliverUdp(board.datagram(1, 100), clientPort, iperf::defaultPort);
    server.service(NetFuzz::tick());
    board.deliverUdp(board.datagram(-2, 100), clientPort, iperf::defaultPort);
    server.service(NetFuzz::tick());
    check(server.totals().reports == 4 && server.lastReport().datagrams == 2
            && server.lastReport().lost == 0,
          "after new data the next last datagram ends the new run");
}

void udpJitter() {
    std::printf("udp: jitter, RFC 1889 A.8\n");
    Board                              board{};
    iperf::UdpServer<UdpPort<HostEth>> server{
      UdpPort<HostEth>{board.eth, iperf::defaultPort}
    };
    server.service(NetFuzz::tick());   // binds
    constexpr std::uint16_t clientPort = 40000;

    // Sent 20 ms apart; transits 10, 26, 10 ms. J += (|D| - J) / 16 with D the change in transit:
    // 16 ms -> J = 1000 us, then 16 ms again -> J = 1000 + (16000 - 1000) / 16 = 1937 us. The last datagram is a
    // datagram too: its transit is 10 ms again, D = 0, J = 1937 - 1937 / 16 = 1816 us.
    using std::chrono::microseconds;
    using std::chrono::milliseconds;

    struct Step {
        std::int32_t id;
        milliseconds sent;
        milliseconds arrives;
    };

    for(auto const step :
        {
          Step{ 1,  milliseconds{0}, milliseconds{10}},
          Step{ 2, milliseconds{20}, milliseconds{46}},
          Step{ 3, milliseconds{40}, milliseconds{50}},
          Step{-4, milliseconds{60}, milliseconds{70}}
    })
    {
        board.tick(step.arrives
                   - std::chrono::duration_cast<milliseconds>(FuzzClock::now().time_since_epoch()));
        board.deliverUdp(Board::datagramSentAt(step.id, step.sent), clientPort, iperf::defaultPort);
        server.service(NetFuzz::tick());
    }

    check(server.totals().jitter == microseconds{1816}, "the smoothed jitter is 1816 us");
    check(server.lastReport().jitterSec == 0 && server.lastReport().jitterUsec == 1816,
          "and the report carries it as 0 s 1816 us");
}

// The highest sequence number a datagram can carry, 0x7fffffff: a signed overflow while the server worked out the
// one after it (UBSan in this build, fuzz_iperf found it; regressions/fuzz_iperf/). iperf2's id is a signed 32-bit
// word whose negative values end the run, so nothing follows 0x7fffffff but the last datagram, and a repeat of an
// id at or below it arrived late.
void udpHighestSequenceNumber() {
    std::printf("udp: the highest sequence number\n");
    Board                              board{};
    iperf::UdpServer<UdpPort<HostEth>> server{
      UdpPort<HostEth>{board.eth, iperf::defaultPort}
    };
    server.service(NetFuzz::tick());   // binds
    constexpr std::uint16_t clientPort = 40000;
    for(auto const id : {0x7fff'fffd, 0x7fff'fffe, 0x7fff'ffff, 0x7fff'ffff}) {
        board.deliverUdp(board.datagram(id), clientPort, iperf::defaultPort);
        server.service(NetFuzz::tick());
    }
    board.deliverUdp(board.datagram(-5), clientPort, iperf::defaultPort);
    server.service(NetFuzz::tick());
    auto const& r = server.lastReport();
    check(server.totals().reports == 1, "the run ends in a report");
    check(server.totals().datagrams == 5, "five datagrams arrived");
    check(r.datagrams == 0x7fff'ffff, "the report's count is the highest sequence number");
    // 1..0x7ffffffc never came: a gap of 0x7ffffffc. The repeated 0x7fffffff and the last datagram's 5 arrived
    // at or below the highest seen: two out of order, taken from the loss.
    check(r.outOfOrder == 2 && r.lost == 0x7fff'fffc - 2,
          "the gap is loss, less the two late arrivals");

    for(auto const id : {1, 2}) {
        board.deliverUdp(board.datagram(id), clientPort, iperf::defaultPort);
        server.service(NetFuzz::tick());
    }
    board.deliverUdp(board.datagram(-3), clientPort, iperf::defaultPort);
    server.service(NetFuzz::tick());
    check(server.lastReport().lost == 0 && server.lastReport().outOfOrder == 0,
          "and the next run starts from zero again");

    // The lowest id there is, 0x80000000: its magnitude, 2^31, does not fit the 32 signed bits it came in.
    board.deliverUdp(board.datagram(1), clientPort, iperf::defaultPort);
    server.service(NetFuzz::tick());
    board.deliverUdp(board.datagram(std::numeric_limits<std::int32_t>::min()),
                     clientPort,
                     iperf::defaultPort);
    server.service(NetFuzz::tick());
    check(server.totals().reports == 3 && server.lastReport().datagrams == 0x8000'0000U
            && server.lastReport().lost == 0x7fff'fffeU,
          "a last datagram numbered 2^31 ends its run: 2^31 - 2 missing between it and the first");
}

void reportFormat() {
    std::printf("report: wire format\n");
    iperf::ServerReport const r{.bytes      = 0x1'0000'0005ULL,
                                .stopSec    = 10,
                                .stopUsec   = 500,
                                .lost       = 3,
                                .outOfOrder = 2,
                                .datagrams  = 1000,
                                .jitterSec  = 0,
                                .jitterUsec = 250};
    std::array<std::byte, 56> out{};
    std::array<std::byte, 16> hdr{};
    hdr[3]  = std::byte{0xFE};
    hdr[15] = std::byte{0x7C};
    r.write(out, hdr);
    auto const word = [&](std::size_t n) {
        return loadBigEndian<std::uint32_t>(std::span<std::byte const>{out}, 16 + 4 * n);
    };
    check(out[3] == std::byte{0xFE} && out[15] == std::byte{0x7C},
          "all sixteen header bytes echoed");
    check(word(0) == 0x8000'0000U, "flags = HEADER_VERSION1 (0x80000000)");
    check(word(1) == 1 && word(2) == 5, "64-bit byte count split");
    check(word(3) == 10 && word(4) == 500 && word(5) == 3 && word(6) == 2 && word(7) == 1000
            && word(9) == 250,
          "every field in order");
}

}   // namespace

int main() {
    udpRun();
    udpJitter();
    udpHighestSequenceNumber();
    udpAccounting();
    udpRepeatedLastDatagram();
    reportFormat();
    std::printf("%d checks, %d failed\n", checks, failures);
    return failures == 0 ? 0 : 1;
}

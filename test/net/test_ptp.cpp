// Tests for the PTP slave: the four-timestamp arithmetic, the two-step Sync /
// Follow_Up pairing, and the checks that stop a second clock on the link from
// dragging us around.
//
// The offsets here are exact because the timestamps are constructed rather
// than measured. On real hardware they are not - see the accuracy discussion
// in Ptp.hpp - but the arithmetic and the message handling are the same.

#include "HostEnvironment.hpp"
#include "kvasir/Net/Ptp.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <optional>
#include <span>
#include <vector>

using namespace Kvasir::Net;
using NetFuzz::FuzzClock;
using NetFuzz::FuzzTraits;
using namespace std::chrono_literals;

namespace {

int failures = 0;

void check(bool        ok,
           char const* what) {
    std::printf("  %-62s %s\n", what, ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

std::array<std::byte, 8> const masterId{std::byte{0xaa},
                                        std::byte{0xbb},
                                        std::byte{0xcc},
                                        std::byte{0xff},
                                        std::byte{0xfe},
                                        std::byte{0x11},
                                        std::byte{0x22},
                                        std::byte{0x33}};
std::array<std::byte, 8> const otherId{std::byte{0x99},
                                       std::byte{0x88},
                                       std::byte{0x77},
                                       std::byte{0xff},
                                       std::byte{0xfe},
                                       std::byte{0x66},
                                       std::byte{0x55},
                                       std::byte{0x44}};

// Build a PTP message with an optional trailing timestamp.
std::vector<std::byte> ptpMsg(std::uint8_t             type,
                              std::uint16_t            sequence,
                              std::chrono::nanoseconds timestamp,
                              std::array<std::byte,
                                         8> const&     identity,
                              bool                     twoStep = false,
                              std::size_t              extra   = 0) {
    std::vector<std::byte> m(ptp::headerSize + ptp::timestampSize + extra, std::byte{0});
    m[ptp::typeOffset]    = static_cast<std::byte>(type);
    m[ptp::versionOffset] = std::byte{2};
    storeBigEndian<std::uint16_t>(m, ptp::lengthOffset, static_cast<std::uint16_t>(m.size()));
    m[ptp::domainOffset] = std::byte{0};
    storeBigEndian<std::uint16_t>(m, ptp::flagsOffset, twoStep ? ptp::flagTwoStep : 0);
    std::ranges::copy(identity, m.begin() + ptp::clockIdentityOffset);
    storeBigEndian<std::uint16_t>(m, ptp::sequenceOffset, sequence);
    PtpTimestamp{timestamp}.toWire(std::span<std::byte>{m}.subspan(ptp::headerSize).first<10>());
    return m;
}

// An Announce (IEEE 1588 clause 13.5) from `identity` with the given
// grandmaster priority1 / clockClass. A master is adopted from its Announce,
// never from a Sync - so every scenario starts with one, as every real
// master does.
std::vector<std::byte> announceMsg(std::array<std::byte,
                                              8> const& identity,
                                   std::uint8_t         priority1  = 128,
                                   std::uint8_t         clockClass = 248,
                                   std::uint16_t        sequence   = 1) {
    auto m                           = ptpMsg(ptp::msgAnnounce, sequence, 0ns, identity, false, 20);
    m[ptp::announcePriority1Offset]  = static_cast<std::byte>(priority1);
    m[ptp::announceClockClassOffset] = static_cast<std::byte>(clockClass);
    m[ptp::announcePriority2Offset]  = std::byte{128};
    std::ranges::copy(identity,
                      m.begin() + static_cast<std::ptrdiff_t>(ptp::announcePriority2Offset + 1));
    return m;
}

// Put a correctionField (nanoseconds, scaled by 2^16 on the wire) on a message.
void withCorrection(std::vector<std::byte>&  m,
                    std::chrono::nanoseconds correction) {
    auto const scaled = static_cast<std::uint64_t>(correction.count() << 16);
    storeBigEndian<std::uint32_t>(m,
                                  ptp::correctionOffset,
                                  static_cast<std::uint32_t>(scaled >> 32));
    storeBigEndian<std::uint32_t>(m,
                                  ptp::correctionOffset + 4,
                                  static_cast<std::uint32_t>(scaled & 0xffffffffU));
}

// The identity the slave writes into its Delay_Req - EUI-64 from the stack's
// MAC, port 1 - and therefore the requestingPortIdentity a Delay_Resp must
// carry to be accepted as ours.
template<typename Stack>
std::array<std::byte,
           10>
slaveIdentity(Stack const& stack) {
    std::array<std::byte, 10> id{};
    auto const&               mac = stack.host.mac.octets;
    id[0]                         = mac[0];
    id[1]                         = mac[1];
    id[2]                         = mac[2];
    id[3]                         = std::byte{0xff};
    id[4]                         = std::byte{0xfe};
    id[5]                         = mac[3];
    id[6]                         = mac[4];
    id[7]                         = mac[5];
    storeBigEndian<std::uint16_t>(id, 8, 1);
    return id;
}

void stampRequesting(std::vector<std::byte>& m,
                     std::array<std::byte,
                                10> const&   id) {
    std::ranges::copy(id, m.begin() + static_cast<std::ptrdiff_t>(ptp::requestingIdentityOffset));
}

std::vector<std::byte> udpFrame(MacAddress                 dstMac,
                                Ipv4Address                srcIp,
                                Ipv4Address                dstIp,
                                std::uint16_t              sport,
                                std::uint16_t              dport,
                                std::span<std::byte const> payload) {
    std::vector<std::byte> f(14 + 20 + 8 + payload.size(), std::byte{0});
    (void)EthHeader::write(std::span<std::byte>{f},
                           dstMac,
                           MacAddress{"02:00:00:00:00:02"},
                           EtherType::ipv4);
    auto const ip = std::span{f}.subspan(14);
    ip[0]         = std::byte{0x45};
    storeBigEndian<std::uint16_t>(ip, 2, static_cast<std::uint16_t>(20 + 8 + payload.size()));
    ip[8] = std::byte{64};
    ip[9] = std::byte{17};
    std::ranges::copy(srcIp.octets, ip.subspan(12).begin());
    std::ranges::copy(dstIp.octets, ip.subspan(16).begin());
    storeBigEndian<std::uint16_t>(ip, 10, 0);
    storeBigEndian<std::uint16_t>(ip, 10, ipChecksum(std::span<std::byte const>{ip.first(20)}));
    auto const udp = ip.subspan(20);
    storeBigEndian<std::uint16_t>(udp, 0, sport);
    storeBigEndian<std::uint16_t>(udp, 2, dport);
    storeBigEndian<std::uint16_t>(udp, 4, static_cast<std::uint16_t>(8 + payload.size()));
    std::ranges::copy(payload, udp.subspan(8).begin());
    return f;
}

}   // namespace

int main() {
    std::printf("PTP slave tests\n");

    // ------------------------------------------------------------ timestamps
    {
        std::array<std::byte, 10> wire{};
        PtpTimestamp const        t{1234567890123456789ns};
        t.toWire(std::span<std::byte>{wire}.first<10>());
        auto const back = PtpTimestamp::fromWire(std::span<std::byte const>{wire}.first<10>());
        check(back.has_value() && back->sinceEpoch == t.sinceEpoch,
              "a timestamp survives the wire round trip");

        std::array<std::byte, 10> zero{};
        auto const z = PtpTimestamp::fromWire(std::span<std::byte const>{zero}.first<10>());
        check(z.has_value() && z->sinceEpoch == 0ns, "an all-zero timestamp reads as zero");

        // 48 bits of seconds is ~8.9 million years; signed nanoseconds run out
        // after 292. Multiplying the difference out is signed overflow, which
        // is undefined behaviour rather than a big number - so it must be
        // refused instead. (The sanitizer found this one.)
        std::array<std::byte, 10> huge{};
        for(std::size_t i = 0; i < 6; ++i) { huge[i] = std::byte{0xff}; }
        check(!PtpTimestamp::fromWire(std::span<std::byte const>{huge}.first<10>()).has_value(),
              "a seconds field too large for nanosecond arithmetic is refused");

        std::array<std::byte, 10> badNanos{};
        storeBigEndian<std::uint32_t>(badNanos, 6, 2'000'000'000U);
        check(!PtpTimestamp::fromWire(std::span<std::byte const>{badNanos}.first<10>()).has_value(),
              "a nanoseconds field of more than a second is refused");
    }

    // ------------------------------------------------- a full exchange
    {
        FuzzClock::reset();
        NetFuzz::NullLink link{};
        using Stack = NetFuzz::NullLink::Stack;
        auto& stack = link.stack;

        PtpSlave<Stack, FuzzClock, FuzzTraits> ptp{stack};
        check(ptp.start(), "the slave opens both PTP ports");
        check(!ptp.last().has_value(), "there is no measurement before any message");

        Ipv4Address const masterIp{"192.0.2.70"};
        Ipv4Address const group{"224.0.1.129"};

        auto const deliver = [&](std::vector<std::byte> const& m, std::uint16_t dport) {
            auto f = udpFrame(stack.host.mac,
                              masterIp,
                              group,
                              dport,
                              dport,
                              std::span<std::byte const>{m});
            link.receive(std::span<std::byte>{f});
        };

        // The master's clock reads 1_000_000_000 ns when it sends Sync; ours
        // reads whatever FuzzClock says. Drive the clock so the numbers are
        // known: offset 500 ms, path delay 10 ms.
        FuzzClock::advance(std::chrono::milliseconds{1510});
        auto const t2 = std::chrono::duration_cast<std::chrono::nanoseconds>(
          FuzzClock::now().time_since_epoch());
        // t1 = t2 - offset - delay
        constexpr std::chrono::nanoseconds offset = 500ms;
        constexpr std::chrono::nanoseconds delay  = 10ms;
        auto const                         t1     = t2 - offset - delay;

        // Two-step: the Sync carries a placeholder, the Follow_Up the truth.
        deliver(announceMsg(masterId), ptp::generalPort);
        ptp.service(NetFuzz::tick());   // the Announce is read before the Sync arrives
        deliver(ptpMsg(ptp::msgSync, 7, 0ns, masterId, /*twoStep=*/true), ptp::eventPort);
        ptp.service(NetFuzz::tick());
        check(!ptp.last().has_value(), "a two-step Sync alone does not produce a measurement");

        deliver(ptpMsg(ptp::msgFollowUp, 7, t1, masterId), ptp::generalPort);
        ptp.service(NetFuzz::tick());
        check(!ptp.last().has_value(), "and neither does the Follow_Up until the path is measured");

        // Servicing sends a Delay_Req; the master answers with the time it
        // arrived there: t4 = t3 + delay - offset.
        auto const t3 = std::chrono::duration_cast<std::chrono::nanoseconds>(
          FuzzClock::now().time_since_epoch());
        auto const t4 = t3 + delay - offset;

        // A Delay_Resp answering some OTHER slave's request - same sequence
        // number, different requestingPortIdentity. On a multicast domain
        // every slave hears every reply and sequence numbers collide, so this
        // must not complete our measurement.
        auto otherResp = ptpMsg(ptp::msgDelayResp, 1, t4 + 400ms, masterId, false, 10);
        stampRequesting(otherResp, slaveIdentity(stack));
        otherResp[ptp::requestingIdentityOffset] ^= std::byte{0x01};
        deliver(otherResp, ptp::generalPort);
        ptp.service(NetFuzz::tick());
        check(!ptp.last().has_value(),
              "a Delay_Resp naming another slave does not complete our measurement");

        auto resp = ptpMsg(ptp::msgDelayResp, 1, t4, masterId, false, 10);
        stampRequesting(resp, slaveIdentity(stack));
        deliver(resp, ptp::generalPort);
        ptp.service(NetFuzz::tick());

        auto const sample = ptp.last();
        check(sample.has_value(), "the exchange produces a measurement");
        if(sample) {
            // A millisecond of slack: the Delay_Req went out during a service
            // call, so t3 is within a tick of what we assumed.
            // Positive because the construction above puts *our* clock ahead
            // of the master's by `offset` - which is what offsetFromMaster
            // means. A master that is ahead produces a negative value.
            check(sample->offsetFromMaster > offset - 2ms
                    && sample->offsetFromMaster < offset + 2ms,
                  "offsetFromMaster recovers how far ahead our clock is");
            check(sample->pathDelay > delay - 2ms && sample->pathDelay < delay + 2ms,
                  "the path delay is recovered");
        }
        check(ptp.synchronized(FuzzClock::now()), "the slave reports itself synchronised");

        // And it stops believing an old measurement.
        FuzzClock::advance(FuzzTraits::ptpTimeout + std::chrono::milliseconds{1000});
        check(!ptp.synchronized(FuzzClock::now()),
              "a stale measurement stops counting as synchronised");
    }

    // --------------------------------------------- a second clock on the link
    {
        FuzzClock::reset();
        NetFuzz::NullLink link{};
        using Stack = NetFuzz::NullLink::Stack;
        auto& stack = link.stack;

        PtpSlave<Stack, FuzzClock, FuzzTraits> ptp{stack};
        (void)ptp.start();

        Ipv4Address const masterIp{"192.0.2.70"};
        Ipv4Address const group{"224.0.1.129"};
        auto const        deliver = [&](std::vector<std::byte> const& m, std::uint16_t dport) {
            auto f = udpFrame(stack.host.mac,
                              masterIp,
                              group,
                              dport,
                              dport,
                              std::span<std::byte const>{m});
            link.receive(std::span<std::byte>{f});
        };

        FuzzClock::advance(std::chrono::milliseconds{100});
        // Adopt the first master we hear.
        deliver(announceMsg(masterId), ptp::generalPort);
        ptp.service(NetFuzz::tick());   // the Announce is read before the Sync arrives
        deliver(ptpMsg(ptp::msgSync, 1, 1000ns, masterId, true), ptp::eventPort);
        ptp.service(NetFuzz::tick());

        // A different clock now claims the same domain. Its Follow_Up must not
        // complete our pending Sync, or anyone on the link can set our time.
        deliver(ptpMsg(ptp::msgFollowUp, 1, 999'999'999ns, otherId), ptp::generalPort);
        ptp.service(NetFuzz::tick());
        check(!ptp.last().has_value(),
              "a Follow_Up from a different clock does not complete our Sync");

        // A Follow_Up for a Sync we never saw is equally meaningless.
        deliver(ptpMsg(ptp::msgFollowUp, 42, 12345ns, masterId), ptp::generalPort);
        ptp.service(NetFuzz::tick());
        check(!ptp.last().has_value(), "a Follow_Up whose sequence does not match is ignored");
    }

    // ------------------------------------------------- impossible timestamps
    // A Delay_Resp that implies a negative path delay means the messages do
    // not belong together. Publishing the offset anyway would corrupt whatever
    // the application does with it.
    {
        FuzzClock::reset();
        NetFuzz::NullLink link{};
        using Stack = NetFuzz::NullLink::Stack;
        auto& stack = link.stack;

        PtpSlave<Stack, FuzzClock, FuzzTraits> ptp{stack};
        (void)ptp.start();
        Ipv4Address const masterIp{"192.0.2.70"};
        Ipv4Address const group{"224.0.1.129"};
        auto const        deliver = [&](std::vector<std::byte> const& m, std::uint16_t dport) {
            auto f = udpFrame(stack.host.mac,
                              masterIp,
                              group,
                              dport,
                              dport,
                              std::span<std::byte const>{m});
            link.receive(std::span<std::byte>{f});
        };

        FuzzClock::advance(std::chrono::milliseconds{2000});
        auto const now = std::chrono::duration_cast<std::chrono::nanoseconds>(
          FuzzClock::now().time_since_epoch());
        // One-step Sync claiming to have been sent far in the future.
        deliver(announceMsg(masterId), ptp::generalPort);
        ptp.service(NetFuzz::tick());   // the Announce is read before the Sync arrives
        deliver(ptpMsg(ptp::msgSync, 3, now + 5s, masterId), ptp::eventPort);
        ptp.service(NetFuzz::tick());
        // And a Delay_Resp claiming it arrived long ago.
        auto resp = ptpMsg(ptp::msgDelayResp, 1, now - 5s, masterId, false, 10);
        stampRequesting(resp, slaveIdentity(stack));
        deliver(resp, ptp::generalPort);
        ptp.service(NetFuzz::tick());
        check(!ptp.last().has_value(),
              "a set of timestamps implying a negative path delay is rejected");
    }

    // ------------------------------------- timestamps that must stay paired
    // t1 and t2 describe the same Sync or they describe nothing. Two ways to
    // split the pair: a two-step Sync overwrites t2 before its Follow_Up
    // brings the matching t1, and a one-step Sync with a corrupt timestamp
    // used to overwrite t2 and then bail out of the t1 parse.
    {
        FuzzClock::reset();
        NetFuzz::NullLink link{};
        using Stack = NetFuzz::NullLink::Stack;
        auto& stack = link.stack;

        PtpSlave<Stack, FuzzClock, FuzzTraits> ptp{stack};
        (void)ptp.start();

        Ipv4Address const masterIp{"192.0.2.70"};
        Ipv4Address const group{"224.0.1.129"};
        auto const        deliver = [&](std::vector<std::byte> const& m, std::uint16_t dport) {
            auto f = udpFrame(stack.host.mac,
                              masterIp,
                              group,
                              dport,
                              dport,
                              std::span<std::byte const>{m});
            link.receive(std::span<std::byte>{f});
        };
        constexpr std::chrono::nanoseconds offset = 500ms;
        constexpr std::chrono::nanoseconds delay  = 10ms;
        auto const                         local  = [] {
            return std::chrono::duration_cast<std::chrono::nanoseconds>(
              FuzzClock::now().time_since_epoch());
        };

        // A good one-step Sync, and the Delay_Req the next service() sends.
        FuzzClock::advance(std::chrono::milliseconds{1000});
        deliver(announceMsg(masterId), ptp::generalPort);
        ptp.service(NetFuzz::tick());   // the Announce is read before the Sync arrives
        deliver(ptpMsg(ptp::msgSync, 5, local() - offset - delay, masterId), ptp::eventPort);
        ptp.service(NetFuzz::tick());
        auto const t3 = local();

        // Five seconds pass; a two-step Sync lands, its Follow_Up does not
        // (yet). t2 now belongs to a Sync whose t1 has not arrived.
        FuzzClock::advance(std::chrono::milliseconds{5000});
        deliver(ptpMsg(ptp::msgSync, 20, 0ns, masterId, /*twoStep=*/true), ptp::eventPort);
        ptp.service(NetFuzz::tick());

        // The master's (correct) answer to our request arrives in that gap.
        // Pairing the old t1 with the new t2 would pass the negative-path-
        // delay guard - the mismatch inflates the path delay - and publish an
        // offset that is wrong by seconds.
        auto resp = ptpMsg(ptp::msgDelayResp, 1, t3 + delay - offset, masterId, false, 10);
        stampRequesting(resp, slaveIdentity(stack));
        deliver(resp, ptp::generalPort);
        ptp.service(NetFuzz::tick());
        check(!ptp.last().has_value(),
              "a Delay_Resp between a two-step Sync and its Follow_Up is not paired");

        // A one-step Sync whose nanoseconds field is not a valid fraction of
        // a second must leave the held pair alone entirely.
        auto badSync = ptpMsg(ptp::msgSync, 21, 0ns, masterId);
        storeBigEndian<std::uint32_t>(badSync, ptp::headerSize + 6, 2'000'000'000U);
        deliver(badSync, ptp::eventPort);
        ptp.service(NetFuzz::tick());

        // Complete the two-step pair properly, then measure: the sample must
        // reflect Sync 20's coherent pair, not anything the corrupt Sync 21
        // half-wrote.
        deliver(ptpMsg(ptp::msgFollowUp, 20, local() - offset - delay, masterId), ptp::generalPort);
        FuzzClock::advance(FuzzTraits::ptpDelayReqInterval);
        ptp.service(NetFuzz::tick());
        auto const t3b   = local();
        auto       resp2 = ptpMsg(ptp::msgDelayResp, 2, t3b + delay - offset, masterId, false, 10);
        stampRequesting(resp2, slaveIdentity(stack));
        deliver(resp2, ptp::generalPort);
        ptp.service(NetFuzz::tick());

        auto const sample = ptp.last();
        check(sample.has_value() && sample->sequence == 20,
              "the completed two-step pair measures, under its own sequence");
        if(sample) {
            check(sample->offsetFromMaster > offset - 2ms
                    && sample->offsetFromMaster < offset + 2ms,
                  "and a corrupt Sync in between did not skew the offset");
        }
    }

    // ---------------------------------------------- a master that goes silent
    // The stand-in for best-master-clock adopts the first master and holds it.
    // Holding it FOR EVER means a replaced grandmaster - new hardware, new
    // clock identity - deafens the slave until reboot, so silence past
    // ptpTimeout must clear the slot for the successor.
    {
        FuzzClock::reset();
        NetFuzz::NullLink link{};
        using Stack = NetFuzz::NullLink::Stack;
        auto& stack = link.stack;

        PtpSlave<Stack, FuzzClock, FuzzTraits> ptp{stack};
        (void)ptp.start();

        Ipv4Address const masterIp{"192.0.2.70"};
        Ipv4Address const group{"224.0.1.129"};
        auto const        deliver = [&](std::vector<std::byte> const& m, std::uint16_t dport) {
            auto f = udpFrame(stack.host.mac,
                              masterIp,
                              group,
                              dport,
                              dport,
                              std::span<std::byte const>{m});
            link.receive(std::span<std::byte>{f});
        };
        constexpr std::chrono::nanoseconds offset = 500ms;
        constexpr std::chrono::nanoseconds delay  = 10ms;
        auto const                         local  = [] {
            return std::chrono::duration_cast<std::chrono::nanoseconds>(
              FuzzClock::now().time_since_epoch());
        };

        // The first master is adopted...
        FuzzClock::advance(std::chrono::milliseconds{1000});
        deliver(announceMsg(masterId), ptp::generalPort);
        ptp.service(NetFuzz::tick());   // the Announce is read before the Sync arrives
        deliver(ptpMsg(ptp::msgSync, 1, local(), masterId), ptp::eventPort);
        ptp.service(NetFuzz::tick());

        // ...then falls silent for longer than the slave believes anyone.
        FuzzClock::advance(FuzzTraits::ptpTimeout + std::chrono::milliseconds{1000});
        ptp.service(NetFuzz::tick());

        // Its successor speaks with a different clock identity. A full
        // exchange with it must produce a measurement.
        deliver(announceMsg(otherId), ptp::generalPort);
        ptp.service(NetFuzz::tick());
        deliver(ptpMsg(ptp::msgSync, 3, local() - offset - delay, otherId), ptp::eventPort);
        ptp.service(NetFuzz::tick());
        auto const t3   = local();
        auto       resp = ptpMsg(ptp::msgDelayResp, 2, t3 + delay - offset, otherId, false, 10);
        stampRequesting(resp, slaveIdentity(stack));
        deliver(resp, ptp::generalPort);
        ptp.service(NetFuzz::tick());

        auto const sample = ptp.last();
        check(sample.has_value() && sample->sequence == 3,
              "a replacement master is adopted after the old one times out");
    }

    // --------------------------------------------- a start() that half-failed
    // With one socket slot free, start() opens the event port and fails on the
    // general port. The retry must keep what it has and open only what is
    // missing - reassigning a held handle binds the duplicate first (refused)
    // and then releases the working socket, and with exactly one slot short
    // the two ports alternate failing for ever.
    {
        FuzzClock::reset();
        NetFuzz::NullLink link{};
        using Stack = NetFuzz::NullLink::Stack;
        auto& stack = link.stack;

        std::vector<UdpSocket<Stack>> hogs;
        std::uint16_t                 port = 40000;
        while(true) {
            auto h = stack.openUdp(port++, PortClass::service);
            if(!h) { break; }
            hogs.push_back(std::move(h));
        }
        check(!hogs.empty(), "the socket pools can be exhausted");
        hogs.pop_back();   // exactly one slot free

        PtpSlave<Stack, FuzzClock, FuzzTraits> ptp{stack};
        check(!ptp.start(), "start fails with one socket slot free");

        hogs.clear();
        check(ptp.start(),
              "and succeeds on the next attempt once slots exist, keeping the port it held");
        check(ptp.started(), "the slave is started after the recovery");
    }

    // ------------------------------------------- correctionField is applied
    // IEEE 1588-2008 clause 11.3. A transparent clock in the path adds its
    // residence time to correctionField; the slave subtracts it. The field
    // was never read, so the residence time landed in both the offset and
    // the path delay.
    {
        FuzzClock::reset();
        NetFuzz::NullLink link{};
        using Stack                                  = NetFuzz::NullLink::Stack;
        auto&                                  stack = link.stack;
        PtpSlave<Stack, FuzzClock, FuzzTraits> ptp{stack};
        (void)ptp.start();
        Ipv4Address const masterIp{"192.0.2.70"};
        Ipv4Address const group{"224.0.1.129"};
        auto const        deliver = [&](std::vector<std::byte> const& m, std::uint16_t dport) {
            auto f = udpFrame(stack.host.mac,
                              masterIp,
                              group,
                              dport,
                              dport,
                              std::span<std::byte const>{m});
            link.receive(std::span<std::byte>{f});
        };
        auto const local = [] {
            return std::chrono::duration_cast<std::chrono::nanoseconds>(
              FuzzClock::now().time_since_epoch());
        };
        constexpr std::chrono::nanoseconds offset    = 500ms;
        constexpr std::chrono::nanoseconds delay     = 10ms;
        constexpr std::chrono::nanoseconds residence = 100ms;   // spent in a switch

        FuzzClock::advance(std::chrono::milliseconds{1000});
        deliver(announceMsg(masterId), ptp::generalPort);
        ptp.service(NetFuzz::tick());
        // The Sync left the master at t1, sat in a transparent clock for
        // residence_ns (which the clock records in correctionField), and
        // arrived after the one-way delay on top of that.
        auto sync = ptpMsg(ptp::msgSync, 9, local() - offset - delay - residence, masterId);
        withCorrection(sync, residence);
        deliver(sync, ptp::eventPort);
        ptp.service(NetFuzz::tick());
        auto const t3   = local();
        auto       resp = ptpMsg(ptp::msgDelayResp, 1, t3 + delay - offset, masterId, false, 10);
        stampRequesting(resp, slaveIdentity(stack));
        deliver(resp, ptp::generalPort);
        ptp.service(NetFuzz::tick());

        auto const sample = ptp.last();
        check(sample.has_value(), "the exchange with a correction produces a measurement");
        if(sample) {
            check(sample->offsetFromMaster > offset - 1ms
                    && sample->offsetFromMaster < offset + 1ms,
                  "the offset is the true offset, not offset + half the residence time");
            check(sample->pathDelay > delay - 1ms && sample->pathDelay < delay + 1ms,
                  "and the path delay excludes the residence time");
        }
    }

    // --------------------------------------- the master is chosen by Announce
    // IEEE 1588 clause 9.3: a slave follows the best clock it hears ANNOUNCED.
    // Adopting whoever sent the first Sync let any host own this slave's
    // clock by speaking first.
    {
        FuzzClock::reset();
        NetFuzz::NullLink link{};
        using Stack                                  = NetFuzz::NullLink::Stack;
        auto&                                  stack = link.stack;
        PtpSlave<Stack, FuzzClock, FuzzTraits> ptp{stack};
        (void)ptp.start();
        Ipv4Address const masterIp{"192.0.2.70"};
        Ipv4Address const group{"224.0.1.129"};
        auto const        deliver = [&](std::vector<std::byte> const& m, std::uint16_t dport) {
            auto f = udpFrame(stack.host.mac,
                              masterIp,
                              group,
                              dport,
                              dport,
                              std::span<std::byte const>{m});
            link.receive(std::span<std::byte>{f});
        };
        auto const local = [] {
            return std::chrono::duration_cast<std::chrono::nanoseconds>(
              FuzzClock::now().time_since_epoch());
        };
        FuzzClock::advance(std::chrono::milliseconds{1000});

        // A Sync from a clock nobody has announced is ignored.
        deliver(ptpMsg(ptp::msgSync, 1, local(), otherId), ptp::eventPort);
        ptp.service(NetFuzz::tick());
        check(!ptp.synchronized(FuzzClock::now()) && !ptp.last().has_value(),
              "a Sync from an unannounced clock is not followed");

        // Two announcers: priority1 100 beats priority1 128, whoever spoke first.
        deliver(announceMsg(otherId, /*priority1=*/128), ptp::generalPort);
        ptp.service(NetFuzz::tick());
        deliver(announceMsg(masterId, /*priority1=*/100), ptp::generalPort);
        ptp.service(NetFuzz::tick());
        // Only the better clock's Sync is followed.
        deliver(ptpMsg(ptp::msgSync, 2, local(), otherId), ptp::eventPort);
        ptp.service(NetFuzz::tick());
        auto const t3 = local();
        deliver(ptpMsg(ptp::msgSync, 3, local(), masterId), ptp::eventPort);
        ptp.service(NetFuzz::tick());
        auto resp = ptpMsg(ptp::msgDelayResp, 1, t3 + 1ms, masterId, false, 10);
        stampRequesting(resp, slaveIdentity(stack));
        deliver(resp, ptp::generalPort);
        ptp.service(NetFuzz::tick());
        auto const sample = ptp.last();
        check(sample.has_value() && sample->sequence == 3,
              "the better-announced clock is the one followed");

        // And the domain is settable.
        PtpSlave<Stack, FuzzClock, FuzzTraits> otherDomain{stack};
        otherDomain.setDomain(7);
        check(otherDomain.domain() == 7, "the PTP domain can be chosen");
    }

    // ------------------------------------------- sequenceId across 65535 -> 0
    // Both sequence counters are 16 bits on the wire and wrap after 65535 messages: the master's Sync numbers
    // within minutes of a restart at a high rate, our Delay_Req numbers after 65536 requests (three days at
    // ptpDelayReqInterval 4 s). Across the wrap a Sync is still followed, its Follow_Up still paired, and a
    // Delay_Resp still matched to our request by equality alone - and a stale reply to the request before the
    // wrap is still told from the current one, so a request never reuses its predecessor's number.
    {
        FuzzClock::reset();
        NetFuzz::NullLink link{};
        using Stack = NetFuzz::NullLink::Stack;
        auto& stack = link.stack;

        PtpSlave<Stack, FuzzClock, FuzzTraits> ptp{stack};
        (void)ptp.start();

        Ipv4Address const masterIp{"192.0.2.70"};
        Ipv4Address const group{"224.0.1.129"};
        auto const        deliver = [&](std::vector<std::byte> const& m, std::uint16_t dport) {
            auto f = udpFrame(stack.host.mac,
                              masterIp,
                              group,
                              dport,
                              dport,
                              std::span<std::byte const>{m});
            link.receive(std::span<std::byte>{f});
        };
        constexpr std::chrono::nanoseconds offset = 500ms;
        constexpr std::chrono::nanoseconds delay  = 10ms;
        auto const                         local  = [] {
            return std::chrono::duration_cast<std::chrono::nanoseconds>(
              FuzzClock::now().time_since_epoch());
        };
        // The sequenceId of the Delay_Req just sent, or nothing when the last frame was something else.
        constexpr std::size_t ptpAt      = 14 + 20 + 8;   // Ethernet, IPv4 without options, UDP
        auto const            requestSeq = [&]() -> std::optional<std::uint16_t> {
            auto const& f = link.lastFrame;
            if(f.size() < ptpAt + ptp::delayReqSize
               || loadBigEndian<std::uint16_t>(f, 14 + 20 + 2) != ptp::eventPort
               || (std::to_integer<std::uint8_t>(f[ptpAt + ptp::typeOffset]) & 0x0f)
                    != ptp::msgDelayReq)
            {
                return std::nullopt;
            }
            return loadBigEndian<std::uint16_t>(f, ptpAt + ptp::sequenceOffset);
        };
        auto const reply = [&](std::uint16_t seq, std::chrono::nanoseconds t3) {
            auto resp = ptpMsg(ptp::msgDelayResp, seq, t3 + delay - offset, masterId, false, 10);
            stampRequesting(resp, slaveIdentity(stack));
            deliver(resp, ptp::generalPort);
            ptp.service(NetFuzz::tick());
        };

        FuzzClock::advance(std::chrono::milliseconds{1000});
        deliver(announceMsg(masterId), ptp::generalPort);
        ptp.service(NetFuzz::tick());

        // One one-step Sync and one Delay_Req per round, 65537 rounds: the Syncs from 65530 wrap in round 6,
        // the requests from 1 in round 65535.
        constexpr std::uint16_t      firstSync    = 65530;
        bool                         consecutive  = true;
        bool                         staleRefused = false;
        bool                         wrapMatched  = false;
        std::optional<std::uint16_t> previous{};
        for(std::uint32_t round = 0; round <= 65536U; ++round) {
            auto const syncSeq = static_cast<std::uint16_t>(firstSync + round);
            deliver(ptpMsg(ptp::msgSync, syncSeq, local() - offset - delay, masterId),
                    ptp::eventPort);
            ptp.service(NetFuzz::tick());
            auto const t3  = local();
            auto const seq = requestSeq();
            if(!seq || (previous && *seq != static_cast<std::uint16_t>(*previous + 1U))) {
                consecutive = false;
            }
            if(seq && *seq == 0 && previous) {
                // The request after 65535: a late reply to 65535 is not ours any more, the reply to 0 is.
                reply(*previous, t3);
                staleRefused = !ptp.last().has_value();
                reply(*seq, t3);
                auto const sample = ptp.last();
                wrapMatched       = sample.has_value() && sample->sequence == syncSeq
                                 && sample->offsetFromMaster > offset - 2ms
                                 && sample->offsetFromMaster < offset + 2ms;
            }
            previous = seq;
            FuzzClock::advance(FuzzTraits::ptpDelayReqInterval);
        }
        check(consecutive, "every Delay_Req carries the last one's sequenceId + 1, 65535 -> 0");
        check(staleRefused, "across the wrap a reply to the previous request is not ours");
        check(wrapMatched, "the reply to request 0 measures, with the Sync after the Sync wrap");

        // A two-step pair straddling the Sync wrap: Sync 65535 + Follow_Up 65535, then Sync 0 + Follow_Up 0.
        for(std::uint16_t const syncSeq : {std::uint16_t{65535}, std::uint16_t{0}}) {
            deliver(ptpMsg(ptp::msgSync, syncSeq, 0ns, masterId, /*twoStep=*/true), ptp::eventPort);
            ptp.service(NetFuzz::tick());
            deliver(ptpMsg(ptp::msgFollowUp, syncSeq, local() - offset - delay, masterId),
                    ptp::generalPort);
            FuzzClock::advance(FuzzTraits::ptpDelayReqInterval);
            ptp.service(NetFuzz::tick());
            auto const seq = requestSeq();
            if(seq) { reply(*seq, local()); }
        }
        auto const sample = ptp.last();
        check(sample.has_value() && sample->sequence == 0,
              "a two-step Sync 0 after Sync 65535 is paired with its Follow_Up 0");
    }

    std::printf(failures ? "\nFAILED: %d check(s)\n" : "\nall checks passed\n", failures);
    return failures == 0 ? 0 : 1;
}

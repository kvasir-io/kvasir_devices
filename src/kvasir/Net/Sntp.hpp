#pragma once
#include "kvasir/Net/Endian.hpp"
#include "kvasir/Net/EphemeralPort.hpp"
#include "kvasir/Net/Handles.hpp"
#include "kvasir/Net/Host.hpp"
#include "kvasir/Net/Hot.hpp"
#include "kvasir/Net/Isn.hpp"
#include "kvasir/Net/NetTraits.hpp"
#include "kvasir/Net/Tick.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <optional>
#include <span>

namespace Kvasir::Net {

// ---------------------------------------------------------------------------
// SNTP client (RFC 4330) - "what time is it?", for devices that need wall
// clock time rather than a monotonic tick.
//
// The stack deliberately does NOT set any clock. It reports an offset and lets
// the application decide, because that decision is application-specific and
// getting it wrong is worse than having no time at all: stepping a clock
// backwards while something is measuring an interval, or while a log is being
// timestamped, produces data that is silently wrong rather than obviously
// missing. A device that has been up for a while usually wants to *slew*
// (adjust the rate) rather than step.
//
// Timestamps are NTP format: seconds since 1900 in the high 32 bits, a binary
// fraction of a second in the low 32. The offset calculation is the standard
// four-timestamp one, which cancels out the network delay as long as it is
// roughly symmetric:
//
//     offset = ((T2 - T1) + (T3 - T4)) / 2
//     delay  =  (T4 - T1) - (T3 - T2)
//
// with T1 = when we sent, T2 = when the server received, T3 = when it replied,
// T4 = when we received the reply.
//
// Accuracy here is bounded by when the poll loop happens to look at the socket,
// so expect milliseconds, not microseconds. That is fine for logs, certificates
// and schedules, and not fine for anything that needs synchronised sampling -
// see Ptp.hpp for that.
//
// There is a start() but deliberately no stop(): the socket only exists around
// one query/reply exchange - service() opens it when a poll is due and returns
// it once nothing is outstanding - so an idle client holds nothing a stop()
// could release.
// ---------------------------------------------------------------------------

namespace sntp {

    inline constexpr std::size_t   packetSize = 48;
    inline constexpr std::uint16_t port       = 123;

    // From the NTP epoch (1900-01-01) to the Unix epoch (1970-01-01),
    // including the 17 leap days.
    inline constexpr std::chrono::seconds unixEpochOffset{2'208'988'800LL};

    // One era of the 32-bit seconds field: era 1 begins 7 February 2036, 06:28:16 UTC (RFC 5905 section 6, figure 4).
    inline constexpr std::chrono::seconds era{std::int64_t{1} << 32};

    inline constexpr std::size_t originateOffset = 24;
    inline constexpr std::size_t receiveOffset   = 32;
    inline constexpr std::size_t transmitOffset  = 40;

    inline constexpr std::uint8_t modeClient = 3;
    inline constexpr std::uint8_t modeServer = 4;

}   // namespace sntp

struct NtpDate;

// A 64-bit NTP timestamp, kept in its wire form so no precision is lost on the
// way through.
struct NtpTimestamp {
    std::uint32_t seconds{};    // since 1900
    std::uint32_t fraction{};   // 1/2^32 of a second

    [[nodiscard]] bool zero() const { return seconds == 0 && fraction == 0; }

    // Seconds and fraction are always adjacent on the wire, so the pairing is
    // stated here once instead of at each of the four field offsets.
    [[nodiscard]] static NtpTimestamp fromWire(std::span<std::byte const> message,
                                               std::size_t                offset) {
        return {loadBigEndian<std::uint32_t>(message, offset),
                loadBigEndian<std::uint32_t>(message, offset + 4)};
    }

    void toWire(std::span<std::byte> message,
                std::size_t          offset) const {
        storeBigEndian<std::uint32_t>(message, offset, seconds);
        storeBigEndian<std::uint32_t>(message, offset + 4, fraction);
    }

    // The date this stamp names. The wire carries no era (RFC 5905 section 6: "Eras cannot be produced by NTP
    // directly ... they can be derived from external means"), and a device whose clock counts from boot has no
    // such means. RFC 4330 section 3: "If bit 0 is set, the UTC time is in the range 1968-2036 ... If bit 0 is not
    // set, the time is in the range 2036-2104". Read alike for every reply: an era judged from the last sample
    // instead would reach past 2104, and would carry one wrong sample - a server that once said 1970 - into how
    // every later right one is read, until a reboot.
    [[nodiscard]] constexpr NtpDate dated() const;
};

// An NTP timestamp with its era: RFC 5905 section 6's date, s = era * 2^32 + timestamp, as seconds since
// 1900-01-01 00:00 UTC and the stamp's fraction. Our own stamps are in era 0 (the device's clock counts from
// boot); a server's are placed by NtpTimestamp::dated.
struct NtpDate {
    std::chrono::seconds sincePrimeEpoch{};
    std::uint32_t        fraction{};   // 1/2^32 of a second

    // One of our own stamps: the clock since boot, 136 years before it leaves era 0.
    [[nodiscard]] static constexpr NtpDate ours(NtpTimestamp stamp) {
        return {std::chrono::seconds{stamp.seconds}, stamp.fraction};
    }

    // Unix time to the whole millisecond: a system_clock time_point, whose
    // epoch is Unix time's. Returns nothing before 1970, which in practice
    // means "the server sent us a zero or nonsense time".
    [[nodiscard]] constexpr std::optional<std::chrono::sys_time<std::chrono::milliseconds>>
    unixTime() const {
        if(sincePrimeEpoch < sntp::unixEpochOffset) { return std::nullopt; }
        auto const ms
          = static_cast<std::int64_t>((static_cast<std::uint64_t>(fraction) * 1000U) >> 32);
        return std::chrono::sys_time<std::chrono::milliseconds>{
          sincePrimeEpoch - sntp::unixEpochOffset + std::chrono::milliseconds{ms}};
    }

    // Signed difference to the millisecond, exact for any two dates.
    //
    // Two wrong versions preceded this one. The first widened each stamp to
    // int64 and subtracted, which is exact - and was replaced because its
    // comment promised correctness across the 2036 rollover that it did not
    // have. The second subtracted in 32.32 fixed point with unsigned
    // wraparound and reinterpreted the result as signed: right across the
    // rollover, and wrong for any difference over 68 years - which is EVERY
    // difference on this device, whose clock counts from boot while the
    // server's counts from 1900. The offset came out at about -4e11 ms for a
    // true +4e12, nothing on the device read it, and the fields that are
    // copied off the wire were fine.
    //
    // So: exact, in seconds and fraction separately (no product overflows),
    // and across the rollover too because the server's stamps are dated
    // before they get here. Subtracting the bare fields of a reply received
    // before the wrap and sent after it gave a round trip of 136 years - not
    // the negative one a comment here promised - and that sample was taken
    // with its offset 68 years off.
    [[nodiscard]] static constexpr std::chrono::milliseconds difference(NtpDate left,
                                                                        NtpDate right) {
        return std::chrono::milliseconds{differenceCount(left, right)};
    }

private:
    // The arithmetic behind difference(), out of line and returning the bare
    // count of milliseconds: on 32-bit Arm a function returning a 64-bit
    // duration returns it through memory (AAPCS: a composite over 4 bytes),
    // where an int64 comes back in r0:r1 - and onReply calls it four times.
    // The wrapper above inlines, so every caller still sees a duration.
    [[nodiscard]] static constexpr std::int64_t differenceCount(NtpDate left,
                                                                NtpDate right) {
        auto const secs = (left.sincePrimeEpoch - right.sincePrimeEpoch).count();
        auto const frac
          = static_cast<std::int64_t>(left.fraction) - static_cast<std::int64_t>(right.fraction);
        // frac is in (-2^32, 2^32); scaled to milliseconds it floors, so a
        // negative remainder borrows from the seconds: -1.5 s is -2000 + 500
        // (the shift is arithmetic).
        auto const subsecond = (frac * 1000) >> 32;
        return secs * 1000 + subsecond;
    }
};

constexpr NtpDate NtpTimestamp::dated() const {
    bool const firstEra = (seconds & 0x8000'0000U) != 0;
    return {std::chrono::seconds{seconds} + (firstEra ? std::chrono::seconds{0} : sntp::era),
            fraction};
}

struct SntpSample {
    // RFC 4330's offset: what you ADD to the local clock to match the server.
    // Positive means we are slow. This is the opposite sign convention to
    // PTP's offsetFromMaster (see PtpSample) - both follow their own standard.
    std::chrono::milliseconds offset{};
    std::chrono::milliseconds roundTrip{};
    // The server's transmit timestamp as Unix time.
    std::chrono::sys_time<std::chrono::milliseconds> serverTime{};
    // Our own clock when the reply arrived, on the host timeline (the Clock's
    // time since its epoch - boot, on the device). Kept so the one relation
    // the three values above must satisfy can be checked from outside:
    // serverTime == local + offset - sntp::unixEpochOffset (since epochs),
    // give or take half a round trip. The offset was once arithmetically
    // wrong for every boot-relative clock and nothing reported it, so
    // nothing noticed.
    HostTime<std::chrono::milliseconds> local{};
    std::uint8_t                        stratum{};
};

template<typename Stack, ClockLike Clock, NetTraitsLike Traits = DefaultNetTraits>
struct SntpClient {
    using time_point = typename Clock::time_point;

    explicit SntpClient(Stack& stack) : stack_{stack} {}

    // As with the resolver, the port is a parameter: a test server that can be
    // bound without privileges cannot be on 123.
    //
    // Another server is asked with the next pass, and what the one before still owes is not waited for: its reply
    // is a stranger's now, and the wait for it and the retry behind that left the new server unasked for 20 s. At
    // once only sntpRetry after the last such change: two names taking turns would otherwise have each server
    // asked more often than every 15 s (RFC 4330 section 10, 1). The same server named again changes no time.
    void setServer(IpAddr        server,
                   std::uint16_t port = sntp::port) {
        denied_ = false;   // a new server has not refused us
        if(server_ == server && serverPort_ == port) { return; }
        auto const now = Clock::now();
        nextQuery_     = std::max(now, nextChangeAsks_);
        if(configured() && nextQuery_ == now) { nextChangeAsks_ = now + Traits::sntpRetry; }
        server_      = server;
        serverPort_  = port;
        outstanding_ = false;
        retry_       = Traits::sntpRetry;
    }

    // RFC 4330 section 8: the server sent a kiss-o'-death (DENY or RSTR) and
    // must not be asked again. The poll loop used to keep querying it for
    // ever; setServer() with a different server, or
    // the application, clears it.
    [[nodiscard]] bool denied() const { return denied_; }

    [[nodiscard]] IpAddr server() const { return server_; }

    [[nodiscard]] std::uint16_t serverPort() const { return serverPort_; }

    [[nodiscard]] [[NET_HOT]] bool configured() const {
        return !(server_.isV4() && server_.v4().isUnspecified());
    }

    // The most recent successful measurement, if any.
    [[nodiscard]] std::optional<SntpSample> last() const { return last_; }

    void start() {
        if(port_) { return; }
        // A random high port, not port 0: `udpBind(0)` binds port zero
        // literally, and a request sent from port zero is one most servers
        // will not answer. The randomness also makes a reply harder to forge.
        auto sock = openEphemeralUdp(stack_, 0x4e54 /* 'NT' */);
        if(sock) { port_ = std::move(sock); }
    }

    [[nodiscard]] bool started() const { return static_cast<bool>(port_); }

    // Ask now, regardless of the poll interval.
    bool query() {
        if(!port_ || !configured()) { return false; }
        auto const now = Clock::now();

        std::array<std::byte, sntp::packetSize> pkt{};
        // LI = 0 (no warning), VN = 4, Mode = 3 (client).
        pkt[0] = static_cast<std::byte>((0U << 6) | (4U << 3) | sntp::modeClient);

        // Our transmit timestamp comes back in the reply's Originate field,
        // which is what lets us match the reply to this request - and, since
        // we fill the low bits with entropy, what stops an off-path attacker
        // from forging one without seeing it.
        origin_ = localTimestamp(now);
        origin_.toWire(pkt, sntp::transmitOffset);

        sentAt_      = now;
        outstanding_ = true;
        nextQuery_   = now + Traits::sntpPoll;
        return ok(port_.sendTo(UdpEndpoint{server_, serverPort_}, std::span<std::byte const>{pkt}));
    }

    // Tick, not now: see Tick.hpp.
    void service(Tick<Clock> const& tick) {
        auto const now = tick.now;
        // Give up on a request nobody answered.
        //
        // This is what makes the sentence below true. `outstanding_` was only
        // ever cleared by a reply arriving, so a time server that was down -
        // or simply unreachable, which for a public NTP pool is the ordinary
        // case on a firewalled network - left the flag set for ever and the
        // release at the bottom of this function never ran. The device then
        // held one of a handful of UDP sockets, shared with the resolver, until
        // it was rebooted. It presents as some unrelated service failing to
        // bind, which is about as far from "NTP is unreachable" as a symptom
        // can get.
        if(outstanding_ && now >= sentAt_ + Traits::sntpTimeout) {
            outstanding_ = false;
            // Ask again from RFC 4330 section 10's 15 s floor, doubling on
            // every further miss until it meets the poll interval. The timeout
            // used to leave next_query_ where a *successful* exchange puts it,
            // so one lost reply from a public pool server - the ordinary case
            // - left a device with no clock for a whole sntpPoll (64 s
            // against a 12 s harness wait).
            nextQuery_ = now + std::min(retry_, Traits::sntpPoll);
            retry_     = std::min(retry_ * 2, Traits::sntpPoll);
        }

        // The socket is only needed around an exchange: one poll every minute
        // or so does not justify holding a port for the life of the device, and
        // a fresh random port per exchange is harder to forge a reply into.
        bool const due = configured() && !denied_ && (!firstQuerySent_ || now >= nextQuery_);
        if(due) { start(); }
        if(!port_) { return; }

        drain(now);
        if(due) {
            firstQuerySent_ = true;
            (void)query();
        }

        // Nothing outstanding: give the port back until the next poll.
        if(!outstanding_) { port_ = UdpSocket<Stack>{}; }
    }

private:
    Stack&           stack_;
    UdpSocket<Stack> port_{};
    IpAddr           server_{};   // v4 unspecified: no server yet
    std::uint16_t    serverPort_{sntp::port};

    NtpTimestamp              origin_{};
    time_point                sentAt_{};
    time_point                nextQuery_{};
    time_point                nextChangeAsks_{};   // when a changed server may be asked at once
    std::chrono::milliseconds retry_{Traits::sntpRetry};
    bool                      denied_{false};
    static constexpr std::array<std::byte, 4> kodDeny{std::byte{'D'},
                                                      std::byte{'E'},
                                                      std::byte{'N'},
                                                      std::byte{'Y'}};
    static constexpr std::array<std::byte, 4> kodRstr{std::byte{'R'},
                                                      std::byte{'S'},
                                                      std::byte{'T'},
                                                      std::byte{'R'}};
    std::optional<SntpSample>                 last_{};
    bool                                      outstanding_{false};
    bool                                      firstQuerySent_{false};
    std::uint32_t                             sequence_{0};

    // Our own clock expressed as an NTP timestamp. The device usually has no
    // idea what year it is, so the seconds field is meaningless until the
    // application sets a base - but the *differences* are what the offset
    // calculation needs, and those are correct regardless.
    NtpTimestamp localTimestamp(time_point now) {
        NtpTimestamp stamp = localTimestampNoSalt(now);
        // Low bits carry entropy as well as sub-second precision: the server
        // echoes this field back verbatim, so an attacker who cannot see our
        // request cannot produce a reply that matches it.
        auto const salt = keyedDraw(stack_.host.secret, now, ++sequence_);
        stamp.fraction ^= static_cast<std::uint32_t>(salt) & 0x0000ffffU;
        return stamp;
    }

    // Any SNTP packet is 48 bytes; the headroom is for oversized junk, which
    // receive() truncates into this buffer and onReply then rejects.
    static constexpr std::size_t drainBufferBytes = 128;

    void drain(time_point now) {
        port_.template drain<drainBufferBytes>(
          [&](auto const& received) { onReply(received.from, received.data, now); });
    }

    // What is not taken as a time sample is counted: a server whose answers are refused looks, from outside,
    // like one that does not answer.
    void onReply(UdpEndpoint                from,
                 std::span<std::byte const> msg,
                 time_point                 now) {
        if(!takeReply(from, msg, now)) { ++stack_.host.stats.sntpRepliesRejected; }
    }

    // Whether the reply became the sample.
    [[nodiscard]] bool takeReply(UdpEndpoint                from,
                                 std::span<std::byte const> msg,
                                 time_point                 now) {
        if(!outstanding_) { return false; }
        if(from.port != serverPort_ || !(from.ip == server_)) { return false; }
        if(msg.size() < sntp::packetSize) { return false; }

        auto const liVnMode = std::to_integer<std::uint8_t>(msg[0]);
        if((liVnMode & 0x07U) != sntp::modeServer) { return false; }
        if((liVnMode >> 6) == 3) { return false; }   // leap indicator 3 = clock not synchronised

        auto const stratum = std::to_integer<std::uint8_t>(msg[1]);
        // Stratum 0 is a "kiss of death" packet, not a time source; 16 and
        // above is an unsynchronised server. A KoD whose reference id reads
        // DENY or RSTR (section 8) is an instruction to stop asking this
        // server - honoured only when it echoes our originate timestamp, or
        // anyone could silence the client with one forged packet.
        if(stratum == 0) {
            auto const originate = NtpTimestamp::fromWire(msg, sntp::originateOffset);
            if(originate.seconds == origin_.seconds && originate.fraction == origin_.fraction) {
                auto const code = std::span<std::byte const>{msg}.subspan(12, 4);
                if(std::ranges::equal(code, std::span{kodDeny})
                   || std::ranges::equal(code, std::span{kodRstr}))
                {
                    NET_LOG_E("sntp: server sent kiss-o'-death - not asking it again");
                    denied_      = true;
                    outstanding_ = false;
                }
            }
            return false;
        }
        if(stratum >= 16) { return false; }

        auto const originate = NtpTimestamp::fromWire(msg, sntp::originateOffset);
        // The reply must echo the exact timestamp we sent. This is the whole
        // of SNTP's off-path spoofing protection.
        if(originate.seconds != origin_.seconds || originate.fraction != origin_.fraction) {
            return false;
        }

        auto const receiveStamp  = NtpTimestamp::fromWire(msg, sntp::receiveOffset);
        auto const transmitStamp = NtpTimestamp::fromWire(msg, sntp::transmitOffset);
        if(transmitStamp.zero()) { return false; }

        // The server's two stamps in their era, ours in era 0.
        NtpDate const receive     = receiveStamp.dated();
        NtpDate const transmit    = transmitStamp.dated();
        NtpDate const sent        = NtpDate::ours(originate);
        NtpDate const destination = NtpDate::ours(localTimestampNoSalt(now));

        auto const t2T1 = NtpDate::difference(receive, sent);
        auto const t3T4 = NtpDate::difference(transmit, destination);
        auto const t4T1 = NtpDate::difference(destination, sent);
        auto const t3T2 = NtpDate::difference(transmit, receive);
        // A server cannot send its reply before it received the request. Each of its stamps is dated alone,
        // so a receive stamp of 0 - or any in the other era - next to a transmit stamp of today reads as a
        // reply sent years before the request arrived; the delay then comes out as those years, positive,
        // and the offset as half of them. Read bare, the same reply had given a negative delay and been
        // refused below. A sign test on the count, as there.
        if(t3T2.count() < 0) { return false; }

        SntpSample sample{};
        sample.offset    = (t2T1 + t3T4) / 2;
        sample.roundTrip = t4T1 - t3T2;
        sample.stratum   = stratum;
        sample.local     = hostTime<std::chrono::milliseconds>(now);
        if(auto const serverTime = transmit.unixTime()) { sample.serverTime = *serverTime; }

        // A negative round trip means the timestamps are inconsistent - a
        // broken server, or one whose reply we mismatched. A sign test on the
        // count: compared as durations (`< milliseconds{0}`), instcombine
        // folds `t4T1 - t3T2 < 0` into `t4T1 < t3T2`, which keeps both
        // differences live - and inlined into an application's hot loop that
        // moved its register allocation and stack frame by -28..+48 bytes.
        if(sample.roundTrip.count() < 0) { return false; }

        last_        = sample;
        outstanding_ = false;
        // An answer ends the backoff: the next miss starts over from the floor.
        retry_ = Traits::sntpRetry;
        return true;
    }

    // Same conversion as localTimestamp but without the entropy in the low
    // bits, for the receive timestamp where only precision matters.
    [[nodiscard]] NtpTimestamp localTimestampNoSalt(time_point now) const {
        auto const micros = static_cast<std::uint64_t>(
          std::chrono::duration_cast<std::chrono::microseconds>(now.time_since_epoch()).count());
        NtpTimestamp stamp{};
        stamp.seconds  = static_cast<std::uint32_t>(micros / 1'000'000U);
        stamp.fraction = static_cast<std::uint32_t>((micros % 1'000'000U) * 4295U);   // ~2^32 / 1e6
        return stamp;
    }
};

}   // namespace Kvasir::Net

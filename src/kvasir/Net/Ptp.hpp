#pragma once
#include "kvasir/Net/Endian.hpp"
#include "kvasir/Net/Handles.hpp"
#include "kvasir/Net/Instant.hpp"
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
// PTP (IEEE 1588-2008) slave-only ordinary clock, end-to-end delay mechanism,
// over UDP/IPv4.
//
// ## What this gives you, and what it does not
//
// PTP's reputation is sub-microsecond synchronisation. That reputation is
// earned by *hardware* timestamping: the MAC captures the exact moment a Sync
// frame crossed the wire, and the protocol arithmetic then has almost nothing
// left to remove. This implementation has no such hardware - the CYW43 is a
// SPI-attached radio with no timestamp unit exposed - so timestamps are taken
// in software, as close to frame ingress as the driver allows
// (`HostContext::rxTimestamp`, set in `NetStack::onFrame`).
//
// The honest consequence: expect tens of microseconds to milliseconds,
// dominated by SPI transfer time and poll-loop scheduling, and expect it to
// degrade under load. That is better than SNTP - the measurement is on the
// local link, with no server queueing and a much shorter path - but it is
// nowhere near what a PTP-capable NIC delivers. If you need the real thing you
// need hardware that timestamps, and no amount of protocol code substitutes.
//
// What it *is* good for: participating correctly in an existing PTP domain,
// following a grandmaster that other equipment is already following, and
// getting a defensible offset measurement without a second time protocol on
// the network.
//
// ## The measurement
//
//     t1 = master's Sync transmit time   (from Sync, or Follow_Up if two-step)
//     t2 = our receive time of that Sync
//     t3 = our Delay_Req transmit time
//     t4 = master's receive time of it   (from Delay_Resp)
//
//     offset     = ((t2 - t1) - (t4 - t3)) / 2
//     path delay = ((t2 - t1) + (t4 - t3)) / 2
//
// The halving assumes the path is symmetric. On a shared radio it is not,
// quite, and that asymmetry lands directly in the offset - which is the other
// reason not to promise microseconds here.
//
// Like the SNTP client, this reports and never steers: what to do with an
// offset is the application's decision.
//
// There is a start() but deliberately no stop(): a slave has to be listening
// whenever the master speaks, so the event and general sockets are held for
// the life of the device - across link loss too; HostServices::reset() leaves
// it running, and the measurement simply resumes with the next Sync.
// ---------------------------------------------------------------------------

namespace ptp {

    inline constexpr std::uint16_t eventPort   = 319;   // Sync, Delay_Req
    inline constexpr std::uint16_t generalPort = 320;   // Follow_Up, Delay_Resp, Announce

    // 224.0.1.129 - the default PTP domain's multicast group. Parsed once, at
    // compile time, like mdns::Group4.
    inline constexpr Ipv4Address multicastGroup{"224.0.1.129"};

    inline constexpr std::uint8_t msgSync      = 0x0;
    inline constexpr std::uint8_t msgDelayReq  = 0x1;
    inline constexpr std::uint8_t msgFollowUp  = 0x8;
    inline constexpr std::uint8_t msgDelayResp = 0x9;
    inline constexpr std::uint8_t msgAnnounce  = 0xb;

    inline constexpr std::size_t headerSize    = 34;
    inline constexpr std::size_t timestampSize = 10;   // 6-byte seconds + 4-byte nanoseconds
    inline constexpr std::size_t syncSize      = headerSize + timestampSize;
    inline constexpr std::size_t delayReqSize  = headerSize + timestampSize;
    inline constexpr std::size_t delayRespSize = headerSize + timestampSize + 10;

    // Header field offsets (IEEE 1588-2008 table 18).
    inline constexpr std::size_t typeOffset    = 0;   // low nibble
    inline constexpr std::size_t versionOffset = 1;
    inline constexpr std::size_t lengthOffset  = 2;
    inline constexpr std::size_t domainOffset  = 4;
    inline constexpr std::size_t flagsOffset   = 6;
    // correctionField (13.3.2.7): nanoseconds scaled by 2^16, signed. A
    // transparent clock adds its residence time here; the slave must
    // subtract it. It was never read.
    inline constexpr std::size_t correctionOffset    = 8;
    inline constexpr std::size_t clockIdentityOffset = 20;   // sourcePortIdentity
    inline constexpr std::size_t sequenceOffset      = 30;
    inline constexpr std::size_t controlOffset       = 32;
    inline constexpr std::size_t logIntervalOffset   = 33;

    // Delay_Resp body: receiveTimestamp, then the requestingPortIdentity of
    // the slave whose Delay_Req is being answered.
    inline constexpr std::size_t requestingIdentityOffset = headerSize + timestampSize;

    // Announce body (13.5): originTimestamp, currentUtcOffset, reserved,
    // grandmasterPriority1, grandmasterClockQuality{class, accuracy,
    // variance}, grandmasterPriority2, grandmasterIdentity, stepsRemoved,
    // timeSource. The fields the best-master comparison reads.
    inline constexpr std::size_t announcePriority1Offset  = headerSize + timestampSize + 3;
    inline constexpr std::size_t announceClockClassOffset = announcePriority1Offset + 1;
    inline constexpr std::size_t announcePriority2Offset  = announcePriority1Offset + 5;
    inline constexpr std::size_t announceSize             = headerSize + 30;

    inline constexpr std::uint16_t flagTwoStep = 0x0200;   // byte 6 bit 1, network order

}   // namespace ptp

// A PTP timestamp: 48-bit seconds plus nanoseconds. Held as signed nanoseconds
// since its timeline's epoch once parsed (the PTP epoch for the master's
// stamps, boot for ours), which is enough for ~292 years either side of the
// epoch and makes the arithmetic ordinary.
struct PtpTimestamp {
    std::chrono::nanoseconds sinceEpoch{};

    // The seconds field is 48 bits - up to about 8.9 million years - while
    // signed nanoseconds run out after 292. A message claiming a time beyond
    // that is either corrupt or hostile, and multiplying it out is signed
    // overflow, which is undefined behaviour rather than a large number. So
    // parsing can fail, and callers have to say what they do about it.
    static constexpr std::chrono::seconds latest{9'223'372'036LL};   // int64 ns limit

    // The wire form is 48 bits of seconds followed by 32 of nanoseconds - a
    // width no integer type has, which is why the seconds are assembled by
    // hand rather than loaded.
    [[nodiscard]] static constexpr std::optional<PtpTimestamp> fromWire(std::span<std::byte const,
                                                                                  10> field) {
        std::uint64_t secs = 0;
        for(std::size_t index = 0; index < 6; ++index) {
            secs = (secs << 8) | std::to_integer<std::uint64_t>(field[index]);
        }
        if(secs > static_cast<std::uint64_t>(latest.count())) { return std::nullopt; }
        auto const nanos = loadBigEndian<std::uint32_t>(field, 6);
        if(nanos >= 1'000'000'000U) { return std::nullopt; }   // not a valid fraction
        return PtpTimestamp{std::chrono::seconds{static_cast<std::int64_t>(secs)}
                            + std::chrono::nanoseconds{static_cast<std::int64_t>(nanos)}};
    }

    constexpr void toWire(std::span<std::byte,
                                    10> field) const {
        auto const count = sinceEpoch.count();
        auto const secs  = static_cast<std::uint64_t>(count / 1'000'000'000LL);
        auto const nanos = static_cast<std::uint32_t>(count % 1'000'000'000LL);
        for(std::size_t index = 0; index < 6; ++index) {
            field[index] = static_cast<std::byte>((secs >> ((5 - index) * 8)) & 0xff);
        }
        storeBigEndian<std::uint32_t>(field, 6, nanos);
    }
};

struct PtpSample {
    // IEEE 1588's offsetFromMaster: how far OUR clock is AHEAD of the
    // master's. Positive means we are fast.
    //
    //     master_time = our_time - offsetFromMaster
    //
    // Note this is the opposite sign convention to SNTP, whose offset is what
    // you ADD to the local clock (see SntpSample). Both follow their own
    // standard, and getting them the wrong way round steers a clock to twice
    // the error instead of to zero - so the name says which one this is.
    std::chrono::nanoseconds offsetFromMaster{};
    std::chrono::nanoseconds pathDelay{};   // one-way, assuming a symmetric path
    std::uint16_t            sequence{};
};

template<typename Stack, ClockLike Clock, NetTraitsLike Traits = DefaultNetTraits>
struct PtpSlave {
    using time_point = typename Clock::time_point;

    explicit PtpSlave(Stack& stack) : stack_{stack} {}

    // Join the PTP multicast group and open both ports. Event and general
    // messages are split across two ports so that a timestamping NIC can treat
    // the event port specially - a distinction this implementation inherits
    // even though it timestamps in software.
    bool start() {
        if(started_) { return true; }
        // Open only what is missing. Reassigning a handle that already holds
        // its port would bind the new socket FIRST - which the demux refuses
        // as a duplicate - and then release the working one, so a retry after
        // a partial failure (say, one socket short at boot) would free
        // whichever port it held and fail on the other, alternating for ever.
        if(!event_) { event_ = stack_.openUdp(ptp::eventPort, PortClass::service); }
        if(!general_) { general_ = stack_.openUdp(ptp::generalPort, PortClass::service); }
        if(!event_ || !general_) { return false; }
        (void)stack_.joinMulticast(ptp::multicastGroup);
        started_ = true;
        return true;
    }

    [[nodiscard]] bool started() const { return started_; }

    // Release both ports and forget the master. For the application that
    // wants PTP off (or the sockets back). The multicast membership stays:
    // the group table is shared and re-announced by the stack.
    void stop() {
        event_.reset();
        general_.reset();
        started_           = false;
        haveMaster_        = false;
        haveSync_          = false;
        awaitingFollowUp_  = false;
        awaitingDelayResp_ = false;
        last_.reset();
    }

    // Which PTP domain (IEEE 1588 clause 7.1) to listen to; 0 until set.
    void setDomain(std::uint8_t domain) { domain_ = domain; }

    [[nodiscard]] std::uint8_t domain() const { return domain_; }

    // The most recent complete measurement, if any.
    [[nodiscard]] std::optional<PtpSample> last() const { return last_; }

    // Whether a master has been seen recently enough to be believed.
    [[nodiscard]] bool synchronized(time_point now) const {
        return last_.has_value() && (now - lastAt_) < Traits::ptpTimeout;
    }

    // Tick, not now: see Tick.hpp.
    void service(Tick<Clock> const& tick) {
        auto const now = tick.now;
        if(!started_) { return; }
        drainEvent(now);
        drainGeneral(now);

        // The best-master stand-in needs the analogue of the standard's
        // announce receipt timeout: a master that has fallen silent must be
        // forgotten, or a grandmaster that is replaced (new hardware, new
        // clock identity) leaves the slave deaf to its successor until
        // reboot. Same horizon as synchronized(): a master too stale to be
        // believed is too stale to hold the slot. Checked before the
        // Delay_Req send so the last act towards a dead master is not one
        // more question.
        if(haveMaster_ && (now - lastMasterSeen_) >= Traits::ptpTimeout) {
            haveMaster_        = false;
            haveSync_          = false;
            awaitingFollowUp_  = false;
            awaitingDelayResp_ = false;
        }

        // A Delay_Req is how we measure the reverse path. It is sent
        // occasionally rather than per Sync: the master answers every one, and
        // a slave that asks constantly is a slave that scales badly.
        if(haveSync_ && nextDelayReq_.reached(now)) {
            sendDelayReq();
            nextDelayReq_ = now + Traits::ptpDelayReqInterval;
        }
    }

private:
    Stack&           stack_;
    UdpSocket<Stack> event_{};
    UdpSocket<Stack> general_{};

    std::array<std::byte, 8> masterIdentity_{};
    bool                     haveMaster_{false};
    std::uint8_t             domain_{0};
    // What the current master announced, for the comparison with a rival.
    std::uint8_t masterPriority1_{255};
    std::uint8_t masterClockClass_{255};
    std::uint8_t masterPriority2_{255};
    // Corrections accumulated on the Sync leg (Sync + Follow_Up) and on the
    // Delay_Resp.
    std::chrono::nanoseconds syncCorrection_{0};
    std::chrono::nanoseconds respCorrection_{0};

    // The half-finished measurement.
    PtpTimestamp  t1_{};   // master's Sync transmit
    PtpTimestamp  t2_{};   // our receive of it
    PtpTimestamp  t3_{};   // our Delay_Req transmit
    std::uint16_t syncSequence_{0};
    std::uint16_t delayReqSequence_{0};
    bool          haveSync_{false};
    bool          awaitingFollowUp_{false};
    bool          awaitingDelayResp_{false};

    std::optional<PtpSample> last_{};
    time_point               lastAt_{};
    time_point               lastMasterSeen_{};
    Instant<Clock>           nextDelayReq_{};   // not set until the first Sync
    bool                     started_{false};

    // Our clock as a PTP timestamp. Monotonic since boot rather than wall
    // clock, which is fine: every quantity the protocol computes is a
    // difference.
    static PtpTimestamp localTimestamp(time_point now) {
        return PtpTimestamp{
          std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch())};
    }

    // When a received datagram's frame arrived, on the same timeline.
    static PtpTimestamp arrivalOf(auto const& received) {
        return PtpTimestamp{
          HostTime<std::chrono::nanoseconds>{received.arrival}.time_since_epoch()};
    }

    bool headerOk(std::span<std::byte const> msg,
                  std::uint8_t&              type) const {
        if(msg.size() < ptp::headerSize) { return false; }
        type               = std::to_integer<std::uint8_t>(msg[ptp::typeOffset]) & 0x0f;
        auto const version = std::to_integer<std::uint8_t>(msg[ptp::versionOffset]) & 0x0f;
        if(version != 2) { return false; }   // only 1588-2008 on the wire here
        if(std::to_integer<std::uint8_t>(msg[ptp::domainOffset]) != domain_) { return false; }
        // messageLength must describe a message that fits in the datagram
        // and is at least a header; a lie here is a malformed message.
        auto const length = loadBigEndian<std::uint16_t>(msg, ptp::lengthOffset);
        return length >= ptp::headerSize && length <= msg.size();
    }

    // The message's correctionField.
    static std::chrono::nanoseconds correction(std::span<std::byte const> msg) {
        return std::chrono::nanoseconds{correctionCount(msg)};
    }

    // The decode behind it, out of line and returning the bare count: on
    // 32-bit Arm a function returning a 64-bit duration returns it through
    // memory (AAPCS: a composite over 4 bytes) - a temporary and a copy at each
    // of the four callers - where an int64 comes back in r0:r1. The wrapper
    // above inlines, so every caller still sees a duration.
    static std::int64_t correctionCount(std::span<std::byte const> msg) {
        // Two 32-bit halves: the endian helpers stop at 32 bits on purpose.
        auto const hi  = loadBigEndian<std::uint32_t>(msg, ptp::correctionOffset);
        auto const lo  = loadBigEndian<std::uint32_t>(msg, ptp::correctionOffset + 4);
        auto const raw = static_cast<std::int64_t>((static_cast<std::uint64_t>(hi) << 32) | lo);
        return raw >> 16;   // arithmetic: the field is signed nanoseconds, scaled by 2^16
    }

    // Everything after the first Announce must come from the same master, or a
    // second clock on the link can drag us around at will. This is a stand-in
    // for the full best-master-clock algorithm: adequate for a domain with one
    // grandmaster, which is the common case, and honest about being no more
    // than that.
    [[nodiscard]] bool fromOurMaster(std::span<std::byte const> msg) const {
        return haveMaster_
            && std::ranges::equal(msg.subspan(ptp::clockIdentityOffset).first<8>(),
                                  masterIdentity_);
    }

    void adoptMaster(std::span<std::byte const> msg,
                     time_point                 now) {
        std::ranges::copy(msg.subspan(ptp::clockIdentityOffset).first<8>(),
                          masterIdentity_.begin());
        masterPriority1_  = std::to_integer<std::uint8_t>(msg[ptp::announcePriority1Offset]);
        masterClockClass_ = std::to_integer<std::uint8_t>(msg[ptp::announceClockClassOffset]);
        masterPriority2_  = std::to_integer<std::uint8_t>(msg[ptp::announcePriority2Offset]);
        haveMaster_       = true;
        lastMasterSeen_   = now;
        haveSync_         = false;   // nothing measured against the old one carries over
        awaitingFollowUp_ = false;
    }

    // The best-master comparison of IEEE 1588 clause 9.3.2.5, on the fields
    // an Announce carries: lower priority1 wins, then lower clockClass, then
    // lower priority2, then the lower clock identity. Ties go to the
    // incumbent. Adopting the first Sync on the group unconditionally and
    // holding it for ptpTimeout would let any host own this slave's clock
    // by speaking first.
    [[nodiscard]] bool announceIsBetter(std::span<std::byte const> msg) const {
        auto const p1 = std::to_integer<std::uint8_t>(msg[ptp::announcePriority1Offset]);
        auto const cc = std::to_integer<std::uint8_t>(msg[ptp::announceClockClassOffset]);
        auto const p2 = std::to_integer<std::uint8_t>(msg[ptp::announcePriority2Offset]);
        if(p1 != masterPriority1_) { return p1 < masterPriority1_; }
        if(cc != masterClockClass_) { return cc < masterClockClass_; }
        if(p2 != masterPriority2_) { return p2 < masterPriority2_; }
        auto const id = msg.subspan(ptp::clockIdentityOffset).first<8>();
        return std::ranges::lexicographical_compare(id, masterIdentity_);
    }

    // Our own port identity: EUI-64 derived from the MAC per IEEE 1588 clause
    // 7.5.2.2.2, port number 1. Written into every Delay_Req, and required to
    // match in every Delay_Resp - on a multicast domain every slave hears
    // every reply, all slaves start their sequence numbers the same way, and
    // a sequence match alone would let another slave's Delay_Resp poison our
    // t4 with its timestamps.
    [[nodiscard]] std::array<std::byte,
                             10>
    ourPortIdentity() const {
        std::array<std::byte, 10> id{};
        auto const&               mac = stack_.host.mac.octets;
        id[0]                         = mac[0];
        id[1]                         = mac[1];
        id[2]                         = mac[2];
        id[3]                         = std::byte{0xff};
        id[4]                         = std::byte{0xfe};
        id[5]                         = mac[3];
        id[6]                         = mac[4];
        id[7]                         = mac[5];
        storeBigEndian<std::uint16_t>(id, 8, 1);   // port number
        return id;
    }

    // Longer than any message this slave parses; the rest is headroom for
    // oversized junk, which the header check then rejects.
    static constexpr std::size_t drainBufferBytes = 256;

    void drainEvent(time_point now) {
        event_.template drain<drainBufferBytes>([&](auto const& received) {
            // The arrival time of *this datagram*, captured when its frame came
            // in. Reading the stack's "last frame arrived" field here instead
            // would be wrong twice over: the datagram has been sitting in a
            // queue, and every frame that arrived meanwhile - for any protocol
            // - has overwritten that field. On a quiet link the difference is
            // invisible; under load it turns the measurement into noise.
            onEvent(received.data, arrivalOf(received), now);
        });
    }

    void drainGeneral(time_point now) {
        general_.template drain<drainBufferBytes>(
          [&](auto const& received) { onGeneral(received.data, now); });
    }

    void onEvent(std::span<std::byte const> msg,
                 PtpTimestamp               arrival,
                 time_point                 now) {
        std::uint8_t type = 0;
        if(!headerOk(msg, type)) { return; }
        if(type != ptp::msgSync) { return; }   // Delay_Req is a master's problem
        if(msg.size() < ptp::syncSize) { return; }
        // A master is adopted from its Announce, never from a Sync: a Sync
        // names no priority or quality to judge it by.
        if(!haveMaster_ || !fromOurMaster(msg)) { return; }
        lastMasterSeen_ = now;

        auto const flags = loadBigEndian<std::uint16_t>(msg, ptp::flagsOffset);
        if((flags & ptp::flagTwoStep) != 0) {
            // Two-step: this Sync's timestamp is only approximate and the real
            // one follows. Wait for it rather than using the placeholder.
            // t1_ and t2_ stop being a pair the moment t2_ is overwritten, so
            // have_sync_ goes false HERE, before the new t2_ lands - a
            // Delay_Resp arriving in the gap must not compute an offset from
            // the previous Sync's t1 and this one's t2.
            syncSequence_     = loadBigEndian<std::uint16_t>(msg, ptp::sequenceOffset);
            t2_               = arrival;
            syncCorrection_   = correction(msg);   // the Follow_Up adds its own
            awaitingFollowUp_ = true;
            haveSync_         = false;
        } else {
            // Parse before committing anything: a Sync with a corrupt
            // timestamp must leave the previous t1/t2 pair intact, not
            // overwrite t2_ and walk away.
            auto const t1 = PtpTimestamp::fromWire(msg.subspan(ptp::headerSize).first<10>());
            if(!t1) { return; }
            syncSequence_     = loadBigEndian<std::uint16_t>(msg, ptp::sequenceOffset);
            t2_               = arrival;
            t1_               = *t1;
            syncCorrection_   = correction(msg);
            awaitingFollowUp_ = false;
            haveSync_         = true;
            if(!nextDelayReq_.set()) { nextDelayReq_ = now; }
        }
    }

    void onGeneral(std::span<std::byte const> msg,
                   time_point                 now) {
        std::uint8_t type = 0;
        if(!headerOk(msg, type)) { return; }

        switch(type) {
        case ptp::msgAnnounce:
            if(msg.size() < ptp::announceSize) { return; }
            if(haveMaster_ && fromOurMaster(msg)) {
                // our own master's Announce only refreshes it
                lastMasterSeen_ = now;
            } else if(!haveMaster_ || announceIsBetter(msg)) {
                // The first master, or a better clock has appeared (or the
                // grandmaster was replaced by one that outranks the old one):
                // switch.
                adoptMaster(msg, now);
            }
            break;

        case ptp::msgFollowUp:
            {
                if(!awaitingFollowUp_ || !fromOurMaster(msg)) { return; }
                lastMasterSeen_ = now;
                if(msg.size() < ptp::syncSize) { return; }
                // Must belong to the Sync we are holding, or the pair is
                // meaningless.
                if(loadBigEndian<std::uint16_t>(msg, ptp::sequenceOffset) != syncSequence_) {
                    return;
                }
                auto const t1 = PtpTimestamp::fromWire(msg.subspan(ptp::headerSize).first<10>());
                if(!t1) { return; }
                t1_ = *t1;
                syncCorrection_ += correction(msg);   // 11.3: Sync's + Follow_Up's
                awaitingFollowUp_ = false;
                haveSync_         = true;
                if(!nextDelayReq_.set()) { nextDelayReq_ = now; }
            }
            break;

        case ptp::msgDelayResp:
            {
                if(!awaitingDelayResp_ || !fromOurMaster(msg)) { return; }
                lastMasterSeen_ = now;
                if(msg.size() < ptp::delayRespSize) { return; }
                if(loadBigEndian<std::uint16_t>(msg, ptp::sequenceOffset) != delayReqSequence_) {
                    return;
                }
                // The reply must name US. The master answers every slave on
                // the group, everyone hears everything, and sequence numbers
                // collide across slaves - identity is what makes it ours.
                auto const requesting = msg.subspan(ptp::requestingIdentityOffset).first<10>();
                if(!std::ranges::equal(requesting, ourPortIdentity())) { return; }
                // And a complete measurement needs a coherent t1/t2: between
                // a two-step Sync and its Follow_Up there is none, and
                // publishing a pair that straddles two Syncs is worse than
                // skipping a round.
                if(!haveSync_) { return; }
                auto const t4 = PtpTimestamp::fromWire(msg.subspan(ptp::headerSize).first<10>());
                if(!t4) { return; }
                respCorrection_ = correction(msg);
                complete(*t4, now);
                awaitingDelayResp_ = false;
            }
            break;

        default: break;
        }
    }

    void sendDelayReq() {
        std::array<std::byte, ptp::delayReqSize> pkt{};
        pkt[ptp::typeOffset]    = static_cast<std::byte>(ptp::msgDelayReq);
        pkt[ptp::versionOffset] = std::byte{2};
        storeBigEndian<std::uint16_t>(pkt,
                                      ptp::lengthOffset,
                                      static_cast<std::uint16_t>(ptp::delayReqSize));
        pkt[ptp::domainOffset] = static_cast<std::byte>(domain_);
        ++delayReqSequence_;
        storeBigEndian<std::uint16_t>(pkt, ptp::sequenceOffset, delayReqSequence_);
        pkt[ptp::controlOffset]     = std::byte{1};      // Delay_Req
        pkt[ptp::logIntervalOffset] = std::byte{0x7f};   // not periodic

        std::ranges::copy(ourPortIdentity(), pkt.begin() + ptp::clockIdentityOffset);

        // t3 is read fresh HERE, not taken from the `now` parameter: that was
        // captured at the top of the poll loop, and every service that ran
        // since - DNS, SNTP, mDNS, our own drains - sits between it and this
        // point. All of that time would be counted into the reverse path,
        // biasing the offset by half of it. The bias scales with how busy the
        // tick was: on an idle device it is invisible (MEASURED: ~0.32 ms
        // phantom path delay before and after, which is the SPI TX/RX
        // pipeline, removable only by hardware timestamping); under load it
        // is whatever the other services spent, and that part this line
        // removes.
        t3_ = localTimestamp(Clock::now());
        t3_.toWire(std::span<std::byte>{pkt}.subspan(ptp::headerSize).first<10>());

        if(ok(event_.sendTo(UdpEndpoint{IpAddr{ptp::multicastGroup}, ptp::eventPort},
                            std::span<std::byte const>{pkt})))
        {
            awaitingDelayResp_ = true;
        }
    }

    void complete(PtpTimestamp t4,
                  time_point   now) {
        // IEEE 1588-2008 clause 11.3: the correction fields are residence
        // times on the path and come OFF the differences.
        auto const masterToSlave = t2_.sinceEpoch - t1_.sinceEpoch - syncCorrection_;
        auto const slaveToMaster = t4.sinceEpoch - t3_.sinceEpoch - respCorrection_;

        PtpSample s{};
        // offsetFromMaster = ((t2 - t1) - (t4 - t3)) / 2, i.e. how far ahead
        // of the master our clock reads once the path delay is removed.
        s.offsetFromMaster = (masterToSlave - slaveToMaster) / 2;
        s.pathDelay        = (masterToSlave + slaveToMaster) / 2;
        s.sequence         = syncSequence_;

        // A negative path delay is arithmetically impossible and means the
        // timestamps do not belong together - a lost message, or a master that
        // answered a different request. Publishing it would corrupt whatever
        // the application does with the offset.
        if(s.pathDelay < std::chrono::nanoseconds{0}) { return; }

        last_   = s;
        lastAt_ = now;
    }
};

}   // namespace Kvasir::Net

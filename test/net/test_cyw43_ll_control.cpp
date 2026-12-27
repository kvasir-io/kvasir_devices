// Tests for the CYW43 driver's SDPCM parser on the control channel (Kvasir::CYW43::Ll::parseSdpcm):
// what an ioctl reply has to look like to end the ioctl's wait.
//
// The case the file exists for: an ioctl that carries no data (WLC_UP, WLC_DOWN) is answered by a
// frame of exactly the two headers, SDPCM (12 bytes) and CDC (16), with nothing after them. The
// header bound refused that frame as "the CDC header does not fit" (>= instead of >), so both
// ioctls waited out their 500 ms on every boot and counted as timeouts. The bound itself stays:
// a CDC header that runs past the frame is still refused, and that read is the one ASan watches.
//
// And what is no broken header: the chip's frames on the event channel that carry no event.

#include "kvasir/Net/drivers/Cyw43/Cyw43Ll.hpp"

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <span>
#include <tuple>
#include <utility>
#include <vector>

namespace {

int failures = 0;

void check(bool        ok,
           char const* what) {
    std::printf("  %-68s %s\n", what, ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

struct FakeClock {
    using duration   = std::chrono::microseconds;
    using rep        = duration::rep;
    using period     = duration::period;
    using time_point = std::chrono::time_point<FakeClock>;
};

// Never reached: the parser does not touch the bus.
struct FakeSpi {};

struct FakePin {};

using Ll = Kvasir::CYW43::Ll<FakeClock, FakeSpi, FakePin, FakePin>;

void le16(std::vector<std::uint8_t>& b,
          std::size_t                at,
          std::uint16_t              v) {
    b[at]     = static_cast<std::uint8_t>(v & 0xffU);
    b[at + 1] = static_cast<std::uint8_t>(v >> 8U);
}

void le32(std::vector<std::uint8_t>& b,
          std::size_t                at,
          std::uint32_t              v) {
    for(std::size_t i = 0; i < 4; ++i) {
        b[at + i] = static_cast<std::uint8_t>((v >> (8 * i)) & 0xffU);
    }
}

// A frame on the control channel, built at the vendor offsets: the SDPCM header (size, its
// complement, sequence, channel, next length, header length, flow control, credit), then at
// `headerLength` the CDC header (cmd, len, flags = id << 16 | kind, status), then the payload.
// The vector is exactly `size` bytes long, so a read past the frame is an ASan report.
std::vector<std::uint8_t> controlReply(std::uint16_t size,
                                       std::uint8_t  headerLength,
                                       std::uint16_t id,
                                       std::uint32_t cmd) {
    std::vector<std::uint8_t> b(size);
    le16(b, 0, size);
    le16(b, 2, static_cast<std::uint16_t>(~size));
    b[5] = 0;   // control channel
    b[7] = headerLength;
    b[9] = 1;   // bus credit
    if(headerLength + Kvasir::CYW43::CdcHeader::size <= size) {
        le32(b, headerLength, cmd);
        le32(b,
             headerLength + 8U,
             (std::uint32_t{id} << 16U) | std::to_underlying(Kvasir::CYW43::IoctlKind::set));
        le32(b, headerLength + 12U, 0);   // status: ok
    }
    return b;
}

void replyWithoutPayload() {
    Ll ll{};
    ll.reqIoctlId    = 7;
    ll.ioctlIdFirst  = 7;
    auto       frame = controlReply(28, 12, 7, std::to_underlying(Kvasir::CYW43::Wlc::up));
    auto const pkt   = ll.parseSdpcm(frame, 28);
    check(pkt.kind == Kvasir::CYW43::RxPacket::Kind::control,
          "a reply of only the two headers (WLC_UP's) is a reply");
    check(pkt.payload.empty(), "  ... with an empty payload");
    check(ll.sdpcmBadHeader_ == 0, "  ... and no bad-header count");
}

void replyWithPayload() {
    Ll ll{};
    ll.reqIoctlId   = 9;
    ll.ioctlIdFirst = 9;
    auto frame      = controlReply(32, 12, 9, std::to_underlying(Kvasir::CYW43::Wlc::getVar));
    le32(frame, 28, 0x11223344);
    auto const pkt = ll.parseSdpcm(frame, 32);
    check(pkt.kind == Kvasir::CYW43::RxPacket::Kind::control && pkt.payload.size() == 4,
          "a reply with four bytes of data hands out those four");
    check(pkt.payload.size() == 4 && pkt.payload[0] == 0x44, "  ... the right four");
}

void cdcHeaderPastTheFrame() {
    Ll ll{};
    ll.reqIoctlId   = 3;
    ll.ioctlIdFirst = 3;
    // header length 14 (legal, >= 12, < size), but 14 + 16 = 30 > 28
    auto       frame = controlReply(28, 14, 3, std::to_underlying(Kvasir::CYW43::Wlc::up));
    auto const pkt   = ll.parseSdpcm(frame, 28);
    check(pkt.kind == Kvasir::CYW43::RxPacket::Kind::none,
          "a CDC header running past the frame is refused");
    check(ll.sdpcmBadHeader_ == 1, "  ... and counted as a bad header");
}

// ---- the same parser behind the bus: pollPacket -----------------------------------------------
//
// The F2 read takes the packet length from the gSPI status word (bits 19:9, statusF2PktLenMask);
// the SDPCM header carries the frame size again, checked only against its own complement. A frame
// whose size claims more than the read delivered used to be parsed to that size: its payload ran
// past the bytes the bus received, into whatever the buffer held before - in pumpRx a pool slot,
// so the last frame's tail, or the next slot. fuzz_cyw43_control found it
// (regressions/fuzz_cyw43_control/).

namespace bus {

    struct Clock {
        using duration   = std::chrono::nanoseconds;
        using time_point = std::chrono::time_point<Clock, duration>;

        static inline time_point current{};

        // An interrupt that keeps the processor away for `away`, before the first look at the clock for which
        // `leaves` is true.
        static inline std::chrono::milliseconds away{};
        static inline bool (*leaves)(int look){nullptr};
        static inline int looks{0};

        static time_point now() {
            current += std::chrono::microseconds{1};
            ++looks;
            if(leaves != nullptr && leaves(looks)) {
                leaves = nullptr;
                current += away;
            }
            return current;
        }

        template<typename Duration,
                 int Count>
        static void delay() {}
    };

    // What the chip answers: every byte a read receives, in order.
    inline std::vector<std::uint8_t> answers{};
    inline std::size_t               answered{0};

    // The last transaction the host wrote, its four bytes of bus command first.
    inline std::vector<std::byte> written{};

    struct Spi {
        static bool write(std::span<std::byte const> bytes) {
            written.assign(bytes.begin(), bytes.end());
            return true;
        }

        static bool transceive(std::span<std::byte const>,
                               std::span<std::byte> rx) {
            for(auto& b : rx) {
                b = std::byte{answered < answers.size() ? answers[answered++] : std::uint8_t{0}};
            }
            return true;
        }
    };

    struct Cs {
        static void drive(bool) {}
    };

    struct Wake {
        static bool level() { return true; }   // a packet is pending
    };

    template<typename Pin>
    struct Action {
        bool level;
    };

    template<typename Pin>
    struct Read {};

    template<typename Pin>
    constexpr Action<Pin> set(Pin) {
        return {true};
    }

    template<typename Pin>
    constexpr Action<Pin> clear(Pin) {
        return {false};
    }

    template<typename Pin>
    constexpr Read<Pin> read(Pin) {
        return {};
    }

    template<typename... Pins>
    void apply(Action<Pins>... actions) {
        (Pins::drive(actions.level), ...);
    }

    template<typename Pin>
    std::tuple<bool> apply(Read<Pin>) {
        return {Pin::level()};
    }

    using Ll = Kvasir::CYW43::Ll<Clock, Spi, Cs, Wake>;

    void answer(std::uint32_t value) {
        for(int i = 0; i < 4; ++i) {
            answers.push_back(static_cast<std::uint8_t>(value >> (8 * i)));
        }
    }

    // One packet as the chip offers it: the interrupt register with F2_PACKET_AVAILABLE (read only
    // when no packet came before: after one, the layer goes straight to the status word), the
    // status word with the length `received`, then `received` bytes of a data-channel frame whose
    // SDPCM size field says `claimed` (12-byte SDPCM header, 4-byte BDC header, payload 0xa5).
    void offer(std::uint16_t received,
               std::uint16_t claimed,
               bool          first) {
        if(first) { answer(Kvasir::CYW43::intF2PacketAvail); }
        answer(Kvasir::CYW43::statusF2PktAvail
               | (std::uint32_t{received} << Kvasir::CYW43::statusF2PktLenPos));
        std::vector<std::uint8_t> frame(received, 0xa5);
        le16(frame, 0, claimed);
        le16(frame, 2, static_cast<std::uint16_t>(~claimed));
        frame[4]  = 0;      // sequence
        frame[5]  = 2;      // data channel
        frame[6]  = 0;      // next length
        frame[7]  = 12;     // header length
        frame[8]  = 0;      // flow control
        frame[9]  = 1;      // credit
        frame[12] = 0x20;   // BDC version 2
        frame[13] = 0;      // priority
        frame[14] = 0;      // interface 0
        frame[15] = 0;      // data offset
        answers.insert(answers.end(), frame.begin(), frame.end());
    }

    // The reply to the ioctl `id`, offered like `offer`'s frame.
    void offerReply(std::uint16_t      id,
                    Kvasir::CYW43::Wlc command,
                    bool               first) {
        if(first) { answer(Kvasir::CYW43::intF2PacketAvail); }
        auto const frame = controlReply(28, 12, id, std::to_underlying(command));
        answer(Kvasir::CYW43::statusF2PktAvail
               | (static_cast<std::uint32_t>(frame.size()) << Kvasir::CYW43::statusF2PktLenPos));
        answers.insert(answers.end(), frame.begin(), frame.end());
    }

    void clear() {
        answers.clear();
        answered = 0;
        written.clear();
        Clock::leaves = nullptr;
        Clock::looks  = 0;
    }

}   // namespace bus

void aFrameLongerThanItsReadIsRefused() {
    bus::answers.clear();
    bus::answered = 0;
    bus::Ll ll{};
    ll.busUp = true;
    // A pool slot, as pumpRx hands it over: room for both frames.
    std::vector<std::uint8_t> slot(1504, 0x5e);

    bus::offer(72, 76, true);   // four bytes claimed that never came
    auto const refused = ll.pollPacket(slot);
    check(refused.kind == Kvasir::CYW43::RxPacket::Kind::none,
          "a frame whose size claims more than the bus delivered is refused");
    check(ll.sdpcmBadHeader_ == 1, "  ... and counted as a bad header");

    bus::offer(72, 72, false);
    auto const taken = ll.pollPacket(slot);
    check(taken.kind == Kvasir::CYW43::RxPacket::Kind::data && taken.payload.size() == 72 - 16,
          "the next frame, its size what was read, is taken");
    bool const allReceived
      = !taken.payload.empty()
     && std::ranges::all_of(taken.payload, [](std::uint8_t b) { return b == 0xa5; });
    check(allReceived, "  ... every byte of it from the bus");
}

// Credit comes in the packets of the chip, so a command that finds none waits for one of them: it is built by then, in
// the buffer packets are read into.
void aCommandWaitsForCreditAsItWasBuilt() {
    using Kvasir::CYW43::Wlc;
    for(std::uint16_t const frame : {std::uint16_t{72}, std::uint16_t{1516}}) {
        bus::clear();
        bus::Ll ll{};
        ll.busUp    = true;
        ll.txCredit = ll.txSeq;           // none left
        bus::offer(frame, frame, true);   // a data frame, one credit in it
        bus::answer(Kvasir::CYW43::statusF2RxReady);
        bus::offerReply(2, Wlc::setVar, false);   // the second try's number
        check(ll.iovar("roam_off", 0x11223344U),
              "a command that had to wait for credit is answered");
        std::vector<std::uint8_t>
          wanted{'r', 'o', 'a', 'm', '_', 'o', 'f', 'f', 0, 0x44, 0x33, 0x22, 0x11};
        constexpr std::size_t body = 4 + bus::Ll::ioctlData;
        bool                  same = bus::written.size() >= body + wanted.size();
        for(std::size_t i = 0; same && i < wanted.size(); ++i) {
            same = std::to_integer<std::uint8_t>(bus::written[body + i]) == wanted[i];
        }
        check(same,
              "  ... and went out as it was built, not as the packet that brought the credit");
    }
}

void anAbsenceIsNoTimeout() {
    using Kvasir::CYW43::Wlc;
    {
        bus::clear();
        bus::Ll ll{};
        ll.busUp        = true;
        ll.reqIoctlId   = 7;
        ll.ioctlIdFirst = 7;
        bus::offerReply(7, Wlc::up, true);
        bus::Clock::away   = std::chrono::milliseconds{600};
        bus::Clock::leaves = [](int look) { return look == 2; };
        check(ll.ioctlWait() && ll.ioctlTimeouts_ == 0,
              "a reply that came while the processor was away for 600 ms is taken");
    }
    {
        bus::clear();
        bus::Ll ll{};
        ll.busUp    = true;
        ll.txCredit = ll.txSeq;
        bus::offer(72, 72, true);
        bus::answer(Kvasir::CYW43::statusF2RxReady);
        bus::offerReply(2, Wlc::up, false);
        bus::Clock::away   = std::chrono::milliseconds{150};
        bus::Clock::leaves = [](int) { return bus::answered != 0; };
        check(ll.setIoctl(Wlc::up, 0) && ll.ioctlTimeouts_ == 0,
              "a command whose credit came before an absence of 150 ms is sent");
    }
    {
        bus::clear();
        bus::Ll ll{};
        ll.busUp    = true;
        ll.txCredit = ll.txSeq;
        check(!ll.setIoctl(Wlc::up, 0) && ll.ioctlTimeouts_ == 1,
              "no credit at all is a timeout still");
        ll.txCredit = static_cast<std::uint8_t>(ll.txSeq + 1);
        bus::answer(0);   // the interrupt register: nothing
        check(!ll.ioctlWait() && ll.ioctlTimeouts_ == 2, "and so is no reply");
    }
    {
        // a setting that is posted: nobody waits, the next one asks what became of it
        bus::clear();
        bus::Ll ll{};
        ll.busUp    = true;
        ll.txCredit = static_cast<std::uint8_t>(ll.txSeq + 8);
        bus::answer(Kvasir::CYW43::statusF2RxReady);
        check(ll.postIovar("gpioout", 1U, 1U), "a setting is posted");
        auto const id = ll.reqIoctlId;
        bus::Clock::current += std::chrono::milliseconds{600};
        check(!ll.postIovar("gpioout", 1U, 0U) && ll.ioctlTimeouts_ == 0,
              "after an absence of 600 ms its reply may still have to be read");
        bus::offerReply(id, Wlc::setVar, true);
        (void)ll.pollPacket();
        bus::answer(Kvasir::CYW43::statusF2RxReady);
        check(ll.postIovar("gpioout", 1U, 0U) && ll.ioctlTimeouts_ == 0, "  ... which it is");
        bus::Clock::current += std::chrono::milliseconds{600};
        check(!ll.postIovar("gpioout", 1U, 1U) && ll.ioctlTimeouts_ == 0,
              "the next one has as much time again");
        bus::Clock::current += std::chrono::milliseconds{400};
        check(!ll.postIovar("gpioout", 1U, 1U) && ll.ioctlTimeouts_ == 0, "  ... all of it");
        bus::Clock::current += std::chrono::milliseconds{200};
        bus::answer(Kvasir::CYW43::statusF2RxReady);
        check(ll.postIovar("gpioout", 1U, 1U) && ll.ioctlTimeouts_ == 1,
              "  ... and is given up after that");
    }
}

void staleIdIsNotAReply() {
    Ll ll{};
    ll.reqIoctlId    = 12;
    ll.ioctlIdFirst  = 12;
    auto       frame = controlReply(28, 12, 11, std::to_underlying(Kvasir::CYW43::Wlc::down));
    auto const pkt   = ll.parseSdpcm(frame, 28);
    check(pkt.kind == Kvasir::CYW43::RxPacket::Kind::none && ll.ioctlIdStale_ == 1,
          "an empty reply to an earlier ioctl is still refused as stale");
}

// A frame on the event channel: the SDPCM header, at `headerLength` a BDC header with `words` in its data offset, and
// from there an event when `event` says so (the Broadcom ethertype and OUI). As long as `size`, for ASan.
std::vector<std::uint8_t> eventChannel(std::uint16_t size,
                                       std::uint8_t  headerLength,
                                       std::uint8_t  words,
                                       bool          event) {
    std::vector<std::uint8_t> b(size, 0x7c);
    le16(b, 0, size);
    le16(b, 2, static_cast<std::uint16_t>(~size));
    b[5] = 1;   // event channel
    b[7] = headerLength;
    b[8] = 0;
    b[9] = 16;   // bus credit
    if(headerLength + Kvasir::CYW43::BdcHeader::size <= size) { b[headerLength + 3U] = words; }
    if(event) {
        std::size_t const at
          = headerLength + Kvasir::CYW43::BdcHeader::size + std::size_t{4} * words;
        b[at + 12] = 0x88;
        b[at + 13] = 0x6c;
        b[at + 19] = 0x00;
        b[at + 20] = 0x10;
        b[at + 21] = 0x18;
    }
    return b;
}

struct Counted {
    Kvasir::CYW43::RxPacket::Kind kind;
    std::uint32_t                 badHeaders;
    std::uint32_t                 eventless;
    std::uint8_t                  credit;

    bool operator==(Counted const&) const = default;
};

Counted parsed(std::vector<std::uint8_t> frame) {
    Ll         ll{};
    auto const pkt = ll.parseSdpcm(frame, static_cast<std::uint16_t>(frame.size()));
    return {pkt.kind, ll.sdpcmBadHeader_, ll.eventlessFrames_, ll.txCredit};
}

void aFrameWithoutAnEventIsNoBadHeader() {
    using enum Kvasir::CYW43::RxPacket::Kind;
    // The offset is whatever the octet holds: 0x4a words end past the 256 octets, none do not.
    check(parsed(eventChannel(256, 12, 0x4a, false)) == Counted{none, 0, 1, 16},
          "event channel, bare header, no event: counted as that, credit taken");
    check(parsed(eventChannel(256, 12, 0, false)) == Counted{none, 0, 1, 16},
          "  ... wherever its content seems to point");
    check(parsed(eventChannel(14, 12, 0, false)) == Counted{none, 0, 1, 16}, "  ... however short");
    check(parsed(eventChannel(256, 12, 1, true)) == Counted{event, 0, 0, 16},
          "an event behind a bare header is an event");
    check(parsed(eventChannel(12, 12, 0, false)) == Counted{none, 0, 0, 16},
          "a header alone, the credit's own frame, is neither");

    check(parsed(eventChannel(256, 14, 1, true)) == Counted{event, 0, 0, 16},
          "an event behind a padded header is one");
    check(parsed(eventChannel(256, 14, 0x4a, false)) == Counted{none, 1, 0, 16},
          "  ... and with its data offset past the frame a bad header");
    check(parsed(eventChannel(17, 14, 0, false)) == Counted{none, 1, 0, 16},
          "  ... as with a BDC header past it");
    check(parsed(eventChannel(256, 14, 1, false)) == Counted{none, 0, 0, 16},
          "an unknown message behind a header that is right is neither");
}

void lengthsThatCannotBeRightAreBadHeaders() {
    bus::clear();
    bus::Ll ll{};
    ll.busUp = true;
    std::vector<std::uint8_t> slot(1504, 0x5e);
    bus::offer(72, 72, true);
    bus::answers[bus::answers.size() - 72 + 2] ^= 0x01;   // the size's complement
    check(ll.pollPacket(slot).kind == Kvasir::CYW43::RxPacket::Kind::none
            && ll.sdpcmBadHeader_ == 1,
          "a size its complement does not agree with is a bad header");
    bus::offer(72, 8, false);
    check(ll.pollPacket(slot).kind == Kvasir::CYW43::RxPacket::Kind::none
            && ll.sdpcmBadHeader_ == 2,
          "  ... and so is one shorter than the header");
    check(ll.eventlessFrames_ == 0, "  ... neither of them a frame without an event");
}

}   // namespace

int main() {
    // provoked by anAbsenceIsNoTimeout's last part
    UcLogShim::allow("cyw43: ioctl send stalled");
    UcLogShim::allow("cyw43: ioctl cmd {} timeout");
    std::printf("cyw43 ll control channel\n");
    replyWithoutPayload();
    replyWithPayload();
    cdcHeaderPastTheFrame();
    staleIdIsNotAReply();
    aFrameLongerThanItsReadIsRefused();
    aFrameWithoutAnEventIsNoBadHeader();
    lengthsThatCannotBeRightAreBadHeaders();
    aCommandWaitsForCreditAsItWasBuilt();
    anAbsenceIsNoTimeout();
    std::printf("%s\n", failures == 0 ? "PASS" : "FAIL");
    return failures == 0 ? 0 : 1;
}

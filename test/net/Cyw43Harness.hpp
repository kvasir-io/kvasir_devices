#pragma once
// Enough of a board, and of a CYW43439, to run Cyw43Raw from power-on to the end of its firmware and NVRAM download.
//
// The driver talks to the chip through a bus with two static calls (Cyw43SpiLike: `write`, `transceive`), three pins
// (CS, WL_REG_ON, host wake) and a clock. This header gives it all of them - and, behind the bus, a model of the chip,
// because bring-up is addressed: the driver moves the backplane window, writes a core's control registers and reads
// them back, and a scripted reply would have to know its sequence to be right.
//
// The model sits where the transport (Cyw43PioSpi, the PIO gSPI bus) sits: it sees the bytes the driver hands the bus, in
// the driver's byte order, not the wire. From the CYW43439 datasheet (002-30348 Rev. *B; "md l." = line of its
// Markdown conversion):
//   * a transaction is one CS frame; its first word is the command: bit 31 write, 30 incrementing address, 29:28 the
//     function (0 the gSPI registers, 1 the backplane - at most 64 bytes - 2 WLAN), 27:11 the address, 10:0 the
//     length, 0 meaning 2048 (4.2.1, Figure 12, md l.769-778). Write data follows the command; read data follows the
//     function's response delay;
//   * the chip starts in 16-bit word mode (register 0x0000 bit 0 = 0, Table 6, md l.871): a word travels as two
//     halves, which the driver's bytes carry swapped (its swap16x2) until it sets that bit;
//   * 0x0014 reads 0xFEEDBEAD (md l.912); 0x001D, F1's response delay, is the number of bytes shifted out before read
//     data, 4 after power-on (md l.913);
//   * WL_REG_ON low resets the chip (md l.925): registers and RAM start again.
// Not in the datasheet, and taken from the driver's constants (Cyw43Ll.hpp, which has them from the vendor driver): the
// backplane window registers (F1 0x1000A-C) and the access flag, chipClockCsr's ALP/HT bits, and the AI wrapper's
// ioctrl and resetctrl - both cores read "in reset" after power-on.
//
// Past the ARM start the model has the firmware's end of F2 only where a test asks for it (Firmware::running): the
// status word and the packet interrupt, SDPCM frames on the control, event and data channels, ioctl replies, transmit
// credit. From the same constants; the layout of what it SENDS is written out here, not taken from the driver's
// serializers (the layouts: georgerobotics cyw43-driver cyw43_ll.c, struct sdpcm_header_t, ioctl_header_t,
// sdpcm_bdc_header_t, cyw43_async_event_t). Not modelled: the radio, timing, what an ioctl's value does. Without
// Firmware::running F2 stays silent and bring-up waits there, as a chip whose firmware never starts.
//
// The pin actions (`apply`, `set`, `clear`, `read`) live in this namespace and are found by ADL from the pin types,
// which is how the driver's unqualified `apply(clear(Pwr{}))` binds to them.

#include "kvasir/Net/drivers/Cyw43/Cyw43Ll.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <iterator>
#include <map>
#include <span>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

namespace Cyw43Test {

namespace C = Kvasir::CYW43;

// A manually advanced clock, as W5500Harness's: the driver's deadlines then depend on what the test does, not on wall
// time. Each read costs 50 ns, so a spin on `now()` (Ll::delay) ends.
struct Clock {
    using duration   = std::chrono::nanoseconds;
    using time_point = std::chrono::time_point<Clock, duration>;

    static inline time_point current{};

    static time_point now() {
        current += std::chrono::nanoseconds{50};
        return current;
    }

    template<typename Rep,
             typename Period>
    static void advance(std::chrono::duration<Rep,
                                              Period> by) {
        current += std::chrono::duration_cast<duration>(by);
    }

    static void reset() { current = time_point{}; }

    // The gap after a deselect: nothing to wait for on a host.
    template<typename Duration,
             int Count>
    static void delay() {}
};

// The firmware's end of F2 (the WLAN function).
struct Firmware {
    using Bytes = std::vector<std::uint8_t>;

    struct Event {
        std::uint32_t               type{};
        std::uint32_t               status{};
        std::uint32_t               reason{};
        std::uint16_t               flags{};
        std::array<std::uint8_t, 6> address{};
        std::chrono::milliseconds   after{
          0};   // in `joins`: how long after the SET_SSID it is reported
    };

    struct Request {
        Clock::time_point at{};
        std::uint32_t     command{};
        std::uint32_t     interface{};
        bool              set{};
        Bytes             data{};
    };

    struct Frame {
        Clock::time_point at{};
        std::uint8_t      interface{};
        Bytes             ethernet{};
    };

    static constexpr std::uint32_t up      = 2;
    static constexpr std::uint32_t down    = 3;
    static constexpr std::uint32_t setSsid = 26;
    static constexpr std::uint32_t leave   = 52;   // WLC_DISASSOC
    static constexpr std::uint32_t setPmk  = 268;
    static constexpr std::uint32_t getVar  = 262;
    static constexpr std::uint32_t setVar  = 263;

    // The status word of an ioctl reply (the CDC header's fourth word, cyw43_ll.c's ioctl_header_t): 0 for success,
    // else a negative BCME error. The numbers are not in the datasheet; they are the firmware's, as the vendor's
    // Linux driver names them (Linux v6.12 drivers/net/wireless/broadcom/brcm80211/brcmfmac/fwil.c,
    // brcmf_fil_errstr[-status] in brcmf_fil_cmd_data).
    static constexpr std::int32_t bcmeError       = -1;    // BCME_ERROR
    static constexpr std::int32_t bcmeNotDown     = -5;    // BCME_NOTDOWN: "the device is not down"
    static constexpr std::int32_t bcmeUnsupported = -23;   // BCME_UNSUPPORTED

    // ----- what the test sets
    static inline bool running{false};
    static inline bool grantsCredit{true};
    // How many frames past the host's next one the credit in each frame the chip sends reaches: 8 is ahead of
    // anything the driver stages, 1 lets one frame (or one ioctl) out per frame of the chip's, 0 grants nothing - the
    // host keeps what it was granted before, which the chip cannot take back. Kept across a power cycle: a property
    // of the chip in the test, where `grantsCredit` is one of its moments.
    static inline std::uint8_t creditWindow{8};
    static inline std::vector<std::vector<Event>>
      joins{};   // what each SET_SSID is answered with, in order; the
                 // last one stands for every further join
    static inline std::vector<Event>
      beforeNextReply{};   // reported ahead of the next ioctl's reply
    // The status the replies carry: by command, and for GET_VAR / SET_VAR by the iovar's name (which wins). A
    // refused SET_SSID starts no join: its events are not reported.
    static inline std::map<std::uint32_t, std::int32_t>            replyStatus{};
    static inline std::map<std::string, std::int32_t, std::less<>> iovarStatus{};
    // Settings the firmware takes only while its interface is down: set while it is up, they are answered
    // BCME_NOTDOWN. Read on the part: before the driver put the interface down first, these three were refused so on
    // every boot (the driver's State::wifiCfg says why). WLC_UP and WLC_DOWN move the interface; the firmware starts
    // with it up.
    static inline std::vector<std::string_view> downOnly{"apsta", "ampdu_rx_factor", "mfp"};
    // How many of the next replies to a command are lost: the request is carried out (a SET_SSID's join reports its
    // events), its answer never reaches the host.
    static inline std::map<std::uint32_t, int> lostReplies{};

    // A firmware that fell silent takes whatever the host sends and says nothing more - no reply, no event, no frame,
    // no credit - until it is powered down (powerOn). `silentJoins`: by itself, right after its reply to a SET_SSID,
    // that many times.
    static inline bool silent{false};
    static inline int  silentJoins{0};

    static void fallSilent() {
        silent = true;
        toHost.clear();
    }

    // Silent for want of power: its registers read as zero too, so that it is never ready for a frame.
    static inline bool powered{true};

    static void losePower() {
        fallSilent();
        powered = false;
    }

    // WLC_DISASSOC ends the association or the attempt there is, and what the chip had still to say about it: it
    // reports DISASSOC (reason 8) and the link down, `leaveTakes` after its reply - or nothing, without `saysItLeft`.
    // With nothing to leave it reports nothing.
    static inline bool                      saysItLeft{true};
    static inline std::chrono::milliseconds leaveTakes{0};
    // As the part does on some networks: a SET_SSID given while an association stands is taken, the chip gives its own
    // authentication up (AUTH, status 4) 2.8 s later, and completes by itself 0.9 s after that - unless the next
    // SET_SSID comes first, which begins the same again.
    static inline bool abortsOnAnAssociation{false};

    // ----- what the test reads
    static inline std::vector<Request> requests{};
    static inline std::vector<Frame>   sent{};
    static inline std::size_t          joinsSeen{0};
    static inline int badFrames{0};   // a host frame whose length and complement disagree

    struct Refusal {
        std::uint32_t command{};
        std::string   iovar{};
        std::int32_t  status{};
    };

    static inline std::vector<Refusal> refused{};   // every reply with a status other than 0

    // ----- the chip's state
    static inline std::deque<Bytes> toHost{};
    static inline std::uint8_t      sequence{0};
    static inline std::uint8_t      hostNext{0};
    static inline std::uint8_t      credit{1};
    static inline bool              interfaceUp{true};
    static inline bool              associated{false};   // a link reported up, and no end since
    static inline bool              attempting{false};   // a SET_SSID taken, and not left since

    struct Later {
        Clock::time_point at{};
        Event             event{};
    };

    static inline std::vector<Later> later{};   // what it has still to report, in the order given

    static void clear() {
        saysItLeft            = true;
        leaveTakes            = std::chrono::milliseconds{0};
        abortsOnAnAssociation = false;
        running               = false;
        creditWindow          = 8;
        joins.clear();
        replyStatus.clear();
        iovarStatus.clear();
        lostReplies.clear();
        silentJoins = 0;
        refused.clear();
        requests.clear();
        sent.clear();
        joinsSeen = 0;
        badFrames = 0;
        powerOn();
    }

    static void powerOn() {
        grantsCredit = true;
        silent       = false;
        powered      = true;
        beforeNextReply.clear();
        toHost.clear();
        sequence    = 0;
        hostNext    = 0;
        credit      = 1;
        interfaceUp = true;
        associated  = false;
        attempting  = false;
        later.clear();
    }

    static void reportAfter(std::chrono::milliseconds wait,
                            Event const&              event) {
        if(wait == std::chrono::milliseconds{0}) {
            report(event);
        } else {
            later.push_back({Clock::current + wait, event});
        }
    }

    // What is due by now. Called wherever the host looks for a frame.
    static void tick() {
        for(auto next = later.begin(); next != later.end();) {
            if(next->at > Clock::current) {
                ++next;
                continue;
            }
            auto const event = next->event;
            next             = later.erase(next);
            report(event);
        }
    }

    static void takeJoin() {
        bool const aborts = abortsOnAnAssociation && associated;
        attempting        = true;
        if(aborts) {
            later.clear();
            reportAfter(std::chrono::milliseconds{2800}, {.type = 3, .status = 4});
        }
        if(joins.empty()) { return; }
        for(auto const& event : joins[std::min(joinsSeen, joins.size() - 1)]) {
            reportAfter(event.after + std::chrono::milliseconds{aborts ? 3700 : 0}, event);
        }
        ++joinsSeen;
    }

    static void takeLeave() {
        bool const any = associated || attempting;
        associated     = false;
        attempting     = false;
        later.clear();
        if(!any || !saysItLeft) { return; }
        reportAfter(leaveTakes, {.type = 11, .reason = 8});
        reportAfter(leaveTakes, {.type = 16, .reason = 2});
    }

    // `bytes` octets of `v`, the least significant first or last.
    static void put(Bytes&        out,
                    std::uint32_t v,
                    std::size_t   bytes,
                    bool          littleEndian) {
        std::array<std::uint8_t, 4> octets{};
        for(std::size_t i = 0; i < bytes; ++i) {
            octets[i] = static_cast<std::uint8_t>(v >> (8 * (littleEndian ? i : bytes - 1 - i)));
        }
        std::copy_n(octets.begin(), bytes, std::back_inserter(out));
    }

    static void le16(Bytes&        out,
                     std::uint32_t v) {
        put(out, v, 2, true);
    }

    static void le32(Bytes&        out,
                     std::uint32_t v) {
        put(out, v, 4, true);
    }

    static void be16(Bytes&        out,
                     std::uint32_t v) {
        put(out, v, 2, false);
    }

    static void be32(Bytes&        out,
                     std::uint32_t v) {
        put(out, v, 4, false);
    }

    static std::uint32_t read32(std::span<std::uint8_t const> b,
                                std::size_t                   at) {
        return std::uint32_t{b[at]} | (std::uint32_t{b[at + 1]} << 8U)
             | (std::uint32_t{b[at + 2]} << 16U) | (std::uint32_t{b[at + 3]} << 24U);
    }

    static void queue(std::uint8_t channel,
                      Bytes const& body) {
        if(silent) { return; }
        if(grantsCredit) { credit = static_cast<std::uint8_t>(hostNext + creditWindow); }
        auto const size = static_cast<std::uint32_t>(12 + body.size());
        Bytes      frame;
        le16(frame, size);
        le16(frame, ~size & 0xffffU);
        frame.insert(frame.end(), {sequence, channel, 0, 12, 0, credit, 0, 0});
        ++sequence;
        frame.insert(frame.end(), body.begin(), body.end());
        toHost.push_back(std::move(frame));
    }

    static void report(Event const& event) {
        if(event.type == 16 && event.status == 0) { associated = (event.flags & 1U) != 0; }
        if(event.type == 6 || event.type == 11 || event.type == 12) { associated = false; }
        Bytes body(16, 0x02);   // the BDC header and the two MAC addresses, which nothing reads
        std::ranges::copy(std::array<std::uint8_t, 4>{0x20, 0, 0, 0}, body.begin());
        be16(body, 0x886c);
        be16(body, 0x8001);   // subtype
        be16(body, 0);        // length
        body.push_back(0);    // version
        body.insert(body.end(), {0x00, 0x10, 0x18});
        be16(body, 1);   // user subtype: the event message follows
        be16(body, 2);   // its version
        be16(body, event.flags);
        be32(body, event.type);
        be32(body, event.status);
        be32(body, event.reason);
        be32(body, 0);   // auth type
        be32(body, 0);   // length of the data behind
        body.insert(body.end(), event.address.begin(), event.address.end());
        body.insert(body.end(), 16, 0);   // interface name
        body.push_back(0);                // interface index
        body.push_back(0);                // bsscfg index
        queue(1, body);
    }

    // An Ethernet frame off the air.
    static void receive(std::span<std::byte const> ethernet,
                        std::uint8_t               interface = 0) {
        Bytes body{0x20, 0, interface, 0};
        std::ranges::transform(ethernet, std::back_inserter(body), [](std::byte b) {
            return std::to_integer<std::uint8_t>(b);
        });
        queue(2, body);
    }

    // The name of the iovar a GET_VAR or SET_VAR asks for, up to its terminating zero; empty for any other command.
    static std::string_view varName(Request const& request) {
        if(request.command != getVar && request.command != setVar) { return {}; }
        auto const end = std::ranges::find(request.data, std::uint8_t{0});
        return {reinterpret_cast<char const*>(request.data.data()),
                static_cast<std::size_t>(end - request.data.begin())};
    }

    // The status of the reply to `request` (replyStatus, iovarStatus, downOnly).
    static std::int32_t statusOf(Request const& request) {
        auto const name = varName(request);
        if(auto const byName = iovarStatus.find(name); !name.empty() && byName != iovarStatus.end())
        {
            return byName->second;
        }
        if(auto const byCommand = replyStatus.find(request.command); byCommand != replyStatus.end())
        {
            return byCommand->second;
        }
        if(request.command == setVar && interfaceUp
           && std::ranges::find(downOnly, name) != downOnly.end())
        {
            return bcmeNotDown;
        }
        return 0;
    }

    static Bytes answer(Request const& request) {
        Bytes out(request.data.size(), 0);
        if(request.command != getVar) { return out; }
        auto const name = varName(request);
        if(name == "cur_etheraddr") {
            constexpr std::array<std::uint8_t, 6> mac{0x02, 0, 0, 0, 0x43, 0x01};
            std::ranges::copy(mac, out.begin());
        }
        if(name == "bss") { out[0] = 1; }
        return out;
    }

    static void fromHost(std::span<std::uint8_t const> frame) {
        if(!running || silent) { return; }
        if(frame.size() < 12) {
            ++badFrames;
            return;
        }
        std::uint32_t const size = frame[0] | (std::uint32_t{frame[1]} << 8U);
        std::uint32_t const com  = frame[2] | (std::uint32_t{frame[3]} << 8U);
        if((size ^ com) != 0xffffU || size > frame.size()) {
            ++badFrames;
            return;
        }
        hostNext               = static_cast<std::uint8_t>(frame[4] + 1);
        std::size_t const at   = frame[7];
        auto const        body = frame.first(size).subspan(at);
        if((frame[5] & 0x0fU) == 2) {
            auto const skip = 4U + (std::size_t{body[3]} << 2U);
            auto const eth  = body.subspan(skip);
            sent.push_back({Clock::current, body[2], Bytes(eth.begin(), eth.end())});
            // Credit comes back with what the chip sends next; with nothing to send, in a frame that is its header.
            if(grantsCredit) { queue(2, {}); }
            return;
        }
        Request request{
          .at        = Clock::current,
          .command   = read32(body, 0),
          .interface = (read32(body, 8) >> 12U) & 0xfU,
          .set       = (read32(body, 8) & 2U) != 0,
          .data      = Bytes(body.begin() + 16, body.end()),
        };
        for(auto const& event : beforeNextReply) { report(event); }
        beforeNextReply.clear();
        auto const data   = answer(request);
        auto const status = statusOf(request);
        Bytes      reply;
        le32(reply, request.command);
        le32(reply, static_cast<std::uint32_t>(data.size()));
        le32(reply, read32(body, 8));
        le32(reply, static_cast<std::uint32_t>(status));
        reply.insert(reply.end(), data.begin(), data.end());
        if(auto lost = lostReplies.find(request.command);
           lost != lostReplies.end() && lost->second > 0)
        {
            --lost->second;
        } else {
            queue(0, reply);
        }
        if(status != 0) {
            refused.push_back({request.command, std::string{varName(request)}, status});
            requests.push_back(std::move(request));
            return;
        }
        if(request.command == up) { interfaceUp = true; }
        if(request.command == down) { interfaceUp = false; }
        if(request.command == setSsid && silentJoins > 0) {
            --silentJoins;
            silent = true;
        }
        if(request.command == setSsid) { takeJoin(); }
        if(request.command == leave) { takeLeave(); }
        requests.push_back(std::move(request));
    }
};

struct Chip {
    // ----- where the model keeps what the driver addresses ------------------------------------------------------
    static constexpr std::uint32_t testRegister  = 0x14;   // Table 6, md l.912
    static constexpr std::uint32_t f1ResponseLag = 0x1D;   // Table 6, md l.913
    static constexpr std::uint32_t f1RegisterBase
      = 0x10000;   // F1 addresses from here are registers, not memory
    static constexpr std::size_t f1MaxBytes = 64;   // Figure 12, md l.778

    static std::uint32_t resetControl(std::uint32_t coreBase) {
        return coreBase + C::wrapperOffset + C::aiResetctrl;
    }

    // ----- what the test sets ------------------------------------------------------------------------------------
    static inline bool clocksAvailable{true};   // false: chipClockCsr never shows ALP or HT
    // A backplane write that covers this address is refused by the bus (the transport returns false) this many times.
    static inline std::uint32_t failAddress{0};
    static inline int           failTimes{0};

    // ----- what the test reads -----------------------------------------------------------------------------------
    static inline bool powered{false};
    static inline int  powerUps{0};
    static inline std::vector<Clock::time_point>
      powerOffAt{};   // each time WL_REG_ON went low on a powered chip
    static inline std::vector<Clock::time_point> powerOnAt{};
    static inline std::vector<std::uint8_t>      ram = std::vector<std::uint8_t>(C::ramSize);
    static inline std::size_t                    ramBytesWritten{0};   // since the last power-up
    static inline std::size_t                    ramBytesWrittenInAll{0};
    static inline int                            refusedWrites{0};
    static inline int                            f1Oversize{0};   // F1 transfers over 64 bytes
    static inline int  unselectedTransfers{0};                    // a transfer with CS high
    static inline int  wlanTransfers{0};
    static inline bool selected{false};

    // ----- the chip's state ---------------------------------------------------------------------------------------
    static inline bool                                  wordMode32{false};
    static inline std::array<std::uint8_t, 0x20>        f0{};
    static inline std::array<std::uint8_t, 0x20>        f1{};
    static inline std::map<std::uint32_t, std::uint8_t> backplane{};   // everything outside RAM

    static void clear() {
        Firmware::clear();
        clocksAvailable = true;
        failAddress     = 0;
        failTimes       = 0;
        powered         = false;
        powerUps        = 0;
        powerOffAt.clear();
        powerOnAt.clear();
        ramBytesWrittenInAll = 0;
        refusedWrites = f1Oversize = unselectedTransfers = wlanTransfers = 0;
        selected                                                         = false;
        reset();
    }

    // WL_REG_ON: low resets the chip, high starts it.
    static void wlRegOn(bool high) {
        if(high && !powered) {
            powered = true;
            ++powerUps;
            powerOnAt.push_back(Clock::current);
            reset();
        } else if(!high && powered) {
            powered = false;
            powerOffAt.push_back(Clock::current);
        }
    }

    static void reset() {
        wordMode32        = false;
        f0                = {};
        f0[f1ResponseLag] = 4;
        f1                = {};
        backplane.clear();
        std::ranges::fill(ram, std::uint8_t{0});
        ramBytesWritten = 0;
        Firmware::powerOn();
        // Both cores held in reset, as the driver's coreInit expects of a chip that just powered up.
        backplane[resetControl(C::armCm3Base)]  = C::aircReset;
        backplane[resetControl(C::socsramBase)] = C::aircReset;
    }

    struct Command {
        bool          write;
        std::uint32_t function;
        std::uint32_t address;
        std::size_t   length;
    };

    static std::uint32_t le32(std::span<std::byte const> b) {
        return std::to_integer<std::uint32_t>(b[0]) | (std::to_integer<std::uint32_t>(b[1]) << 8U)
             | (std::to_integer<std::uint32_t>(b[2]) << 16U)
             | (std::to_integer<std::uint32_t>(b[3]) << 24U);
    }

    // In 16-bit word mode every 32-bit group of the driver's bytes carries its two halves swapped.
    static void unswap(std::span<std::uint8_t> bytes) {
        for(std::size_t i = 0; i + 4 <= bytes.size(); i += 4) {
            std::swap(bytes[i], bytes[i + 1]);
            std::swap(bytes[i + 2], bytes[i + 3]);
        }
    }

    static Command decode(std::span<std::byte const> four) {
        std::uint32_t word = le32(four);
        if(!wordMode32) { word = C::swap16x2(word); }
        std::size_t const length = word & 0x7ffU;
        return {(word >> 31U) != 0,
                (word >> 28U) & 3U,
                (word >> 11U) & 0x1ffffU,
                length == 0 ? 2048 : length};
    }

    static std::uint32_t window() {
        return (std::uint32_t{f1[0x0c]} << 24U) | (std::uint32_t{f1[0x0b]} << 16U)
             | (std::uint32_t{f1[0x0a]} << 8U);
    }

    static std::uint32_t backplaneAddress(std::uint32_t address) {
        return (window() & ~C::backplaneAddrMask) | (address & C::backplaneAddrMask);
    }

    static void store(std::uint32_t at,
                      std::uint8_t  value) {
        if(at < C::ramSize) {
            ram[at] = value;
            ++ramBytesWritten;
            ++ramBytesWrittenInAll;
        } else {
            backplane[at] = value;
        }
    }

    static std::uint8_t load(std::uint32_t at) {
        if(at < C::ramSize) { return ram[at]; }
        auto const it = backplane.find(at);
        return it == backplane.end() ? std::uint8_t{0} : it->second;
    }

    static std::uint8_t f1Register(std::uint32_t offset) {
        std::uint8_t value = offset < f1.size() ? f1[offset] : std::uint8_t{0};
        if(offset == std::to_underlying(C::F1Reg::chipClockCsr) - f1RegisterBase && clocksAvailable)
        {
            value |= C::alpAvail | C::htAvail;
        }
        return value;
    }

    static bool write(std::span<std::byte const> frame) {
        if(!selected) { ++unselectedTransfers; }
        if(frame.size() < 4 || !powered) {
            return true;
        }   // nothing answers; SPI has no acknowledge
        Command const             cmd = decode(frame.first(4));
        std::vector<std::uint8_t> data(cmd.length);
        auto const                given = std::min(cmd.length, frame.size() - 4);
        std::ranges::transform(frame.subspan(4, given), data.begin(), [](std::byte b) {
            return std::to_integer<std::uint8_t>(b);
        });
        if(!wordMode32) { unswap(data); }
        switch(cmd.function) {
        case 0:
            for(std::size_t i = 0; i < data.size() && cmd.address + i < f0.size(); ++i) {
                f0[cmd.address + i] = data[i];
            }
            if(cmd.address == 0 && (f0[0] & C::busWordLength32) != 0) { wordMode32 = true; }
            return true;
        case 1:
            if(cmd.length > f1MaxBytes) { ++f1Oversize; }
            if(cmd.address >= f1RegisterBase) {
                for(std::size_t i = 0; i < data.size(); ++i) {
                    auto const offset = cmd.address - f1RegisterBase + i;
                    if(offset < f1.size()) { f1[offset] = data[i]; }
                }
                // The frame at the head of F2's FIFO is given up.
                if(cmd.address == std::to_underlying(C::F1Reg::frameControl) && data[0] == 1
                   && !Firmware::toHost.empty())
                {
                    Firmware::toHost.pop_front();
                }
                return true;
            }
            {
                auto const at = backplaneAddress(cmd.address);
                if(failTimes > 0 && failAddress >= at && failAddress < at + data.size()) {
                    --failTimes;
                    ++refusedWrites;
                    return false;
                }
                for(std::size_t i = 0; i < data.size(); ++i) {
                    store(at + static_cast<std::uint32_t>(i), data[i]);
                }
            }
            return true;
        default:
            ++wlanTransfers;
            Firmware::fromHost(data);
            return true;
        }
    }

    // The registers the running firmware moves: the status word (F2 ready, a packet waiting and its length) and the
    // packet interrupt.
    static std::uint8_t f0Register(std::uint32_t at) {
        auto const statusAt    = std::to_underlying(C::GspiReg::status);
        auto const interruptAt = std::to_underlying(C::GspiReg::interrupt);
        if(Firmware::running) {
            if(at >= statusAt && at < statusAt + 4) {
                std::uint32_t word = Firmware::powered ? C::statusF2RxReady : 0;
                if(!Firmware::toHost.empty()) {
                    word |= C::statusF2PktAvail
                          | (static_cast<std::uint32_t>(Firmware::toHost.front().size())
                             << static_cast<unsigned>(C::statusF2PktLenPos));
                }
                return static_cast<std::uint8_t>(word >> (8 * (at - statusAt)));
            }
            if(at == interruptAt) {
                return Firmware::toHost.empty() ? std::uint8_t{0}
                                                : static_cast<std::uint8_t>(C::intF2PacketAvail);
            }
            if(at == interruptAt + 1) { return 0; }
        }
        return at < f0.size() ? f0[at] : std::uint8_t{0};
    }

    static bool transceive(std::span<std::byte const> tx,
                           std::span<std::byte>       rx) {
        if(!selected) { ++unselectedTransfers; }
        if(powered) { Firmware::tick(); }
        std::ranges::fill(rx, std::byte{0});
        if(tx.size() < 4 || !powered) { return true; }
        Command const             cmd = decode(tx.first(4));
        std::size_t const         lag = cmd.function == 1 ? f0[f1ResponseLag] : 0;
        std::vector<std::uint8_t> data(cmd.length);
        for(std::size_t i = 0; i < data.size(); ++i) {
            auto const at = cmd.address + static_cast<std::uint32_t>(i);
            switch(cmd.function) {
            case 0:
                data[i] = at >= testRegister && at < testRegister + 4
                          ? static_cast<std::uint8_t>(C::testPattern >> (8 * (at - testRegister)))
                          : f0Register(at);
                break;
            case 1:
                data[i] = at >= f1RegisterBase ? f1Register(at - f1RegisterBase)
                                               : load(backplaneAddress(at));
                break;
            default: break;
            }
        }
        if(cmd.function > 1) {
            ++wlanTransfers;
            if(Firmware::running && !Firmware::toHost.empty()) {
                auto const& frame = Firmware::toHost.front();
                std::copy_n(frame.begin(), std::min(frame.size(), data.size()), data.begin());
                Firmware::toHost.pop_front();
            }
        }
        if(!wordMode32) { unswap(data); }
        for(std::size_t i = 0; i < data.size() && lag + i < rx.size(); ++i) {
            rx[lag + i] = std::byte{data[i]};
        }
        return true;
    }
};

// The bus as Cyw43SpiLike states it. Each transfer takes its time at the PIO bus's ~41.67 MHz.
struct Spi {
    static inline int writes{0};
    static inline int transceives{0};

    static void clear() { writes = transceives = 0; }

    static bool write(std::span<std::byte const> data) {
        ++writes;
        spend(data.size());
        return Chip::write(data);
    }

    static bool transceive(std::span<std::byte const> tx,
                           std::span<std::byte>       rx) {
        ++transceives;
        spend(tx.size() + rx.size());
        return Chip::transceive(tx, rx);
    }

private:
    static void spend(std::size_t bytes) {
        Clock::advance(std::chrono::nanoseconds{static_cast<long>(bytes * 8 * 1'000'000 / 41'670)});
    }
};

struct ChipSelect {
    static void drive(bool high) { Chip::selected = !high; }

    static bool level() { return !Chip::selected; }
};

struct Power {
    static void drive(bool high) { Chip::wlRegOn(high); }

    static bool level() { return Chip::powered; }
};

// The host-wake line: high while the running firmware has a frame for the host.
struct HostWake {
    static void drive(bool) {}

    static bool level() {
        if(Chip::powered) { Firmware::tick(); }
        return Chip::powered && Firmware::running && !Firmware::toHost.empty();
    }
};

template<typename Pin>
struct Action {
    bool level;
};

template<typename Pin>
struct Read {};

template<typename Pin>
[[nodiscard]] constexpr Action<Pin> set(Pin) {
    return {true};
}

template<typename Pin>
[[nodiscard]] constexpr Action<Pin> clear(Pin) {
    return {false};
}

template<typename Pin>
[[nodiscard]] constexpr Read<Pin> read(Pin) {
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

}   // namespace Cyw43Test

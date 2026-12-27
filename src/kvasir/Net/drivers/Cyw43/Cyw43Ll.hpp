#pragma once
// CYW43439 low-level driver: backplane access, firmware/NVRAM/CLM download,
// SDPCM framing, CDC ioctls/iovars, BDC data path and async events.
//
// This is our own implementation of the WHD/SDPCM host protocol, written
// against the CYW43439 datasheet and the observable behaviour of the
// reference implementations. It deliberately supports only what we need:
// STA mode, WPA2-PSK (or open) join, one interface.
//
// All methods are blocking but bounded (microseconds..milliseconds on the
// happy path, hard timeouts otherwise). Sequencing/waiting between the
// larger steps is the job of the owner (Cyw43Raw), which runs a
// non-blocking state machine from its poll().
//
// The bus is a template parameter with two static calls, `write(tx)` and
// `transceive(tx, rx)` (both bool); chip select is a manually driven pin,
// exactly like W5500Raw. Where the radio's pins cannot reach the SPI
// peripheral the bus is the PIO-based PioSpi (Cyw43PioSpi.hpp); on a board
// with proper SPI wiring a queued master through QueuedSpi
// (Cyw43QueuedSpi.hpp).

#include "kvasir/Devices/Log.hpp"
#include "kvasir/Net/FunctionRef.hpp"
#include "kvasir/Net/Hot.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <chrono>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <ranges>
#include <span>
#include <string_view>
#include <utility>

namespace Kvasir { namespace CYW43 {

    // ---- little-endian wire access (fields are unaligned) -----------------
    //
    // The bus headers are little-endian, unlike everything on the network side.
    // Both forms below assemble the value a byte at a time - see
    // Net/Endian.hpp, which does the same for the big-endian side - so there is
    // no memcpy, no alignment assumption, and the width comes from the type.
    template<std::unsigned_integral T>
    [[nodiscard]] T loadLe(std::uint8_t const* p) {
        T value{};
        for(std::size_t index = sizeof(T); index-- > 0;) {
            value = static_cast<T>((value << 8) | p[index]);
        }
        return value;
    }

    template<std::unsigned_integral T>
    void storeLe(std::uint8_t* p,
                 T             value) {
        for(std::size_t index = 0; index < sizeof(T); ++index) {
            p[index] = static_cast<std::uint8_t>(value & 0xff);
            value    = static_cast<T>(value >> 8);
        }
    }

    template<std::unsigned_integral T>
    T loadBe(std::uint8_t const* p) {
        return std::byteswap(loadLe<T>(p));
    }

    // swap bytes within each 16-bit half (the chip boots in 16-bit word mode)
    constexpr std::uint32_t swap16x2(std::uint32_t v) {
        return ((v & 0xff00ff00U) >> 8) | ((v & 0x00ff00ffU) << 8);
    }

    // ---- gSPI address spaces ----------------------------------------------
    enum class Func : std::uint32_t { bus = 0, backplane = 1, wlan = 2 };

    // gSPI core registers (Func::bus)
    enum class GspiReg : std::uint32_t {
        busControl      = 0x0000,   // 32-bit config word (regs 0x00..0x03)
        interrupt       = 0x0004,   // 16-bit
        interruptEnable = 0x0006,   // 16-bit
        status          = 0x0008,   // 32-bit
        test            = 0x0014,   // reads TestPattern
        respDelayF1     = 0x001D,   // 8-bit
        brcmCardCap     = 0x00F0,   // 8-bit
    };

    // F1 (backplane function) direct registers
    enum class F1Reg : std::uint32_t {
        f2Watermark       = 0x10008,
        backplaneAddrLow  = 0x1000a,
        backplaneAddrMid  = 0x1000b,
        backplaneAddrHigh = 0x1000c,
        frameControl      = 0x1000d,
        chipClockCsr      = 0x1000e,
        pullUp            = 0x1000f,
        wakeupCtrl        = 0x1001e,
        sleepCsr          = 0x1001f,
    };

    template<typename R>
    concept RegisterAddress
      = std::same_as<R, GspiReg> || std::same_as<R, F1Reg> || std::same_as<R, std::uint32_t>;

    // A frame buffer with reserve space around the payload (e.g. the net
    // stack's Packet): link headers are prepended in place and the bus write
    // runs straight from the buffer, so a frame is never copied on its way
    // to the wire.
    template<typename B>
    concept HeadroomBuffer = requires(B b, std::size_t n) {
        { b.data() } -> std::convertible_to<std::span<std::byte>>;
        { b.headroom() } -> std::convertible_to<std::size_t>;
        { b.tailroom() } -> std::convertible_to<std::size_t>;
        { b.prepend(n) } -> std::convertible_to<bool>;
        { b.append(n) } -> std::convertible_to<bool>;
        b.remove_prefix(n);
        b.shrink(n);
    };

    constexpr std::uint32_t rawAddr(RegisterAddress auto r) {
        if constexpr(std::is_enum_v<decltype(r)>) {
            return std::to_underlying(r);
        } else {
            return r;
        }
    }

    // WLC ioctl commands
    enum class Wlc : std::uint32_t {
        up         = 2,
        down       = 3,
        setInfra   = 20,
        setAuth    = 22,
        setSsid    = 26,
        setChannel = 30,
        disassoc   = 52,
        setAntdiv  = 64,
        setDtim    = 78,
        setPm      = 86,
        setGmode   = 110,
        setWsec    = 134,
        setBand    = 142,
        setWpaAuth = 165,
        getVar     = 262,
        setVar     = 263,
        setWsecPmk = 268,
    };

    enum class IoctlKind : std::uint32_t { get = 0, set = 2 };

    // The fixed part of an async event message, after the 802.3/Broadcom
    // preamble the event parser already skips. `itf` lives at offset 46, so
    // anything a specific event carries begins here.
    inline constexpr std::size_t eventHeaderSize = 48;

    // async events (the firmware's WLC_E_* numbers; the manufacturer's host driver lists them all with a line
    // each: Infineon wifi-host-driver, whd_events_int.h). A station that roams says so in three of them
    // (Cyw43Roam.hpp): 32 "before attempting to roam", 9 "802.11 REASSOC request" - with status 0 the station is
    // with another access point -, 125 "to report change in BSSID while roaming".
    enum class Event : std::uint32_t {
        setSsid     = 0,
        join        = 1,
        auth        = 3,
        deauth      = 5,
        deauthInd   = 6,
        reassoc     = 9,
        disassoc    = 11,
        disassocInd = 12,
        link        = 16,
        prune       = 23,
        roamPrep    = 32,
        pskSup      = 46,
        icvError    = 49,
        // The one event whose PAYLOAD is the message: every other event here
        // is fully described by status/reason, while an escan result carries a
        // BSS description after the 48-byte event header. That is why EventMsg
        // grew a `data` span - see parseSdpcm's event case.
        escanResult = 69,
        bssid       = 125,
    };

    // ---- chip constants (CYW43439) ----------------------------------------
    inline constexpr std::uint32_t testPattern = 0xFEEDBEAD;
    inline constexpr std::uint32_t ramSize     = 512 * 1024;

    inline constexpr std::uint32_t chipcommonBase = 0x18000000;
    inline constexpr std::uint32_t sdioBase       = 0x18002000;
    inline constexpr std::uint32_t armCm3Base     = 0x18003000;
    inline constexpr std::uint32_t socsramBase    = 0x18004000;
    inline constexpr std::uint32_t wrapperOffset  = 0x100000;

    inline constexpr std::uint32_t backplaneAddrMask = 0x7fff;
    inline constexpr std::uint32_t access4BFlag      = 0x08000;

    // GspiReg::busControl bits (byte 0)
    inline constexpr std::uint32_t busWordLength32 = 0x01;
    inline constexpr std::uint32_t busEndianBig    = 0x02;
    inline constexpr std::uint32_t busHighSpeed    = 0x10;
    inline constexpr std::uint32_t busIntPolHigh   = 0x20;
    inline constexpr std::uint32_t busWakeUp       = 0x80;

    // GspiReg::interrupt bits
    inline constexpr std::uint16_t intDataUnavailable = 0x0001;
    inline constexpr std::uint16_t intF2F3FifoRdUnder = 0x0002;
    inline constexpr std::uint16_t intF2F3FifoWrOver  = 0x0004;
    inline constexpr std::uint16_t intCommandError    = 0x0008;
    inline constexpr std::uint16_t intDataError       = 0x0010;
    inline constexpr std::uint16_t intF2PacketAvail   = 0x0020;
    inline constexpr std::uint16_t intF1Overflow      = 0x0080;

    // GspiReg::status bits
    inline constexpr std::uint32_t statusF2RxReady    = 0x00000020;
    inline constexpr std::uint32_t statusF2PktAvail   = 0x00000100;
    inline constexpr std::uint32_t statusF2PktLenMask = 0x000FFE00;
    inline constexpr int           statusF2PktLenPos  = 9;

    // F1Reg::chipClockCsr bits
    inline constexpr std::uint8_t alpAvailReq = 0x08;
    inline constexpr std::uint8_t alpAvail    = 0x40;
    inline constexpr std::uint8_t htAvail     = 0x80;
    inline constexpr std::uint8_t forceHt     = 0x02;

    // F1Reg::sleepCsr bits
    inline constexpr std::uint8_t keepSdioOn = 0x01;
    inline constexpr std::uint8_t deviceOn   = 0x02;

    // F1Reg::wakeupCtrl bits
    inline constexpr std::uint8_t wakeTillHtAvail = 0x02;

    // backplane registers (behind the window)
    inline constexpr std::uint32_t sdioIntHostMask = sdioBase + 0x24;
    inline constexpr std::uint32_t socsramBankxIdx = socsramBase + 0x10;
    inline constexpr std::uint32_t socsramBankxPda = socsramBase + 0x44;
    inline constexpr std::uint32_t iHmbSwMask      = 0x000000f0;

    // AI (wrapper) core control
    inline constexpr std::uint32_t aiIoctrl    = 0x408;
    inline constexpr std::uint32_t aiResetctrl = 0x800;
    inline constexpr std::uint8_t  sicfFgc     = 0x02;
    inline constexpr std::uint8_t  sicfClockEn = 0x01;
    inline constexpr std::uint8_t  aircReset   = 0x01;

    inline constexpr std::uint8_t spiF2Watermark = 32;

    inline constexpr std::uint32_t wpaAuthPskWpa2 = 0x80;

    // ---- gSPI command word (mirrors the W5500 Header idiom) ---------------
    struct Command {
        enum class Dir { read, write };

        std::uint32_t word;

        constexpr Command(Dir           dir,
                          Func          fn,
                          std::uint32_t addr,
                          std::uint32_t size)
          : word{(dir == Dir::write ? 1U << 31 : 0U) | (1U << 30) /*address increment*/
                 | (std::to_underlying(fn) << 28) | ((addr & 0x1ffffU) << 11) | (size & 0x7ffU)} {}

        // the chip boots in 16-bit word mode: both halves byte-swapped
        [[nodiscard]] constexpr std::uint32_t swapped() const { return swap16x2(word); }

        std::uint8_t* write(std::uint8_t* p) const {
            storeLe(p, word);
            return p + 4;
        }

        std::uint8_t* writeSwapped(std::uint8_t* p) const {
            storeLe(p, swapped());
            return p + 4;
        }
    };

    // ---- SDPCM / CDC / BDC headers (serializer structs) -------------------
    struct SdpcmHeader {
        static constexpr std::size_t size = 12;

        std::uint16_t frameSize;
        std::uint8_t  sequence;
        std::uint8_t  channel;
        std::uint8_t  headerLength;

        std::uint8_t* write(std::uint8_t* p) const {
            storeLe(p, frameSize);
            storeLe(p + 2, static_cast<std::uint16_t>(~frameSize));
            p[4]  = sequence;
            p[5]  = channel;
            p[6]  = 0;   // next length
            p[7]  = headerLength;
            p[8]  = 0;   // flow control
            p[9]  = 0;   // credit
            p[10] = 0;
            p[11] = 0;
            return p + size;
        }
    };

    struct CdcHeader {
        static constexpr std::size_t size = 16;

        Wlc           cmd;
        std::uint16_t len;
        std::uint32_t flags;

        std::uint8_t* write(std::uint8_t* p) const {
            storeLe(p, std::to_underlying(cmd));
            storeLe(p + 4, static_cast<std::uint32_t>(len));
            storeLe(p + 8, flags);
            storeLe(p + 12, std::uint32_t{0});   // status
            return p + size;
        }
    };

    struct BdcHeader {
        static constexpr std::size_t size = 4;

        std::uint8_t itf;

        std::uint8_t* write(std::uint8_t* p) const {
            p[0] = 0x20;   // BDC version 2
            p[1] = 0;      // priority
            p[2] = itf;
            p[3] = 0;   // data offset
            return p + size;
        }
    };

    struct EventMsg {
        Event         type;
        std::uint32_t status;
        std::uint32_t reason;
        std::uint16_t flags;
        std::uint8_t  itf;
        // The message's `addr` ("Station address (if applicable)", struct whd_event_msg in the same header): whom
        // the event is about - for a station's association events, its access point.
        std::array<std::uint8_t, 6> address{};
        // Whatever follows the event header, for the events that carry one.
        // It BORROWS the receive buffer, so it is valid only for the duration
        // of the dispatch call - a handler that wants to keep anything must
        // copy it out. Empty for every event that is just status and reason.
        std::span<std::uint8_t const> data{};
    };

    struct RxPacket {
        enum class Kind { none, control, event, data };

        Kind                    kind{Kind::none};
        std::uint8_t            itf{};
        std::span<std::uint8_t> payload{};
        EventMsg                event{};
    };

    // A backplane read needs dummy response-delay bytes between the command
    // and the data so the chip has time to fetch it.
    //
    // NOTE this is a TIME budget expressed in BITS: 16 bytes is ~3.4 us at
    // 37.5 MHz but only ~3.1 us at 41.67 and ~2.6 us at 50 - raising the bus
    // rate silently shrinks the time the chip gets. It is programmed into the
    // chip as respDelayF1 (Cyw43Raw), so the two must stay consistent. If
    // backplane reads misbehave at bus rates above the validated 37.5 MHz,
    // this is the FIRST suspect - try 18 before anything else.
    inline constexpr std::size_t backplaneReadPad = 16;
    // Backplane transfers must stay within a 64-byte block.
    inline constexpr std::size_t backplaneMaxBlock = 64;

    template<typename Clock, typename Spi, typename Cs, typename Irq>
    struct Ll {
        // One contiguous transfer buffer: [16 pad][4 command][2048 payload].
        // The command phase transmits from the middle; a read with response
        // delay receives pad+data so the data lands exactly at payload().
        static constexpr std::size_t headerRoom  = backplaneReadPad + 4;
        static constexpr std::size_t payloadSize = 2048;

        alignas(4) std::array<std::uint8_t,
                              headerRoom + payloadSize> raw{};

        // Separate small buffer for single-register transfers: register access
        // (backplane window, F2-ready polls, ...) must never clobber a frame
        // that is being built or parsed in the payload area.
        alignas(4) std::array<std::uint8_t,
                              backplaneReadPad + 8> regRaw{};

        std::uint8_t* cmdPtr(std::size_t pad) { return raw.data() + (backplaneReadPad - pad); }

        std::uint8_t* payload() { return raw.data() + headerRoom; }

        // ---- bus glue -------------------------------------------------------
        // manually driven chip select framing one logical bus transaction
        struct [[nodiscard]] ChipSelect {
            ChipSelect() { apply(clear(Cs{})); }

            ~ChipSelect() {
                apply(set(Cs{}));
                Clock::template delay<std::chrono::nanoseconds, 100>();
            }

            ChipSelect(ChipSelect const&)            = delete;
            ChipSelect& operator=(ChipSelect const&) = delete;
        };

        [[NET_HOT]] static bool spiWrite(std::span<std::uint8_t const> data) {
            return Spi::write(std::as_bytes(data));
        }

        // Command + response as one bus transaction (one gapless run on the PIO bus).
        [[NET_HOT]] static bool spiTransceive(std::span<std::uint8_t const> tx,
                                              std::span<std::uint8_t>       rx) {
            return Spi::transceive(std::as_bytes(tx), std::as_writable_bytes(rx));
        }

        static bool irqAsserted() {
            // with CS high the (active high) IRQ line signals pending work
            return get<0>(apply(read(Irq{})));
        }

        std::uint32_t window{0};
        std::uint8_t  txSeq{0};
        std::uint8_t  txCredit{1};   // an immediate stall otherwise
        std::uint8_t  flowControl{0};
        std::uint16_t reqIoctlId{0};
        // Lowest id that may answer the ioctl currently in flight.
        //
        // `sendIoctl` burns an id per ATTEMPT, and `doIoctl` retries it while
        // the chip withholds bus credit - so one logical ioctl can occupy a
        // whole run of ids. If the chip then answers an earlier attempt (it
        // had the request all along; only our send reported failure), the
        // reply carries an older id, `parseSdpcm` used to reject it as a
        // mismatch, and `ioctlWait` sat out its full 500 ms for a reply it had
        // already been handed. Observed twice in ~3 h of load, both times with
        // the id exactly 0x100 low and the reply otherwise perfectly good.
        // Accepting the whole window this ioctl used costs nothing and keeps
        // the check just as tight against a genuinely stale reply.
        std::uint16_t ioctlIdFirst{0};
        // The id of an ioctl nobody waits for (postIovar): its reply, whenever it comes, ends here.
        std::optional<std::uint16_t> postedId{};
        typename Clock::time_point   postedAt{};
        bool                         postedLate{};   // its time ran out once
        // Name of the iovar currently in flight, for the error path only.
        std::array<char, 32> lastVar{};
        // The command of the ioctl in flight (its number), so a timeout says which one it was.
        std::uint32_t lastCmd{};
        bool          busUp{false};
        bool          hadPacket{false};

        // where ioctl/iovar payloads live inside the payload area
        static constexpr std::size_t ioctlData = SdpcmHeader::size + CdcHeader::size;
        // where an outgoing ethernet frame lives inside the payload area
        static constexpr std::size_t ethData = SdpcmHeader::size + 2 + BdcHeader::size;

        std::uint8_t* ioctlBuffer() { return payload() + ioctlData; }

        // The same buffers as spans, so a caller that knows how much it is
        // writing cannot write more. The pointer forms above remain for the
        // step-by-step header building, which walks a cursor.
        [[nodiscard]] std::span<std::uint8_t> payloadBytes(std::size_t size) {
            return std::span<std::uint8_t>{raw}.subspan(headerRoom, size);
        }

        [[nodiscard]] std::span<std::uint8_t> ioctlBytes(std::size_t size) {
            return std::span<std::uint8_t>{raw}.subspan(headerRoom + ioctlData, size);
        }

        void resetState() {
            window       = 0;
            txSeq        = 0;
            txCredit     = 1;
            flowControl  = 0;
            reqIoctlId   = 0;
            ioctlIdFirst = 0;
            postedId.reset();
            busUp       = false;
            hadPacket   = false;
            unanswered_ = 0;
            heard_      = false;
        }

        // ================= does the chip still say anything? ===============
        // SPI has no acknowledge: a chip whose supply dipped, or whose firmware died, takes whatever it is given and
        // never says another word. Every frame it sends says it is there (pollPacket). An ioctl it was sent and did
        // not answer in the time a reply has is evidence against it: once may be a lost reply, and a chip that lost
        // one answers the next; `silentAfter` times in a row, no frame of any kind in between, and it is `silent`.
        // Then no ioctl is sent or waited for any more - each would hold the caller up for another half second -
        // until the driver has restarted the chip (Cyw43Raw::watchChip; resetState).
        static constexpr std::uint8_t silentAfter = 2;

        std::uint8_t unanswered_{0};
        bool         heard_{false};   // a frame came since the driver looked last

        [[nodiscard]] bool silent() const { return unanswered_ >= silentAfter; }

        // Failure tallies the layer above folds into its Health block. Kept
        // here because this is where the failures are actually observed - the
        // driver only ever sees a `false` return, which loses the distinction
        // between "the bus did not answer" and "the chip said no".
        std::uint32_t busFailures_{};      // a transfer did not complete
        std::uint32_t busTimeouts_{};      // a bounded wait expired
        std::uint32_t ioctlFailures_{};    // the chip answered, with an error
        std::uint32_t ioctlTimeouts_{};    // an ioctl round trip never answered
        std::uint32_t ioctlIdStale_{};     // a reply arrived for no ioctl we have
        std::uint32_t sdpcmBadHeader_{};   // an SDPCM header length that cannot be right
        // on the event channel, and no event: see parseSdpcm
        std::uint32_t eventlessFrames_{};
        // Status carried by the reply to the ioctl in flight. `doIoctl` used
        // to return true whenever a reply ARRIVED, so "the chip said no" and
        // "the chip said yes" were the same answer to every caller - which is
        // why three iovars could be rejected on every boot while
        // `applyIovars`' rejection path never once fired.
        std::uint32_t lastIoctlStatus_{};
        std::uint32_t rxDrops_{};       // an inbound frame could not be taken
        std::uint32_t rxAborts_{};      // the F2 FIFO had to be flushed
        std::uint32_t ksoFailures_{};   // the chip never acknowledged wake

        // ================= gSPI register access ============================
        // Boot mode: the chip starts in 16-bit little-endian word mode.
        std::uint32_t readTestRegSwap() {
            std::uint8_t* p = regRaw.data();
            Command{Command::Dir::read, Func::bus, rawAddr(GspiReg::test), 4}.writeSwapped(p);
            ChipSelect const sel{};
            if(!spiTransceive({p, 4}, {p + 4, 4})) { return 0; }
            return swap16x2(loadLe<std::uint32_t>(p + 4));
        }

        bool writeRegSwap(GspiReg       reg,
                          std::uint32_t val) {
            std::uint8_t* p = regRaw.data();
            auto* pos = Command{Command::Dir::write, Func::bus, rawAddr(reg), 4}.writeSwapped(p);
            storeLe(pos, swap16x2(val));
            ChipSelect const sel{};
            return spiWrite({p, 8});
        }

        // 32-bit mode register access, sized by the value type.
        //
        // A failed transfer returns all-ones for the many call sites that
        // just want a value - but it is COUNTED, and
        // `readRegChecked` exists for the gates that must tell "the bus is
        // dead" apart from "every bit is set". That distinction matters: every
        // bring-up readiness check is of the form `value & SomeBit`, and
        // all-ones satisfies all of them, so a bus that died after the test
        // pattern walked the entire init sequence reporting success and the
        // first real symptom was a join that never produced events.
        template<std::unsigned_integral T>
        T readReg(Func                 fn,
                  RegisterAddress auto reg) {
            std::size_t const pad = fn == Func::backplane ? backplaneReadPad : 0;
            std::uint8_t*     p   = regRaw.data();
            if(!busRead(fn, rawAddr(reg), sizeof(T), p, {p + 4, pad + 4})) {
                ++busFailures_;
                return static_cast<T>(~T{0});
            }
            return loadLe<T>(p + 4 + pad);
        }

        // The same read, but the caller can see whether the bus answered.
        template<std::unsigned_integral T>
        std::optional<T> readRegChecked(Func                 fn,
                                        RegisterAddress auto reg) {
            std::size_t const pad = fn == Func::backplane ? backplaneReadPad : 0;
            std::uint8_t*     p   = regRaw.data();
            if(!busRead(fn, rawAddr(reg), sizeof(T), p, {p + 4, pad + 4})) {
                ++busFailures_;
                return std::nullopt;
            }
            return loadLe<T>(p + 4 + pad);
        }

        template<std::unsigned_integral T>
        bool writeReg(Func                 fn,
                      RegisterAddress auto reg,
                      T                    val) {
            std::uint8_t* p   = regRaw.data();
            auto*         pos = Command{Command::Dir::write, fn, rawAddr(reg), sizeof(T)}.write(p);
            storeLe(pos, static_cast<std::uint32_t>(val));
            ChipSelect const sel{};
            return spiWrite({p, 8});
        }

        // One bus read transaction: command out of cmd, response into rx.
        bool busRead(Func                    fn,
                     std::uint32_t           addr,
                     std::size_t             len,
                     std::uint8_t*           cmd,
                     std::span<std::uint8_t> rx) {
            Command{Command::Dir::read, fn, addr, static_cast<std::uint32_t>(len)}.write(cmd);
            ChipSelect const sel{};
            return spiTransceive({cmd, 4}, rx);
        }

        // Bulk read into the payload area. Returns a span of the data. The
        // response lands behind the command in the same buffer; the command
        // words hit the bus before the first response byte arrives, so the
        // overlap is harmless.
        std::span<std::uint8_t> readBytes(Func          fn,
                                          std::uint32_t addr,
                                          std::size_t   len) {
            std::size_t const pad     = fn == Func::backplane ? backplaneReadPad : 0;
            std::size_t const aligned = (len + 3) & ~std::size_t{3};
            if(!busRead(fn, addr, len, cmdPtr(0), {payload() - pad, pad + aligned})) { return {}; }
            return {payload(), len};
        }

        // Bulk read into an external 4-aligned buffer (functions without a
        // response delay only, i.e. WLAN). Lets the driver land a bus frame
        // directly in a pool packet.
        std::span<std::uint8_t> readBytesInto(Func                    fn,
                                              std::uint32_t           addr,
                                              std::size_t             len,
                                              std::span<std::uint8_t> dest) {
            std::size_t const aligned = (len + 3) & ~std::size_t{3};
            if(aligned > dest.size()) { return {}; }
            if(!busRead(fn, addr, len, regRaw.data(), dest.first(aligned))) { return {}; }
            return dest.first(len);
        }

        // The chip's F2 (WLAN) FIFO must signal ready before a data write.
        [[NET_HOT]] bool f2Ready() {
            for(int i = 0; i < 1000; ++i) {
                if(readReg<std::uint32_t>(Func::bus, GspiReg::status) & statusF2RxReady) {
                    return true;
                }
            }
            UC_LOG_W("cyw43: F2 not ready");
            return false;
        }

        // Bulk write of payload()[0..len).
        bool writeBytes(Func          fn,
                        std::uint32_t addr,
                        std::size_t   len) {
            std::size_t const aligned = (len + 3) & ~std::size_t{3};
            if(fn == Func::wlan && !f2Ready()) { return false; }
            std::uint8_t* p = cmdPtr(0);
            Command{Command::Dir::write, fn, addr, static_cast<std::uint32_t>(len)}.write(p);
            ChipSelect const sel{};
            return spiWrite({p, 4 + aligned});
        }

        // ================= backplane window ================================
        void setWindow(std::uint32_t addr) {
            addr &= ~backplaneAddrMask;
            if(addr == window) { return; }
            if((addr & 0xff000000) != (window & 0xff000000)) {
                writeReg<std::uint8_t>(Func::backplane,
                                       F1Reg::backplaneAddrHigh,
                                       static_cast<std::uint8_t>(addr >> 24));
            }
            if((addr & 0x00ff0000) != (window & 0x00ff0000)) {
                writeReg<std::uint8_t>(Func::backplane,
                                       F1Reg::backplaneAddrMid,
                                       static_cast<std::uint8_t>(addr >> 16));
            }
            if((addr & 0x0000ff00) != (window & 0x0000ff00)) {
                writeReg<std::uint8_t>(Func::backplane,
                                       F1Reg::backplaneAddrLow,
                                       static_cast<std::uint8_t>(addr >> 8));
            }
            window = addr;
        }

        template<std::unsigned_integral T>
        T readBackplane(std::uint32_t addr) {
            setWindow(addr);
            auto const v = readReg<T>(Func::backplane, (addr & backplaneAddrMask) | access4BFlag);
            setWindow(chipcommonBase);
            return v;
        }

        template<std::unsigned_integral T>
        void writeBackplane(std::uint32_t addr,
                            T             val) {
            setWindow(addr);
            writeReg<T>(Func::backplane, (addr & backplaneAddrMask) | access4BFlag, val);
            setWindow(chipcommonBase);
        }

        // Copy a block of a resource (firmware/NVRAM) into chip RAM. len must
        // fit within one 64-byte backplane block.
        bool downloadBlock(std::uint32_t                 dest,
                           std::span<std::uint8_t const> block) {
            setWindow(dest);
            std::ranges::copy(block, payloadBytes(block.size()).begin());
            return writeBytes(Func::backplane,
                              (dest & backplaneAddrMask) | access4BFlag,
                              block.size());
        }

        // ================= core control ====================================
        enum class Core { arm, socsram };

        static constexpr std::uint32_t coreBase(Core core) {
            return (core == Core::arm ? armCm3Base : socsramBase) + wrapperOffset;
        }

        bool disableCore(Core core) {
            auto const base = coreBase(core);
            readBackplane<std::uint8_t>(base + aiResetctrl);
            auto const r = readBackplane<std::uint8_t>(base + aiResetctrl);
            if(r & aircReset) { return true; }
            UC_LOG_W("cyw43: core not in reset");
            return false;
        }

        void resetCore(Core core) {
            disableCore(core);
            auto const base = coreBase(core);
            writeBackplane<std::uint8_t>(base + aiIoctrl, sicfFgc | sicfClockEn);
            readBackplane<std::uint8_t>(base + aiIoctrl);
            writeBackplane<std::uint8_t>(base + aiResetctrl, 0);
            delay(std::chrono::milliseconds{1});
            writeBackplane<std::uint8_t>(base + aiIoctrl, sicfClockEn);
            readBackplane<std::uint8_t>(base + aiIoctrl);
            delay(std::chrono::milliseconds{1});
        }

        bool coreIsUp(Core core) {
            auto const base = coreBase(core);
            if((readBackplane<std::uint8_t>(base + aiIoctrl) & (sicfFgc | sicfClockEn))
               != sicfClockEn)
            {
                return false;
            }
            return (readBackplane<std::uint8_t>(base + aiResetctrl) & aircReset) == 0;
        }

        // ================= KSO / bus wake ==================================
        // Returns whether the chip actually acknowledged. It used to return
        // void, and `ensureAwake` set `busUp = true` regardless - so a chip
        // that never woke was recorded as awake, the bus was never re-woken,
        // and every later transfer talked to a sleeping radio.
        [[nodiscard]] bool ksoSet(bool on) {
            std::uint8_t const w = on ? keepSdioOn : 0;
            writeReg<std::uint8_t>(Func::backplane, F1Reg::sleepCsr, w);
            writeReg<std::uint8_t>(Func::backplane, F1Reg::sleepCsr, w);
            std::uint8_t const compare = on ? (keepSdioOn | deviceOn) : 0;
            std::uint8_t const mask    = on ? compare : keepSdioOn;
            for(int i = 0; i < ksoAttempts; ++i) {
                auto const r = readReg<std::uint8_t>(Func::backplane, F1Reg::sleepCsr);
                if(r != 0xff && (r & mask) == compare) { return true; }
                delay(std::chrono::milliseconds{1});
                writeReg<std::uint8_t>(Func::backplane, F1Reg::sleepCsr, w);
            }
            ++ksoFailures_;
            UC_LOG_W("cyw43: kso set {} failed", on);
            return false;
        }

        // 64 ms of blocking spin was the old worst case inside a single
        // poll(); 24 is still far beyond the handful of milliseconds the chip
        // needs and keeps the main loop responsive.
        static constexpr int ksoAttempts = 24;

        bool ensureAwake() {
            if(!busUp) {
                if(!ksoSet(true)) { return false; }
                busUp = true;
            }
            return true;
        }

        // ================= SDPCM ===========================================
        // Payload area beyond the headers is prepared by the callers below;
        // this writes the SDPCM header and pushes the whole frame.
        bool sdpcmSend(std::uint8_t channel,
                       std::size_t  len) {
            // A chip that will not wake cannot be sent to; saying so lets the
            // caller's stall deadline run instead of silently succeeding.
            if(!ensureAwake()) { return false; }
            if(!haveTxCredit()) { return false; }   // caller retries
            std::size_t const size = SdpcmHeader::size + len;
            SdpcmHeader{
              .frameSize    = static_cast<std::uint16_t>(size),
              .sequence     = txSeq,
              .channel      = channel,
              .headerLength = static_cast<std::uint8_t>(SdpcmHeader::size + (channel == 2 ? 2 : 0)),
            }
              .write(payload());
            ++txSeq;
            return writeBytes(Func::wlan, 0, (size + 3) & ~std::size_t{3});
        }

        bool haveTxCredit() { return flowControl == 0 && txCredit != txSeq; }

        // Space a frame buffer must reserve in front of the ethernet frame:
        // gSPI command + SDPCM header + software-header pad + BDC header.
        static constexpr std::size_t txHeadroom = 4 + SdpcmHeader::size + 2 + BdcHeader::size;

        // Send one ethernet frame on the data channel, zero-copy: all bus
        // headers are built in the frame's own headroom and the transfer runs
        // straight from its buffer. On failure the frame window is restored
        // so the caller can retry the very same buffer later.
        [[NET_HOT]] bool sendEthernet(std::uint8_t         itf,
                                      HeadroomBuffer auto& frame) {
            if(!ensureAwake()) { return false; }
            if(!haveTxCredit()) { return false; }
            std::size_t const ethLen   = frame.data().size();
            std::size_t const sdpcmLen = SdpcmHeader::size + 2 + BdcHeader::size + ethLen;
            std::size_t const busLen   = (sdpcmLen + 3) & ~std::size_t{3};
            if(frame.headroom() < txHeadroom || frame.tailroom() < busLen - sdpcmLen
               || busLen > payloadSize)
            {
                return false;
            }
            if(!f2Ready()) { return false; }
            if(!frame.append(busLen - sdpcmLen) || !frame.prepend(txHeadroom)) { return false; }

            auto* p = reinterpret_cast<std::uint8_t*>(frame.data().data());
            auto* pos
              = Command{Command::Dir::write, Func::wlan, 0, static_cast<std::uint32_t>(busLen)}
                  .write(p);
            pos = SdpcmHeader{
              .frameSize    = static_cast<std::uint16_t>(sdpcmLen),
              .sequence     = txSeq,
              .channel      = 2,
              .headerLength = SdpcmHeader::size + 2,
            }
                    .write(pos);
            pos[0] = 0;   // software-header pad
            pos[1] = 0;
            BdcHeader{.itf = itf}.write(pos + 2);

            ChipSelect const sel{};
            if(!spiWrite({p, 4 + busLen})) {
                frame.remove_prefix(txHeadroom);
                frame.shrink(ethLen);
                return false;
            }
            ++txSeq;
            return true;
        }

        // Build + send a CDC ioctl request (payload already at ioctlBuffer()).
        bool sendIoctl(IoctlKind     kind,
                       Wlc           cmd,
                       std::size_t   len,
                       std::uint32_t iface) {
            if(ioctlData + len > payloadSize) { return false; }
            ++reqIoctlId;
            lastCmd = std::to_underlying(cmd);
            CdcHeader{
              .cmd   = cmd,
              .len   = static_cast<std::uint16_t>(len),
              .flags = (static_cast<std::uint32_t>(reqIoctlId) << 16) | std::to_underlying(kind)
                     | (iface << 12),
            }
              .write(payload() + SdpcmHeader::size);
            return sdpcmSend(0, CdcHeader::size + len);
        }

        // ================= RX ==============================================
        // Poll the chip once. Returns a packet view into the payload area
        // (valid until the next bus operation).
        [[NET_HOT]] RxPacket pollPacket(std::span<std::uint8_t> ext = {}) {
            RxPacket pkt{};
            if(!hadPacket && !irqAsserted()) { return pkt; }
            if(!ensureAwake()) { return pkt; }

            if(!hadPacket) {
                auto const spiInt = readReg<std::uint16_t>(Func::bus, GspiReg::interrupt);
                if(spiInt != 0) { writeReg<std::uint16_t>(Func::bus, GspiReg::interrupt, spiInt); }
                if((spiInt & intF2PacketAvail) == 0) { return pkt; }
            }

            std::uint32_t status = 0xffffffff;
            for(int i = 0; i < 1000 && status == 0xffffffff; ++i) {
                status = readReg<std::uint32_t>(Func::bus, GspiReg::status);
            }
            if(status == 0xffffffff) { return pkt; }

            if((status & statusF2PktAvail) == 0) {
                hadPacket = false;
                return pkt;
            }
            std::size_t const pending = (status & statusF2PktLenMask) >> statusF2PktLenPos;
            // The destination bound must be the buffer we are ACTUALLY going
            // to read into. When `ext` is supplied (a pool packet) it is
            // typically smaller than the internal PayloadSize buffer, and
            // checking only against PayloadSize let an oversized frame through
            // to readBytesInto - which refuses BEFORE issuing the read, so the
            // frame was never consumed from the F2 FIFO. The chip then kept the
            // packet and kept its interrupt asserted, pumpRx re-read the same
            // status, re-failed, and burned its entire budget every poll for
            // ever. RX was dead, nothing counted it, and only a power cycle
            // recovered. Anything we cannot take must be ABORTED out of the
            // FIFO, never merely declined.
            std::size_t const capacity = ext.empty() ? payloadSize - 4 : ext.size();
            if(pending == 0 || pending > capacity) {
                UC_LOG_D("cyw43: unusable pending len {} (capacity {}) - aborting frame",
                         pending,
                         capacity);
                ++rxDrops_;
                ++rxAborts_;
                writeReg<std::uint8_t>(Func::backplane, F1Reg::frameControl, 1);
                hadPacket = false;
                return pkt;
            }
            auto const data = ext.empty() ? readBytes(Func::wlan, 0, pending)
                                          : readBytesInto(Func::wlan, 0, pending, ext);
            if(data.empty()) {
                // The read itself failed. Same rule: drain the FIFO rather than
                // leaving a packet the chip will offer again for ever.
                ++rxDrops_;
                ++rxAborts_;
                writeReg<std::uint8_t>(Func::backplane, F1Reg::frameControl, 1);
                hadPacket = false;
                return pkt;
            }

            std::uint8_t* p       = data.data();
            auto const    size    = loadLe<std::uint16_t>(p);
            auto const    sizeCom = loadLe<std::uint16_t>(p + 2);
            if(size == 0 && sizeCom == 0) {
                hadPacket = false;
                return pkt;
            }
            hadPacket = true;
            if(static_cast<std::uint16_t>(size ^ sizeCom) != 0xffff) {
                ++sdpcmBadHeader_;
                UC_LOG_D("cyw43: sdpcm hdr mismatch {:#x} {:#x}", size, sizeCom);
                return pkt;
            }
            unanswered_ = 0;
            heard_      = true;
            return parseSdpcm(data, size);
        }

        // `received` is what the F2 read delivered - the length the status word gave -, `size` the
        // frame size the SDPCM header claims, its complement checked by the caller.
        RxPacket parseSdpcm(std::span<std::uint8_t> received,
                            std::uint16_t           size) {
            RxPacket pkt{};
            if(size < SdpcmHeader::size) {
                ++sdpcmBadHeader_;
                return pkt;
            }
            // The complement proves only that the two size fields agree with each other, not that
            // the frame is as long as the read. A size past `received` used to be parsed to that
            // size: the payload ran over bytes the bus never delivered - the buffer's old contents,
            // in pumpRx the last frame's tail in the pool slot, or the slot behind it
            // (fuzz_cyw43_control).
            if(size > received.size()) {
                ++sdpcmBadHeader_;
                UC_LOG_D("cyw43: sdpcm frame size {} past the {} bytes read",
                         size,
                         received.size());
                return pkt;
            }
            std::uint8_t* const p = received.data();

            std::uint8_t const channel   = p[5] & 0x0f;
            std::uint8_t const headerLen = p[7];
            flowControl                  = p[8];
            if(channel < 3) {
                std::uint8_t const credit = static_cast<std::uint8_t>(p[9] - txCredit);
                if(credit <= 20) { txCredit = p[9]; }
            }
            if(size == SdpcmHeader::size) { return pkt; }   // flow-control only

            // `headerLen` came off the bus and nothing above covers it.
            //
            // The size/sizeCom test at the top validates bytes 0..3 and only
            // those - it is the chip's own integrity check on the FRAME LENGTH,
            // not on the header. Byte 7 can therefore be anything a corrupted
            // transfer leaves behind, and this bus corrupts: the W5500 driver
            // carries a whole resync path for the same failure, and
            // FaultKind::rx_corrupt_len exists because it was seen.
            //
            // Unchecked, it was used three different ways below and only one of
            // them was safe. The data channel tested `headerLen + off >= size`;
            // the control and event channels did not, so `p + headerLen` walked
            // up to 255 bytes past the buffer, and `size - headerLen` - all
            // unsigned - underflowed into a span of about 2^64 bytes. The copy
            // that consumes a control payload is bounded by its destination, so
            // the damage is an out-of-bounds READ rather than a write, and the
            // bytes it reads end up in the ioctl reply.
            //
            // One test, once, before any channel uses it.
            if(headerLen < SdpcmHeader::size || headerLen >= size) {
                ++sdpcmBadHeader_;
                UC_LOG_D("cyw43: sdpcm header length {} outside 1..{}", headerLen, size);
                return pkt;
            }

            switch(channel) {
            case 0:   // control
                {
                    if(size < SdpcmHeader::size + CdcHeader::size) { return pkt; }
                    // The CDC header has to fit after the SDPCM one, or the
                    // payload length below goes negative and wraps. Fitting
                    // EXACTLY is a reply without data - WLC_UP's and
                    // WLC_DOWN's: refused with `>=`, both waited out their
                    // 500 ms on every boot (test_cyw43_ll_control).
                    if(headerLen + CdcHeader::size > size) {
                        ++sdpcmBadHeader_;
                        return pkt;
                    }
                    std::uint8_t* cdc = p + headerLen;
                    auto const    cdcId
                      = static_cast<std::uint16_t>(loadLe<std::uint32_t>(cdc + 8) >> 16);
                    if(postedId && *postedId == cdcId) {
                        postedId.reset();
                        if(loadLe<std::uint32_t>(cdc + 12) != 0) { ++ioctlFailures_; }
                        return pkt;
                    }
                    // Any id this ioctl used may answer it - see ioctlIdFirst.
                    // Unsigned 16-bit distance, so the comparison survives the
                    // counter wrapping mid-window.
                    auto const age  = static_cast<std::uint16_t>(reqIoctlId - cdcId);
                    auto const span = static_cast<std::uint16_t>(reqIoctlId - ioctlIdFirst);
                    if(age > span) {
                        ++ioctlIdStale_;
                        UC_LOG_D("cyw43: ioctl id {} outside window {}..{}",
                                 cdcId,
                                 ioctlIdFirst,
                                 reqIoctlId);
                        return pkt;
                    }
                    auto const cdcStatus = loadLe<std::uint32_t>(cdc + 12);
                    lastIoctlStatus_     = cdcStatus;
                    if(cdcStatus != 0) {
                        // The chip answered and said no. This is what
                        // `ioctlFailures` is named for, and until now it was
                        // the one ioctl outcome that incremented NOTHING.
                        // Name the command. Three of these fire on every
                        // healthy boot, so without the cmd the counter reads
                        // as an unexplained constant and gets ignored - which
                        // is how a real one would slip past.
                        ++ioctlFailures_;
                        auto const cmd   = loadLe<std::uint32_t>(cdc);
                        auto const isVar = cmd == std::to_underlying(Wlc::getVar)
                                        || cmd == std::to_underlying(Wlc::setVar);
                        if(isVar) {
                            UC_LOG_D("cyw43: iovar \"{}\" failed, status {:#x}",
                                     std::string_view{lastVar.data()},
                                     cdcStatus);
                        } else {
                            UC_LOG_D("cyw43: ioctl cmd {} status {:#x}", cmd, cdcStatus);
                        }
                    }
                    pkt.kind = RxPacket::Kind::control;
                    pkt.payload
                      = std::span{cdc + CdcHeader::size,
                                  static_cast<std::size_t>(size - (headerLen + CdcHeader::size))};
                }
                break;
            case 2:   // data
                {
                    if(size <= SdpcmHeader::size + BdcHeader::size) { return pkt; }
                    std::uint8_t*     b   = p + headerLen;
                    std::size_t const off = BdcHeader::size + (static_cast<std::size_t>(b[3]) << 2);
                    if(headerLen + off >= size) { return pkt; }
                    pkt.kind = RxPacket::Kind::data;
                    pkt.itf  = b[2];
                    pkt.payload
                      = std::span{b + off, static_cast<std::size_t>(size - headerLen) - off};
                }
                break;
            case 1:   // async event
                {
                    // Where the event begins: behind the BDC header, whose last octet counts the words that
                    // follow it. `size` when that lies past the frame, or the BDC header itself does.
                    std::size_t const bdcEnd = headerLen + BdcHeader::size;
                    std::size_t const at
                      = bdcEnd < size
                        ? std::min<std::size_t>(size, bdcEnd + (std::size_t{p[bdcEnd - 1]} << 2))
                        : size;
                    std::uint8_t* const e   = p + at;
                    std::size_t const   len = size - at;
                    // events are an 802.3 frame with the Broadcom ethertype and
                    // OUI, then a 24-byte header before the event message
                    bool const isEvent = len >= 24 + eventHeaderSize && e[12] == 0x88
                                      && e[13] == 0x6c && e[19] == 0x00 && e[20] == 0x10
                                      && e[21] == 0x18;
                    if(!isEvent) {
                        // The chip sends frames of its own here that carry none: its first two after a start, and
                        // some while the host transmits. Sequence, length and complement are right, the SDPCM
                        // header is the bare 12 octets (an event's is longer, padded), and what follows means
                        // nothing - read as a BDC header it points anywhere, mostly past the frame. All there is
                        // to them is the flow control and the credit, taken above. The vendor's driver drops
                        // them without a word (cyw43_ll.c, "appears to be expected").
                        if(headerLen == SdpcmHeader::size) {
                            ++eventlessFrames_;
                        } else if(len == 0) {
                            ++sdpcmBadHeader_;
                        }
                        return pkt;
                    }
                    std::uint8_t* m  = e + 24;
                    pkt.kind         = RxPacket::Kind::event;
                    pkt.event.flags  = loadBe<std::uint16_t>(m + 2);
                    pkt.event.type   = static_cast<Event>(loadBe<std::uint32_t>(m + 4));
                    pkt.event.status = loadBe<std::uint32_t>(m + 8);
                    pkt.event.reason = loadBe<std::uint32_t>(m + 12);
                    pkt.event.itf    = m[46];
                    // version 0, flags 2, event_type 4, status 8, reason 12, auth_type 16, datalen 20, addr 24
                    std::copy_n(m + 24, pkt.event.address.size(), pkt.event.address.begin());
                    // Anything past the event header. The header is 48 bytes -
                    // which the `itf` read at offset 46 above has always
                    // assumed - and the `len < 24 + 48` test at the top of this
                    // case is what makes the subtraction safe.
                    pkt.event.data = std::span<std::uint8_t const>{m + eventHeaderSize,
                                                                   len - 24 - eventHeaderSize};
                }
                break;
            default: break;
            }
            return pkt;
        }

        // ================= blocking ioctls =================================
        // Sinks for packets that arrive while waiting for an ioctl response
        // (owner binds these): events always, data frames once the stack runs.
        using EventSink = Kvasir::Net::FunctionRef<void(EventMsg const&)>;
        using DataSink  = Kvasir::Net::FunctionRef<void(std::uint8_t, std::span<std::uint8_t>)>;

        EventSink onEvent{};
        DataSink  onData{};

        [[NET_HOT]] void dispatch(RxPacket const& pkt) {
            if(pkt.kind == RxPacket::Kind::event) {
                onEvent(pkt.event);
            } else if(pkt.kind == RxPacket::Kind::data) {
                onData(pkt.itf, pkt.payload);
            }
        }

        // Waits for the response to the last sent ioctl; events and data
        // frames that arrive in between are dispatched.
        bool ioctlWait(std::span<std::uint8_t> out = {}) {
            auto const deadline = Clock::now() + std::chrono::milliseconds{500};
            // One look after the time, whatever took it: a reply that came while an interrupt kept the processor away
            // is there.
            for(bool late = false; !late;) {
                late           = Clock::now() >= deadline;
                auto const pkt = pollPacket();
                if(pkt.kind == RxPacket::Kind::control) {
                    if(!out.empty()) {
                        std::size_t const copying = std::min(out.size(), pkt.payload.size());
                        // The reply lives in the same transfer buffer `out` may
                        // point into, and it is always at a HIGHER address, so a
                        // forward copy is safe here.
                        std::ranges::copy(pkt.payload.first(copying), out.begin());
                    }
                    return true;
                }
                dispatch(pkt);
            }
            ++ioctlTimeouts_;
            ++unanswered_;
            if(lastCmd == std::to_underlying(Wlc::getVar)
               || lastCmd == std::to_underlying(Wlc::setVar))
            {
                UC_LOG_W("cyw43: iovar \"{}\" timeout", std::string_view{lastVar.data()});
            } else {
                UC_LOG_W("cyw43: ioctl cmd {} timeout", lastCmd);
            }
            return false;
        }

        bool doIoctl(IoctlKind               kind,
                     Wlc                     cmd,
                     std::size_t             len,
                     std::uint32_t           iface = 0,
                     std::span<std::uint8_t> out   = {}) {
            // Credit comes in the packets the chip sends, and the command that waits for it is built already: they are
            // read into the room behind it.
            std::size_t const built = (ioctlData + len + 3) & ~std::size_t{3};
            if(built >= payloadSize) { return false; }   // no command is that long
            auto const behind   = payloadBytes(payloadSize).subspan(built);
            auto const deadline = Clock::now() + std::chrono::milliseconds{100};
            // Every attempt below burns an id; all of them may legitimately be
            // answered, so the acceptance window opens at the first one.
            ioctlIdFirst     = static_cast<std::uint16_t>(reqIoctlId + 1);
            lastIoctlStatus_ = 0;
            if(silent()) { return false; }
            while(true) {
                bool const late
                  = Clock::now() > deadline;   // before the attempt: one is made after the time
                if(sendIoctl(kind, cmd, len, iface)) { break; }
                if(late) {
                    ++ioctlTimeouts_;
                    UC_LOG_W("cyw43: ioctl send stalled");
                    return false;
                }
                // no bus credit: drain packets until the chip gives us some
                dispatch(pollPacket(behind));
            }
            // A timeout is already counted by ioctlWait. Counting it here as
            // well made one dead ioctl read as two distinct problems -
            // "ioctl_failures 2, ioctl_timeouts 2" was TWO events, not four.
            if(!ioctlWait(out)) { return false; }
            // A reply that says "no" is a failed call, not a successful one.
            return lastIoctlStatus_ == 0;
        }

        std::uint8_t* writeVarName(std::string_view var) {
            auto*      b    = ioctlBuffer();
            auto const name = ioctlBytes(var.size() + 1);
            std::ranges::transform(var, name.begin(), [](char character) {
                return static_cast<std::uint8_t>(character);
            });
            name.back() = 0;
            // Copied, not a string_view: the name is read again later, when
            // the reply comes back, and a view would be a dangling-pointer
            // trap the day someone passes a constructed name.
            auto const kept = std::min(var.size(), lastVar.size() - 1);
            std::ranges::copy(var.substr(0, kept), lastVar.begin());
            lastVar[kept] = '\0';
            return b + var.size() + 1;
        }

        // set an iovar to one or more 32-bit values ("bsscfg:" style iovars
        // take the config index as the first value)
        template<std::convertible_to<std::uint32_t>... Vs>
        bool iovar(std::string_view var,
                   Vs... vals) {
            return iovarOn(0, var, vals...);
        }

        // The same, sent once and not waited for: false when the chip does not take it now. One at a time - the next is
        // taken when this one has been answered.
        template<std::convertible_to<std::uint32_t>... Vs>
        bool postIovar(std::string_view var,
                       Vs... vals) {
            // A reply that never came is given up like any other, the second time its time runs out: the first time the
            // processor may have been away for all of it, with the reply still to be read.
            if(auto const now = Clock::now();
               postedId && now - postedAt > std::chrono::milliseconds{500})
            {
                if(postedLate) {
                    postedId.reset();
                    ++ioctlTimeouts_;
                }
                postedLate = true;
                postedAt   = now;
            }
            if(postedId || !haveTxCredit()) { return false; }
            auto* pos = writeVarName(var);
            ((storeLe(pos, static_cast<std::uint32_t>(vals)), pos += 4), ...);
            if(!sendIoctl(IoctlKind::set, Wlc::setVar, var.size() + 1 + 4 * sizeof...(Vs), 0)) {
                return false;
            }
            postedId   = reqIoctlId;
            postedAt   = Clock::now();
            postedLate = false;
            return true;
        }

        // same, addressed to a specific interface (AP interface is 1)
        template<std::convertible_to<std::uint32_t>... Vs>
        bool iovarOn(std::uint32_t    iface,
                     std::string_view var,
                     Vs... vals) {
            auto* pos = writeVarName(var);
            ((storeLe(pos, static_cast<std::uint32_t>(vals)), pos += 4), ...);
            return doIoctl(IoctlKind::set, Wlc::setVar, var.size() + 1 + 4 * sizeof...(Vs), iface);
        }

        bool iovar(std::string_view           var,
                   std::span<std::byte const> data) {
            // The value is moved into place FIRST: it may already sit in this
            // buffer (a caller reading into it and writing it straight back),
            // and writing the name first would overwrite its front.
            auto const request = ioctlBytes(var.size() + 1 + data.size());
            auto const value   = request.subspan(var.size() + 1);
            // Backwards, and the element types differ, so this is a loop rather
            // than a ranges algorithm: the value may ALREADY live in this
            // buffer (a caller that read into it and writes it straight back),
            // and a forward copy into a higher address would eat its own input.
            for(std::size_t index = data.size(); index-- > 0;) {
                value[index] = std::to_integer<std::uint8_t>(data[index]);
            }
            std::ranges::transform(var, request.begin(), [](char character) {
                return static_cast<std::uint8_t>(character);
            });
            request[var.size()] = 0;
            return doIoctl(IoctlKind::set, Wlc::setVar, var.size() + 1 + data.size());
        }

        bool getIovar(std::string_view        var,
                      std::span<std::uint8_t> out) {
            (void)writeVarName(var);
            std::ranges::fill(ioctlBytes(var.size() + 1 + out.size()).subspan(var.size() + 1),
                              std::uint8_t{0});
            return doIoctl(IoctlKind::get, Wlc::getVar, var.size() + 1 + out.size(), 0, out);
        }

        // A GET iovar whose REQUEST carries a selector, the reply overwriting
        // it. Per-BSS state is read this way and only this way.
        //
        // Which is not what it looks like it should be. Reading the access
        // point's "bss" flag - the one answer
        // that says whether the AP actually came up - does NOT mean addressing
        // the ioctl to the AP's interface. The bsscfg index travels in the
        // PAYLOAD, and the ioctl itself goes to interface 0, exactly as the
        // matching write does (`iovar("bss", ApItf, 1)`). Addressed the other
        // way the firmware answers 0 for an access point that is beaconing
        // perfectly well, and the driver restarted the chip about every 1.8
        // seconds on the strength of it.
        bool getIovarFor(std::string_view        var,
                         std::uint32_t           selector,
                         std::span<std::uint8_t> out) {
            auto* pos = writeVarName(var);
            storeLe(pos, selector);
            return doIoctl(IoctlKind::get, Wlc::getVar, var.size() + 1 + 4, 0, out);
        }

        bool setIoctl(Wlc           cmd,
                      std::uint32_t val) {
            return setIoctlOn(0, cmd, val);
        }

        bool setIoctlOn(std::uint32_t iface,
                        Wlc           cmd,
                        std::uint32_t val) {
            storeLe(ioctlBuffer(), val);
            return doIoctl(IoctlKind::set, cmd, 4, iface);
        }

        // ================= misc ============================================
        static void delay(std::chrono::milliseconds length) {
            auto const until = Clock::now() + length;
            while(Clock::now() < until) {}
        }
    };

}}   // namespace Kvasir::CYW43

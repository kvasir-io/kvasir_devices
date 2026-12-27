#pragma once
// Enough of a board, and of a W5500, to run W5500Raw on the host.
//
// The driver talks to the chip through an SPI master, a chip-select pin, a reset pin and a clock. This header gives it
// all four: a fake queued SPI master of the shape the driver calls (kvasir_devices SPI/QueuedFront.hpp: `Request`,
// `Result`, `submit`, `reset`, `turn`, `setup`, `Core::callbackSize`), two pins, a manually advanced clock - and, unlike Tc6Harness, a model of the
// chip behind the bus, because a W5500 transaction is addressed: the driver writes a register and reads it back, and
// a scripted reply would have to know the driver's own sequence to be right.
//
// The chip model (WIZnet W5500 datasheet 1.1.0; "md l." = line of its Markdown conversion):
//   * a frame is CS low ... CS high; its first three bytes are the address (16 bit, big-endian) and the control byte
//     BSB[4:0] RWB OM[1:0] (2.2, md l.386-469); data bytes follow, the address counts up per byte (variable data
//     length mode, the only one the driver uses, md l.514-520);
//   * blocks: 0 common registers, 4n+1 socket n registers, 4n+2 / 4n+3 socket n TX / RX buffer (md l.423-434); only
//     socket 0's buffers hold data here, 16 KiB each (the driver gives socket 0 all of it);
//   * VERSIONR (0x0039) reads 0x04 (md l.1291-1293) while the chip "answers", 0x00 while it does not (no chip on the
//     bus); PHYCFGR (0x002E) bit 0 LNK is the link (md l.1281), bits 1/2 speed and duplex read 100 Mbit full;
//   * MR.RST (bit 7) clears itself (md l.918); Sn_CR reads 0 once taken (md l.1348); OPEN with Sn_MR MACRAW gives
//     Sn_SR SOCK_MACRAW 0x42 (md l.1443-1445); SEND sends Sn_TX_RD..Sn_TX_WR and sets Sn_IR.SEND_OK (md l.1375);
//     Sn_IR bits clear by writing 1 (md l.1395); Sn_RX_RSR = Sn_RX_WR - Sn_RX_RD (md l.1678), Sn_TX_FSR = buffer size
//     minus Sn_TX_WR - Sn_TX_RD (md l.1622);
//   * a MACRAW receive record is a 2-byte big-endian length that counts itself, then the frame - the format the
//     driver parses (W5500_raw.hpp rx_have_len); the datasheet does not describe MACRAW's record, WIZnet's MACRAW
//     application note does.
//   * Sn_RX_RSR may change between its two octets (md l.1686-1690): with frames on their way (`incoming`) the model
//     looks at the clock at every octet of a request. A frame counts when it is whole in the ring.
// It does not model the PHY, or anything of sockets 1..7 beyond their registers.
//
// The pin actions (`apply`, `set`, `clear`) live in this namespace and are found by ADL from the pin types, which is
// how the driver's unqualified `apply(clear(Rst{}), set(Cs{}))` binds to them.

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <kvasir/Devices/Quantities.hpp>
#include <kvasir/Hal/Spi.hpp>
#include <span>
#include <vector>

namespace W5500Test {

// A manually advanced clock: the driver's deadlines then depend on what the test does, not on wall time. Each read
// costs 50 ns, as the code around a real clock read does: the driver spins on `now()` while a transfer is in flight
// (processCommandQ's 1 ms budget), and with a clock that stood still a lost completion would spin for ever here
// while it is bounded on a board.
struct Clock {
    using duration   = std::chrono::nanoseconds;
    using time_point = std::chrono::time_point<Clock, duration>;

    static inline time_point current{};

    // An interrupt due at a moment (Spi::lateBy's completion): run by the first read of the clock at or past it, as
    // one that arrives while the driver spins on its budget.
    static inline time_point interruptAt{time_point::max()};
    static inline void (*interrupt)(){nullptr};

    static time_point now() {
        current += std::chrono::nanoseconds{50};
        if(current >= interruptAt) {
            auto const handler = interrupt;
            interruptAt        = time_point::max();
            interrupt          = nullptr;
            if(handler != nullptr) { handler(); }
        }
        return current;
    }

    template<typename Rep,
             typename Period>
    static void advance(std::chrono::duration<Rep,
                                              Period> by) {
        current += std::chrono::duration_cast<duration>(by);
    }

    static void reset() {
        current     = time_point{};
        interruptAt = time_point::max();
        interrupt   = nullptr;
    }

    // The 35 ns after a deselect: nothing to wait for on a host.
    template<typename Duration,
             int Count>
    static void delay() {}
};

struct Chip {
    static constexpr std::size_t   bufferBytes = 16384;
    static constexpr std::uint16_t bufferMask  = bufferBytes - 1;

    // Register offsets the model acts on (the driver names the same ones through W5500Registers.hpp).
    static constexpr std::uint16_t mr       = 0x00;
    static constexpr std::uint16_t phycfgr  = 0x2E;
    static constexpr std::uint16_t versionr = 0x39;
    static constexpr std::uint16_t snMr     = 0x00;
    static constexpr std::uint16_t snCr     = 0x01;
    static constexpr std::uint16_t snIr     = 0x02;
    static constexpr std::uint16_t snSr     = 0x03;
    static constexpr std::uint16_t snTxbuf  = 0x1F;
    static constexpr std::uint16_t snRxbuf  = 0x1E;
    static constexpr std::uint16_t snFsr    = 0x20;
    static constexpr std::uint16_t snTxRd   = 0x22;
    static constexpr std::uint16_t snTxWr   = 0x24;
    static constexpr std::uint16_t snRsr    = 0x26;
    static constexpr std::uint16_t snRxRd   = 0x28;
    static constexpr std::uint16_t snRxWr   = 0x2A;

    static constexpr std::byte sockMacRaw{0x42};
    static constexpr std::byte modeMacRaw{0x04};
    static constexpr std::byte irSendOk{0x10};

    // ----- what the test sets ------------------------------------------------
    static inline bool answers{true};   // false: VERSIONR reads 0x00, as with no chip on the bus
    static inline bool linkUp{true};
    // Until this many reset pulses an OPEN leaves Sn_SR as it was, as a lost command would
    static inline int  openAfterPulses{0};
    static inline bool deaf{false};   // no frame on the wire is taken, until a reset pulse
    // Where OPEN puts socket 0's ring pointers: near the end of the buffer makes the next frames wrap.
    static inline std::uint16_t pointerAfterOpen{0};

    // A chip that answers anything (fuzz_w5500_rx): while `script` holds bytes, every read of a class in `scripted`
    // takes its byte from it, in the order the driver reads - the model still sees the access, so its address
    // counters and Sn_RX_RD move as a real chip's would. Once `script` is used up the model answers again.
    // rxRing: socket 0's RX buffer, the record lengths and the frames; rxPointers: Sn_RX_RSR, Sn_RX_RD, Sn_RX_WR
    // (0x26-0x2B); allRegisters: every other register - VERSIONR, PHYCFGR, Sn_SR, Sn_IR, the TX pointers.
    enum Reads : unsigned {
        rxRing       = 1U << 0U,
        rxPointers   = 1U << 1U,
        allRegisters = 1U << 2U,
    };

    static inline std::span<std::uint8_t const> script{};
    static inline unsigned                      scripted{0};

    // ----- what the test reads -----------------------------------------------
    static inline std::array<std::byte, 0x40>                common{};
    static inline std::array<std::array<std::byte, 0x40>, 8> sockets{};
    static inline std::array<std::byte, bufferBytes>         txBuffer{};
    static inline std::array<std::byte, bufferBytes>         rxBuffer{};
    static inline std::uint16_t                              rxWritePointer{};
    static inline std::vector<std::vector<std::byte>>        sent{};       // one entry per SEND
    static inline std::vector<std::uint16_t>                 sentFrom{};   // Sn_TX_RD at each SEND
    static inline std::array<std::uint8_t, bufferBytes> rxReads{};   // reads per RX buffer byte
    static inline int                                   hardResets{};
    static inline int                                   softResets{};
    static inline int                                   opens{};
    static inline int                                   receives{};   // RECV commands
    static inline int ringDrops{};   // frames receive() found no room for in the ring
    // A frame longer on the wire than the bus is fast: this many looks (`looks`) after a SEND still find it going out.
    static inline int outAfterLooks{0};
    // Not zero: a frame takes its time on the wire, this much an octet (80 ns at 100 Mbit/s; preamble, FCS and gap
    // count), and SEND_OK and Sn_TX_RD come at its end.
    static inline std::chrono::nanoseconds wireTimePerOctet{0};
    // Not zero: Sn_TX_RD climbs to its end while the frame goes out, by this much at every octet read of it - the
    // datasheet says where it ends (md l.1652), not how it gets there, and that a 16-bit register may change between
    // its octets (md l.1642). The frame is out when it is there.
    static inline std::uint16_t txRdStep{0};
    // The TX buffer full of frames the wire has not taken: Sn_TX_FSR reads 0 (md l.1622, the free size).
    static inline bool txBufferFull{false};
    // Frames on their way: the first is whole in the ring at `arrivesAt`, each further one `arrivesEvery` later. Looked
    // at when an octet crosses the bus, so one can come between the two octets of a register.
    static inline std::vector<std::vector<std::byte>> incoming{};
    static inline Clock::time_point                   arrivesAt{};
    static inline std::chrono::nanoseconds            arrivesEvery{0};
    // Which octet of Sn_RX_RSR the chip samples first, the datasheet does not say; the high one is the first on the
    // bus. Set, the low one is, and a value torn by a frame that comes in lies past what is there.
    static inline bool rsrLowOctetFirst{false};
    static inline int  looks{
      0};   // reads of what says a frame is out: socket 0's Sn_IR, or Sn_TX_RD
    static inline int earlySends{
      0};   // SENDs given while the frame of the one before was still going out
    // This many SENDs the chip never gets, as with a write of Sn_CR the bus spoiled: Sn_TX_WR has moved, nothing goes
    // out.
    static inline int lostSends{0};
    static inline int frames{};   // CS frames seen

    // ----- the frame on the bus ----------------------------------------------
    static inline bool                     selected{false};
    static inline std::array<std::byte, 3> header{};
    static inline std::size_t              headerBytes{};
    static inline std::uint16_t            address{};
    static inline std::uint8_t             block{};
    static inline bool                     writing{false};
    static inline bool                     resetLevel{true};

    static void clear() {
        answers          = true;
        linkUp           = true;
        openAfterPulses  = 0;
        deaf             = false;
        pointerAfterOpen = 0;
        script           = {};
        scripted         = 0;
        sent.clear();
        sentFrom.clear();
        outAfterLooks    = 0;
        wireTimePerOctet = {};
        txRdStep         = 0;
        txBufferFull     = false;
        rsrLowOctetFirst = false;
        rsrMovesAtRecv   = false;
        looks            = 0;
        earlySends       = 0;
        lostSends        = 0;
        hardResets       = 0;
        softResets       = 0;
        opens            = 0;
        receives         = 0;
        ringDrops        = 0;
        frames           = 0;
        selected         = false;
        resetLevel       = true;
        resetRegisters();
    }

    static void resetRegisters() {
        common.fill(std::byte{0});
        for(auto& s : sockets) { s.fill(std::byte{0}); }
        // Every socket's buffer is 2 KiB after a reset; the driver moves all of socket 0's to 16.
        for(auto& s : sockets) {
            s[snRxbuf] = std::byte{2};
            s[snTxbuf] = std::byte{2};
        }
        txBuffer.fill(std::byte{0});
        rxBuffer.fill(std::byte{0});
        rxReads.fill(0);
        incoming.clear();
        arrived_       = 0;
        rsrLowOctet_   = {};
        rxWritePointer = 0;
        rxNotified_    = 0;
        looksLeft_     = 0;
        outAt_         = {};
        climbLeft_     = 0;
    }

    [[nodiscard]] static std::uint16_t word(std::array<std::byte,
                                                       0x40> const& regs,
                                            std::uint16_t           at) {
        return static_cast<std::uint16_t>((std::to_integer<unsigned>(regs[at]) << 8U)
                                          | std::to_integer<unsigned>(regs[at + 1U]));
    }

    static void putWord(std::array<std::byte,
                                   0x40>& regs,
                        std::uint16_t     at,
                        std::uint16_t     value) {
        regs[at]      = static_cast<std::byte>(value >> 8U);
        regs[at + 1U] = static_cast<std::byte>(value & 0xffU);
    }

    // Whether the chip goes by a new Sn_RX_RD at once or from the RECV behind it, the datasheet does not say: Sn_RX_RSR
    // is "calculated as the difference between" the pointers (md l.1678), and RECV "is for notifying the updated
    // Sn_RX_RD" (md l.1704). A driver that writes both sees no difference - one whose RECV failed does.
    static inline bool rsrMovesAtRecv{false};

    [[nodiscard]] static std::uint16_t receivedSize() {
        return static_cast<std::uint16_t>(
          rxWritePointer - (rsrMovesAtRecv ? rxNotified_ : word(sockets[0], snRxRd)));
    }

    [[nodiscard]] static std::uint16_t freeSize(std::array<std::byte,
                                                           0x40> const& regs) {
        if(txBufferFull) { return 0; }
        auto const used = static_cast<std::uint16_t>(word(regs, snTxWr) - word(regs, snTxRd));
        return static_cast<std::uint16_t>(bufferBytes - used);
    }

    // A frame arrives from the wire: its record goes into socket 0's RX ring - unless the ring has no room for it.
    // Sn_RX_RSR, the difference of Sn_RX_WR and Sn_RX_RD, does not exceed the buffer's size (md l.1678), and the
    // chip writes nothing over what the host has not read (Sn_RX_RD is the host's, md l.1692): the frame is dropped,
    // and the chip says so nowhere (no such bit in IR, md l.1029, or Sn_IR, md l.1391) - counted only here.
    static bool receive(std::span<std::byte const> frame) {
        if(deaf) { return false; }
        auto const length = static_cast<std::uint16_t>(frame.size() + 2);
        if(receivedSize() + std::size_t{length} > bufferBytes) {
            ++ringDrops;
            return false;
        }
        auto put = [](std::byte b) {
            rxBuffer[rxWritePointer & bufferMask] = b;
            rxWritePointer                        = static_cast<std::uint16_t>(rxWritePointer + 1);
        };
        put(static_cast<std::byte>(length >> 8U));
        put(static_cast<std::byte>(length & 0xffU));
        for(auto const b : frame) { put(b); }
        return true;
    }

    // `frames` arrive back to back, the first whole at `first`.
    static void sendOnTheWire(std::vector<std::vector<std::byte>> frames_,
                              Clock::time_point                   first,
                              std::chrono::nanoseconds            every) {
        incoming     = std::move(frames_);
        arrived_     = 0;
        arrivesAt    = first;
        arrivesEvery = every;
    }

    [[nodiscard]] static bool allArrived() { return arrived_ == incoming.size(); }

    // A request begins: its octets cross the bus from here on.
    static void beginRequest() { octets_ = 0; }

    // ----- the pins ----------------------------------------------------------
    static void chipSelect(bool high) {
        if(!high && !selected) {
            selected    = true;
            headerBytes = 0;
            ++frames;
        } else if(high) {
            selected = false;
        }
    }

    static void resetPin(bool high) {
        if(!high && resetLevel) {
            ++hardResets;
            resetRegisters();
            deaf = false;
        }
        resetLevel = high;
    }

    // ----- bytes on the bus --------------------------------------------------
    static void clockOut(std::span<std::byte const> mosi) {
        if(!selected) { return; }
        for(auto const b : mosi) {
            ++octets_;
            takeArrived();
            if(takeHeader(b)) { continue; }
            if(writing) { store(b); }
            ++address;
        }
    }

    static void clockIn(std::span<std::byte> miso) {
        for(auto& b : miso) {
            b = std::byte{0};
            ++octets_;
            takeArrived();
            if(!selected) { continue; }
            if(takeHeader(std::byte{0xff})) { continue; }
            if(!writing) { b = load(); }
            ++address;
        }
    }

private:
    static constexpr std::chrono::nanoseconds octetTime{192};   // at the 41.67 MHz of Spi

    static inline std::size_t   arrived_{0};      // of `incoming`
    static inline std::size_t   octets_{0};       // of the request on the bus
    static inline std::uint16_t rxNotified_{};    // Sn_RX_RD as of the last RECV or OPEN
    static inline std::byte     rsrLowOctet_{};   // rsrLowOctetFirst: sampled with the high one

    // The frames that are whole by now, `ahead` octets further on.
    static void takeArrived(std::size_t ahead = 0) {
        auto const now = Clock::current + octetTime * (octets_ + ahead);
        while(!allArrived() && now >= arrivesAt) {
            (void)receive(incoming[arrived_]);
            ++arrived_;
            arrivesAt += arrivesEvery;
        }
    }

    static constexpr int wireOverhead = 24;   // preamble 8, FCS 4, gap 12 (IEEE 802.3)

    // outAfterLooks: the looks up to the one that finds the last SEND's frame out; none = 0
    static inline std::int64_t looksLeft_{0};
    static inline Clock::time_point
      outAt_{};   // wireTimePerOctet: the last SEND's frame is out; or none
    static inline std::uint16_t climbLeft_{0};   // txRdStep: what Sn_TX_RD is short of its end

    // The last SEND's frame is still going out; its end, if the time for it has come, is noticed here.
    [[nodiscard]] static bool goingOut() {
        if(outAt_ != Clock::time_point{} && Clock::current >= outAt_) {
            outAt_ = {};
            frameIsOut();
        }
        return looksLeft_ > 0 || outAt_ != Clock::time_point{} || climbLeft_ != 0;
    }

    static void frameIsOut() { sockets[0][snIr] |= irSendOk; }

    static bool takeHeader(std::byte b) {
        if(headerBytes >= header.size()) { return false; }
        header[headerBytes++] = b;
        if(headerBytes == header.size()) {
            address = static_cast<std::uint16_t>((std::to_integer<unsigned>(header[0]) << 8U)
                                                 | std::to_integer<unsigned>(header[1]));
            auto const control = std::to_integer<unsigned>(header[2]);
            block              = static_cast<std::uint8_t>(control >> 3U);
            writing            = (control & 0x04U) != 0;
        }
        return true;
    }

    static void store(std::byte b) {
        if(block == 0) {
            if(address >= common.size()) { return; }
            if(address == mr && (b & std::byte{0x80}) != std::byte{0}) {
                ++softResets;
                resetRegisters();
                return;
            }
            common[address] = b;
            return;
        }
        auto const socket = static_cast<std::size_t>(block / 4U);
        auto const kind   = block % 4U;
        if(kind == 1) {
            if(address >= sockets[socket].size()) { return; }
            if(address == snCr) {
                command(socket, b);
                return;
            }
            if(address == snIr) {
                sockets[socket][snIr] &= ~b;
                return;
            }
            sockets[socket][address] = b;
        } else if(kind == 2 && socket == 0) {
            txBuffer[address & bufferMask] = b;
        }
    }

    [[nodiscard]] static std::byte load() {
        auto const modelled = model();
        if(script.empty() || (scripted & readClass()) == 0) { return modelled; }
        auto const b = std::byte{script.front()};
        script       = script.subspan(1);
        return b;
    }

    [[nodiscard]] static unsigned readClass() {
        auto const socket = static_cast<std::size_t>(block / 4U);
        auto const kind   = block % 4U;
        if(block != 0 && socket == 0 && kind == 3) { return rxRing; }
        if(block != 0 && socket == 0 && kind == 1 && address >= snRsr && address < snRxWr + 2) {
            return rxPointers;
        }
        return allRegisters;
    }

    [[nodiscard]] static std::byte model() {
        if(block == 0) {
            if(address == versionr) { return answers ? std::byte{0x04} : std::byte{0x00}; }
            if(address == phycfgr) { return linkUp ? std::byte{0x07} : std::byte{0x00}; }
            return address < common.size() ? common[address] : std::byte{0};
        }
        auto const socket = static_cast<std::size_t>(block / 4U);
        auto const kind   = block % 4U;
        if(kind == 1) {
            if(socket == 0 && climbLeft_ != 0 && (address == snTxRd || address == snTxRd + 1U)) {
                auto const value
                  = static_cast<std::uint16_t>(word(sockets[0], snTxRd) - climbLeft_);
                climbLeft_ -= std::min(climbLeft_, txRdStep);
                if(climbLeft_ == 0) { frameIsOut(); }
                return static_cast<std::byte>(address == snTxRd ? value >> 8U : value & 0xffU);
            }
            if(socket == 0 && (address == snIr || address == snTxRd)) {
                ++looks;
                if(looksLeft_ > 0) {
                    --looksLeft_;
                    if(looksLeft_ == 0) { frameIsOut(); }
                }
            }
            if(rsrLowOctetFirst && socket == 0 && address == snRsr) {
                rsrLowOctet_ = static_cast<std::byte>(receivedSize() & 0xffU);
                takeArrived(1);
                return static_cast<std::byte>(receivedSize() >> 8U);
            }
            if(rsrLowOctetFirst && socket == 0 && address == snRsr + 1U) { return rsrLowOctet_; }
            bool const out  = socket == 0 && !goingOut();
            auto       regs = sockets[socket];
            if(socket == 0) {
                // It moves up once the data is transmitted (md l.1652), not at the command.
                if(!out) { putWord(regs, snTxRd, sentFrom.back()); }
                putWord(regs, snFsr, freeSize(regs));
                putWord(regs, snRsr, receivedSize());
                putWord(regs, snRxWr, rxWritePointer);
            }
            return address < regs.size() ? regs[address] : std::byte{0};
        }
        if(kind == 3 && socket == 0) {
            ++rxReads[address & bufferMask];
            return rxBuffer[address & bufferMask];
        }
        return std::byte{0};
    }

    static void command(std::size_t socket,
                        std::byte   cmd) {
        auto& regs = sockets[socket];
        if(cmd == std::byte{0x01}) {   // OPEN
            ++opens;
            if(hardResets < openAfterPulses) { return; }
            if(socket == 0 && (regs[snMr] & std::byte{0x0f}) == modeMacRaw) {
                regs[snSr] = sockMacRaw;
            }
            if(socket == 0) {
                putWord(regs, snTxRd, pointerAfterOpen);
                putWord(regs, snTxWr, pointerAfterOpen);
                putWord(regs, snRxRd, pointerAfterOpen);
                rxWritePointer = pointerAfterOpen;
                rxNotified_    = pointerAfterOpen;
            }
        } else if(cmd == std::byte{0x10}) {   // CLOSE
            regs[snSr] = std::byte{0};
        } else if(cmd == std::byte{0x20} && socket == 0) {   // SEND
            if(lostSends > 0) {
                --lostSends;
                return;
            }
            std::vector<std::byte> frame;
            // SEND transmits from Sn_TX_RD, and that stands at the start of a frame still going out (md l.1652). What a
            // chip does with a SEND it gets then the datasheet does not say: this is its text taken by the letter.
            if(goingOut()) {
                ++earlySends;
                putWord(regs, snTxRd, sentFrom.back());
            }
            auto       rd = word(regs, snTxRd);
            auto const wr = word(regs, snTxWr);
            while(rd != wr) {
                frame.push_back(txBuffer[rd & bufferMask]);
                rd = static_cast<std::uint16_t>(rd + 1);
            }
            sent.push_back(std::move(frame));
            sentFrom.push_back(word(regs, snTxRd));
            putWord(regs, snTxRd, wr);
            // The chip acts on the octet, not on the end of its CS frame, and the master may pause behind it for longer
            // than a short frame takes on the wire: with no wire time set the frame is out, its SEND_OK set, before
            // the next octet of the same request.
            looksLeft_ = outAfterLooks == 0 ? 0 : std::int64_t{outAfterLooks} + 1;
            if(wireTimePerOctet.count() != 0) {
                outAt_ = Clock::current + wireTimePerOctet * (sent.back().size() + wireOverhead);
            } else if(txRdStep != 0) {
                climbLeft_ = static_cast<std::uint16_t>(sent.back().size());
            } else if(looksLeft_ == 0) {
                frameIsOut();
            }
        } else if(cmd == std::byte{0x40}) {   // RECV: Sn_RX_RSR is computed from Sn_RX_RD
            ++receives;
            if(socket == 0) { rxNotified_ = word(regs, snRxRd); }
        }
    }
};

// The fake SPI master, in the shape the driver calls today. Completion is SYNCHRONOUS (the callback runs before the
// call returns): the driver's ordering is "the transfer has ended by the time the next command runs", and an
// immediate end satisfies it without a scheduler. Time passes per transfer at the wire rate, because the driver's
// loops are bounded by time budgets. With `foundByLook` it is a master with no completion interrupt instead.
struct Spi {
    enum class Result { failed, ok };

    struct Setup {
        int           mode{};
        std::uint32_t hz{};   // the Setup::hz the real masters keep: integer Hz
    };

    struct Lines {};

    /// The queued master's request, the fields the driver fills.
    struct Request {
        Setup                       setup{};
        Lines                       lines{};
        std::span<std::byte const>  command{};
        std::span<std::byte const>  tx{};
        std::span<std::byte>        rx{};
        std::function<void(Result)> callback{};
    };

    struct Core {
        static constexpr std::size_t callbackSize
          = 16;   // a pointer and a generation on a 64-bit host
    };

    // As the real masters take it: the ceiling as a frequency (SPIQueued::setup).
    static constexpr Setup setup(Kvasir::Hal::ClockMode mode,
                                 Kvasir::Units::Hertz   ceiling) {
        return Setup{static_cast<int>(mode), ceiling.numerical_value_in(Kvasir::Units::si::hertz)};
    }

    // The next N requests end `failed` (an overrun: the bytes went over the wire, the result says they cannot be
    // trusted).
    static inline int overrunNext{0};
    // The next N requests never complete on their own: the master's timeout (2 ms here, its 2 x wire + 2 ms) fails
    // them in turn().
    static inline int loseNext{0};
    // The next N submits are refused (no callback).
    static inline int refuseNext{0};
    // Not zero: a request loseNext takes completes `ok` this long after it went out (Clock's interrupt), unless the
    // master's timeout or a reset has ended it first - a completion that comes late, not never.
    static inline std::chrono::nanoseconds lateBy{0};
    // Requests to let pass before the three above apply: a fault placed inside a chain.
    static inline int faultAfter{0};
    // A master with no completion interrupt (the SAM's Sercom_SPIQueued, whose DMAC completion is polled): a request's
    // end is found only by a look - turn() or pollCompletion() - however long ago it came. A request with a command
    // and data behind it is two parts (QueueCore runs the command first, the data part from the look that found the
    // command's end), one without is one; a look finds a part's end once its wire time is over, at most one part per
    // look. Off, every end is found when it comes (inside submit(), as the polled path; completeLost() is the DMA
    // interrupt).
    static inline bool foundByLook{false};
    // With foundByLook: the data part of the next N requests with a command and data behind it never ends - the look
    // that found the command's end put it on the wire, and no look finds its end (nor does the master time it out
    // here); the driver's bus reset fails it.
    static inline int loseDataPartNext{0};

    // What the software takes to hand a request over, beside its octets.
    static inline std::chrono::nanoseconds perRequest{0};

    static inline int requests{0};      // accepted
    static inline int withCommand{0};   // of them: a header as `command` and data behind it
    static inline int commandOnly{0};   // of them: a command and nothing behind it
    static inline int refused{0};
    static inline int resets{0};
    static inline int timeouts{0};
    static inline int staleCallbacks{0};   // failed callbacks a reset() fired for a pending request
    static inline bool selectedOutsideRequest{false};   // a request arrived with CS high
    static inline int  submitsWhilePending{
      0};   // a request handed over before the previous one had ended

    static void clear() {
        overrunNext = loseNext = refuseNext = loseDataPartNext = faultAfter = 0;
        lateBy                                                              = {};
        perRequest                                                          = {};
        foundByLook                                                         = false;
        selectedOutsideRequest                                              = false;
        submitsWhilePending                                                 = 0;
        requests = withCommand = commandOnly = refused = resets = timeouts = staleCallbacks = 0;
        lost_                                                                               = false;
        onWire_                                                                             = false;
        partsLeft_                                                                          = 0;
        dataBytes_                                                                          = 0;
        partEndsAt_                                                                         = {};
        dataPartLost_                                                                       = false;
        dataPartAt_                                                                         = {};
        endsFound_                                                                          = 0;
        lostAt_                                                                             = {};
        submittedAt_                                                                        = {};
        pending_                                                                            = {};
    }

    static bool submit(Request const& r) {
        Clock::advance(perRequest);
        Chip::beginRequest();
        submittedAt_           = Clock::current;
        bool const faultsApply = faultAfter == 0;
        if(faultAfter > 0) { --faultAfter; }
        if((r.command.empty() && r.tx.empty() && r.rx.empty()) || (faultsApply && refuseNext > 0)) {
            if(faultsApply && refuseNext > 0) { --refuseNext; }
            ++refused;
            return false;
        }
        ++requests;
        if(!Chip::selected) { selectedOutsideRequest = true; }
        if(lost_ || onWire_) { ++submitsWhilePending; }
        if(!r.command.empty()) { (r.tx.empty() && r.rx.empty() ? commandOnly : withCommand) += 1; }
        Chip::clockOut(r.command);
        if(!r.tx.empty()) { Chip::clockOut(r.tx); }
        if(!r.rx.empty()) { Chip::clockIn(r.rx); }
        auto const bytes = r.command.size() + r.tx.size() + r.rx.size();
        Clock::advance(wireTime(bytes));
        if(faultsApply && loseNext > 0) {
            --loseNext;
            lost_    = true;
            lostAt_  = Clock::now();
            pending_ = r.callback;
            if(lateBy.count() != 0) {
                Clock::interruptAt = lostAt_ + lateBy;
                Clock::interrupt   = &completeLost;
            }
            return true;
        }
        Result const res = faultsApply && overrunNext > 0 ? Result::failed : Result::ok;
        if(faultsApply && overrunNext > 0) { --overrunNext; }
        if(foundByLook) {   // over, and nobody knows yet
            bool const twoParts = !r.command.empty() && (!r.tx.empty() || !r.rx.empty());
            onWire_             = true;
            partsLeft_          = twoParts ? 2 : 1;
            dataBytes_          = twoParts ? bytes - r.command.size() : 0;
            partEndsAt_         = submittedAt_ + wireTime(twoParts ? r.command.size() : bytes);
            dataPartLost_       = twoParts && loseDataPartNext > 0;
            if(dataPartLost_) { --loseDataPartNext; }
            result_  = res;
            pending_ = r.callback;
            return true;
        }
        r.callback(res);   // as the polled path: inside submit()
        return true;
    }

    /// The look turn() starts with, alone: the end of the next part of the request on the wire, if there is one and
    /// its wire time is over. How many ends the looks found so far, as the queued master counts them.
    [[nodiscard]] static std::uint32_t pollCompletion() {
        if(!onWire_ || Clock::current < partEndsAt_) { return endsFound_; }
        ++endsFound_;
        if(--partsLeft_ > 0) {   // the command's: the data part goes on, from this look
            dataPartAt_ = Clock::current;
            partEndsAt_
              = dataPartLost_ ? Clock::time_point::max() : Clock::current + wireTime(dataBytes_);
            return endsFound_;
        }
        onWire_       = false;
        auto const cb = pending_;
        cb(result_);
        return endsFound_;
    }

    /// The master's loop step: the look, then a lost request times out.
    static void turn() {
        (void)pollCompletion();
        if(lost_ && Clock::now() - lostAt_ > std::chrono::milliseconds{2}) {
            lost_ = false;
            ++timeouts;
            auto const cb = pending_;
            cb(Result::failed);
        }
    }

    /// Every queued request fails, synchronously.
    static void reset() {
        ++resets;
        if(onWire_) {
            onWire_ = false;
            ++staleCallbacks;
            auto const cb = pending_;
            cb(Result::failed);
        }
        if(lost_) {
            lost_ = false;
            ++staleCallbacks;
            auto const cb = pending_;
            cb(Result::failed);
        }
    }

    /// The lost request completes after all: the completion that came while the application was away from poll().
    static void completeLost() {
        if(!lost_) { return; }
        lost_         = false;
        auto const cb = pending_;
        cb(Result::ok);
    }

    [[nodiscard]] static bool lostPending() { return lost_; }

    // A request over on the wire whose end no look has found yet (foundByLook), and how many of its parts are left.
    [[nodiscard]] static bool onWire() { return onWire_; }

    [[nodiscard]] static int partsLeft() { return partsLeft_; }

    // When the last look that found a command's end put the data part behind it on the wire.
    [[nodiscard]] static Clock::time_point dataPartAt() { return dataPartAt_; }

    // When the last lost request went out; the clock's start if none was lost.
    [[nodiscard]] static Clock::time_point lostAt() { return lostAt_; }

    // When the last request was handed over: the clock as submit() found it, before the wire time.
    [[nodiscard]] static Clock::time_point submittedAt() { return submittedAt_; }

private:
    // ~41.67 MHz, the SPI clock this models: one byte ~0.19 us.
    static std::chrono::microseconds wireTime(std::size_t bytes) {
        return std::chrono::microseconds{static_cast<long>((bytes * 8 * 1000) / 41670) + 1};
    }

    static inline bool                        lost_{false};
    static inline bool                        onWire_{false};
    static inline int                         partsLeft_{0};
    static inline std::size_t                 dataBytes_{0};
    static inline Clock::time_point           partEndsAt_{};
    static inline bool                        dataPartLost_{false};
    static inline Clock::time_point           dataPartAt_{};
    static inline std::uint32_t               endsFound_{0};
    static inline Result                      result_{Result::ok};
    static inline Clock::time_point           lostAt_{};
    static inline Clock::time_point           submittedAt_{};
    static inline std::function<void(Result)> pending_{};
};

struct ChipSelect {
    static void drive(bool high) { Chip::chipSelect(high); }
};

struct Reset {
    static void drive(bool high) { Chip::resetPin(high); }
};

template<typename Pin>
struct Action {
    bool level;
};

template<typename Pin>
[[nodiscard]] constexpr Action<Pin> set(Pin) {
    return {true};
}

template<typename Pin>
[[nodiscard]] constexpr Action<Pin> clear(Pin) {
    return {false};
}

template<typename... Pins>
void apply(Action<Pins>... actions) {
    (Pins::drive(actions.level), ...);
}

}   // namespace W5500Test

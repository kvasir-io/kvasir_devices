#pragma once
// Enough of a board, and of a CH390, to run Ch390Raw on the host.
//
// The driver talks to the chip through an SPI master, a chip-select pin and a clock. This header gives it all
// three: a fake queued SPI master of the shape the driver calls (kvasir_devices SPI/QueuedFront.hpp: `Request`,
// `Result`, `submit`, `reset`, `turn`, `setup`, `Core::callbackSize`), a pin, a manually advanced clock - and a
// register-level model of the chip behind the bus, because every access is addressed and a scripted reply would have
// to know the driver's own sequence to be right.
//
// THE MODEL DOES NOT INCLUDE Ch390Registers.hpp. Its addresses, bit positions and reset values are written out here
// from the datasheet, so that a wrong constant in the driver's header meets a right one here and a test goes red;
// sharing the header would make the two agree by construction.
//
// The chip model (WCH CH390 datasheet CH390DS1 V1.8; "DS 5.2" = its section 5.2):
//   * a frame is CS low ... CS high; its first byte is the command: bit 7 the opcode (1 = write), bits 6:0 the
//     register; one data byte follows for a register, as many as are clocked for the two memory registers 72h
//     (read) and 78h (write) (DS 8.1);
//   * reset values from DS Table 5-1; NCR.RST (00h bit 0) resets the registers and reads back 0 (DS 5.1); after a
//     reset GPR.PHYPD (1Fh bit 0) is 1 and the PHY is off until it is written 0 (DS 5.19);
//   * VID 1C00h at 28h/29h, PID 9151h at 2Ah/2Bh, CHIPR 2Bh at 2Ch (DS 5.22 - 5.24) while the chip "answers";
//   * NSR (01h): bit 7 SPEED (1 = 10 Mbit), bit 6 LINKST, bit 1 RXOV, bit 0 RXRDY (a packet is in the receive
//     memory); NCR bit 3 FDX the PHY's duplex (DS 5.2, 5.1). RXOV is read-only, "1 = overflow, 0 = non-overflow"
//     (DS 5.2), with no word on what ends it: on the part it goes back to 0 by itself as the ring is read, without
//     a reset of the addresses. Modelled: as soon as a frame as long as the one refused fits again;
//   * 16 KiB of memory: 0000h-0BFFh for transmission, 0C00h-3FFFh the receive ring (DS 8.3). The host's read address
//     (MRRL/MRRH, 74h/75h) and write address (MWRL/MWRH, 7Ah/7Bh) count up per byte and return to the start of
//     their area ONLY while IMR.PAR (7Fh bit 7) is set (DS 5.51) - without it they run on into the other area;
//     setting PAR puts 0Ch into MRRH (DS 5.45);
//   * MPTRCR (55h): bit 0 resets the receive addresses, bit 1 the transmit addresses to 0; both read 0 again (DS
//     5.40); the chip's own receive write address reads at RWPAL/RWPAH (24h/25h, DS 5.21) and goes to 0C00h. To
//     what the reset puts the host's read address DS 5.40 does not say: modelled as the register's default, 0000h
//     (Table 5-1, MRRL/MRRH 00h), so the driver must put it at 0C00h itself - the vendor's reset writes MRRH 0Ch
//     right after it (CH390EVT CH390.c, ch390_reset_rx_ptr), bring-up's IMR.PAR does it (DS 5.45). On the part the
//     read address read 0C00h after that whole sequence, which does not tell what the reset alone does;
//   * a received record is 01h, a status byte laid out as RSR (DS 5.7), the length low and high, the frame, and its
//     4-byte frame check sequence, which the length counts (DS 8.5);
//   * transmission: the data written through 78h, the length in TXPLL/TXPLH (7Ch/7Dh), TCR.TXREQ (02h bit 0) set;
//     the chip sends that many bytes from its transmit read address and clears TXREQ (DS 8.4, 5.3);
//   * ISR (7Eh) and the three status bits of NSR clear by writing 1 (DS 5.50, 5.2); ALNCR (4Ah) clears on any write
//     (DS 5.34);
//   * ROCR (07h) counts the frames dropped while the receive memory was full and is cleared by reading it
//     (DS 5.8). NOT as the datasheet has it (seven bits, one count per two frames, bit 7 a run-over flag): the part
//     counts every such frame in all eight bits and wraps - seen on it with bursts of known size.
// From the manufacturer's reference driver, not the datasheet: MRCMDX (70h, read without moving the address) returns
// on its first read what the chip latched at the previous access, and the byte at the read address on the second;
// and that byte is 00h behind the last record the chip stored - the driver's "no packet" - so the chip writes a 00h
// at the place its next record will start, with every record.
// Seen on the part, in neither: a reset of the addresses (MPTRCR, and the software reset is modelled alike) moves
// the addresses and NOTHING ELSE - the memory keeps its contents and no 00h is written at 0C00h. After a reset the
// byte under the read address is therefore whatever was there: the 01h of an old record, or a byte from the middle
// of an old frame once the ring has wrapped. And NSR.RXRDY reads 1 exactly while the read address is not where the
// chip's write address is - also after the read address has been walked along old records, with no new one stored.
// And a reset of the receive addresses issued while a frame arrives - which switching reception off does not stop -
// does not put the write address at 0C00h: it reads the count of that frame's octets that came after the reset,
// below the ring, stays there, and goes up by a record with the next frame stored (`resetsDuringAFrame`). A
// further reset, with no frame arriving, puts it at 0C00h. And NSR.RXRDY can read 1 over an empty ring - both
// addresses at the same place, 00h under them - turn after turn, where traffic has just stopped
// (`readyFlagStuckHigh`); it was not seen again once the addresses had been reset, which is all that is known of
// what ends it.
// And a memory write (78h) whose SPI frame ends inside a byte can be taken short: under a transmit flood the chip's
// bus error counter (ALNCR, DS 5.34) moved by 3 and its write address (MWRL/MWRH) stood 287 bytes behind the
// lengths of the frames written since the last reset of the transmit addresses, and stayed so, while the
// transmit read address (TRPAL/TRPAH, DS 5.20) went on where those lengths put it - every frame after that was
// written in one place and sent from another (`shortMemoryWrite`).
// The internal PHY's registers are a table reached through EPAR/EPDRL/EPDRH/EPCR (DS 5.12 - 5.14): EPCR = EPOS +
// ERPRR reads one, EPOS + ERPRW writes one, ERRE reads 1 for `phyBusyReads` reads after either; a write of BMCR
// (00h, CH182DS1 5.1) with bit 9 counts a restart of the negotiation, which clears the bit.
// Flow control (`partnerPaused`): with FCR.TXPEN on a full-duplex link the chip sends a pause frame of FFFFh quanta
// when the free receive memory is below FCTR's HWOT KiB, and behind it one of 0000h, the resume, when it is above
// LWOT KiB again (DS 5.10); FCR.TXP0 and TXPF send either at once and clear by themselves (DS 5.11). A quantum is
// 512 bit times (IEEE 802.3 Annex 31B). A reset of the receive addresses sends a pause frame too, over a ring as
// good as empty, and no resume behind it: DS 5.40 does not say so, it was seen on the part, where one such reset
// stopped the partner for 335 ms.
// It does not model timing, the negotiation itself, wake-up, the checksum offloads, or what a register access with
// more than one data byte does (the datasheet does not say; the model counts such frames instead).
//
// The pin actions (`apply`, `set`, `clear`) live in this namespace and are found by ADL from the pin type, which is
// how the driver's unqualified `apply(clear(Cs{}))` binds to them.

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

namespace Ch390Test {

// A manually advanced clock: the driver's deadlines then depend on what the test does, not on wall time. Each read
// costs 50 ns, as the code around a real clock read does: the driver spins on `now()` while a transfer is in flight
// (processCommandQ's budget), and with a clock that stood still a lost completion would spin for ever here while it
// is bounded on a board.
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

    // The pause after a deselect: nothing to wait for on a host.
    template<typename Duration,
             int Count>
    static void delay() {}
};

struct Chip {
    static constexpr std::size_t   memoryBytes  = 0x4000;
    static constexpr std::uint16_t transmitEnd  = 0x0C00;   // one past the transmit area
    static constexpr std::uint16_t receiveBegin = 0x0C00;
    static constexpr std::uint16_t receiveEnd   = 0x4000;   // one past the receive ring
    static constexpr std::size_t   receiveBytes = receiveEnd - receiveBegin;
    static constexpr std::size_t   headerBytes  = 4;
    static constexpr std::size_t   checkBytes   = 4;

    // Register addresses the model acts on (DS Table 5-1, the H/D column).
    static constexpr std::uint8_t ncr    = 0x00;
    static constexpr std::uint8_t nsr    = 0x01;
    static constexpr std::uint8_t tcr    = 0x02;
    static constexpr std::uint8_t rcr    = 0x05;
    static constexpr std::uint8_t rsr    = 0x06;
    static constexpr std::uint8_t rocr   = 0x07;
    static constexpr std::uint8_t fctr   = 0x09;
    static constexpr std::uint8_t fcr    = 0x0A;
    static constexpr std::uint8_t par    = 0x10;
    static constexpr std::uint8_t mar    = 0x16;
    static constexpr std::uint8_t epcr   = 0x0B;
    static constexpr std::uint8_t epar   = 0x0C;
    static constexpr std::uint8_t epdrl  = 0x0D;
    static constexpr std::uint8_t epdrh  = 0x0E;
    static constexpr std::uint8_t gpr    = 0x1F;
    static constexpr std::uint8_t vidl   = 0x28;
    static constexpr std::uint8_t pidl   = 0x2A;
    static constexpr std::uint8_t chipr  = 0x2C;
    static constexpr std::uint8_t alncr  = 0x4A;
    static constexpr std::uint8_t rlencr = 0x52;
    static constexpr std::uint8_t mptrcr = 0x55;
    static constexpr std::uint8_t mrcmdx = 0x70;
    static constexpr std::uint8_t mrcmd  = 0x72;
    static constexpr std::uint8_t mrrl   = 0x74;
    static constexpr std::uint8_t mrrh   = 0x75;
    static constexpr std::uint8_t mwcmd  = 0x78;
    static constexpr std::uint8_t mwrl   = 0x7A;
    static constexpr std::uint8_t mwrh   = 0x7B;
    static constexpr std::uint8_t txpll  = 0x7C;
    static constexpr std::uint8_t txplh  = 0x7D;
    static constexpr std::uint8_t isr    = 0x7E;
    static constexpr std::uint8_t imr    = 0x7F;

    // ----- what the test sets ------------------------------------------------
    static inline bool answers{
      true};   // false: every read returns `silentByte`, as with no chip on the bus
    static inline std::byte     silentByte{0};   // what a bus without the chip reads: 00h, or FFh
    static inline std::uint16_t productId{0x9151};
    static inline bool          linkUp{true};
    static inline bool          speed10{false};
    static inline bool          fullDuplex{true};
    static inline bool          readyFlagStuckLow{false};   // NSR.RXRDY reads 0 whatever waits
    // ... and reads 1 whatever waits, until the receive addresses are reset.
    static inline bool readyFlagStuckHigh{false};
    static inline bool holdTransmit{false};         // TXREQ never clears
    static inline bool transmitterStopped{false};   // the same, until NCR.RST
    static inline bool deaf{false};                 // no frame on the wire is taken, until NCR.RST
    static inline int  transmitBusyReads{0};     // TXREQ reads set this many times after a request
    static inline std::uint8_t alignErrors{0};   // what ALNCR reads
    // NSR.RXOV stays set whatever is read, and through a reset of the receive addresses.
    static inline bool overflowSticks{false};
    // The next memory write frame stores this many of its first data bytes nowhere and does not move the write
    // address for them, and counts a bus error (header comment).
    static inline int shortMemoryWrite{0};
    // This many resets of the receive addresses meet a frame that is arriving, and this many of its octets come
    // after the reset: where the write address stands then (header comment).
    static inline int           resetsDuringAFrame{0};
    static inline std::uint16_t octetsAfterTheReset{0x0185};
    // The internal PHY's registers, as EPCR/EPAR/EPDR reach them (DS 5.12 - 5.14); the defaults of CH182DS1
    // Table 5-1, and 10h with bit 9 set (undocumented; the vendor driver reads it). An access reads EPCR.ERRE set
    // this many times before it is done.
    static inline std::array<std::uint16_t, 32> phy{};
    static inline int                           phyBusyReads{2};

    struct PhyWritten {
        std::uint8_t  reg;
        std::uint16_t value;
        bool          phyOn;   // GPR.PHYPD was 0
    };

    // ----- what the test reads -----------------------------------------------
    static inline std::array<std::byte, 0x80>        registers{};
    static inline std::array<std::byte, memoryBytes> memory{};
    static inline std::uint16_t                      readAddress{};    // MRRL/MRRH
    static inline std::uint16_t                      writeAddress{};   // MWRL/MWRH
    static inline std::uint16_t receiveWrite{};   // where the next record goes (RWPAL/H)
    static inline std::uint16_t transmitRead{};   // where the next frame is sent from
    static inline bool          overflowed{false};
    static inline std::size_t   refusedRecord{0};   // as long as the last one there was no room for
    static inline std::uint8_t  overflowCount{0};   // ROCR
    static inline bool          pauseSent{false};   // for HWOT: the resume of LWOT is still to come
    static inline Clock::time_point
      partnerPausedUntil{};   // the pause time of the last pause frame
    static inline std::vector<std::vector<std::byte>> sent{};   // one entry per TXREQ
    static inline std::vector<std::uint16_t>
      sentFrom{};   // the transmit read address at each TXREQ
    static inline std::array<std::uint8_t, memoryBytes>
                      memoryReads{};   // reads through 72h per byte
    static inline int softResets{};
    static inline int
      resetCommands{};   // NCR.RST writes on the bus, whether or not a chip is there
    static inline int receivePointerResets{};    // MPTRCR bit 0 writes
    static inline int transmitPointerResets{};   // MPTRCR bit 1 writes
    static inline int overlappingRequests{};     // TXREQ set while the previous one was pending
    static inline int registerBursts{};          // register frames with more than one data byte
    static inline int
      droppedOnTheWire{};         // frames receive() refused: reception off, link down, ring full
    static inline int frames{};   // CS frames seen

    // The PHY: accesses started through EPCR.ERPRR, and through EPCR.ERPRW in order; either with EPAR's PHY address
    // not 01; EPCR's command cleared while ERRE still read 1; BMCR bit 9 written, and ANAR then.
    static inline int                     phyReads{};
    static inline std::vector<PhyWritten> phyWrites{};
    static inline int                     phyWrongAddress{};
    static inline int                     phyCutShort{};
    static inline int                     negotiationRestarts{};
    static inline std::uint16_t           advertisedAtRestart{};
    static inline int                     phyBusyLeft{};
    static inline std::array<int, 0x80>   reads{};   // register reads, per register

    // ----- the frame on the bus ----------------------------------------------
    static inline bool         selected{false};
    static inline bool         haveCommand{false};
    static inline bool         writing{false};
    static inline std::uint8_t address{};
    static inline int          dataBytes{};
    static inline std::byte    latch{};   // what the last memory access left behind
    static inline bool         requestPending{false};
    static inline bool         requestCompleting{false};
    static inline int          busyReadsLeft{0};

    static void clear() {
        answers             = true;
        silentByte          = std::byte{0};
        productId           = 0x9151;
        linkUp              = true;
        speed10             = false;
        fullDuplex          = true;
        readyFlagStuckLow   = false;
        readyFlagStuckHigh  = false;
        holdTransmit        = false;
        transmitterStopped  = false;
        deaf                = false;
        transmitBusyReads   = 0;
        alignErrors         = 0;
        overflowSticks      = false;
        shortMemoryWrite    = 0;
        resetsDuringAFrame  = 0;
        octetsAfterTheReset = 0x0185;
        phy.fill(0);
        phy[0x00]       = 0x3100;
        phy[0x01]       = 0x7849;
        phy[0x04]       = 0x01E1;   // ANAR (DS Table 7-1)
        phy[0x10]       = 0x0200;
        phyBusyReads    = 2;
        phyReads        = 0;
        phyWrongAddress = 0;
        phyCutShort     = 0;
        phyWrites.clear();
        negotiationRestarts = 0;
        advertisedAtRestart = 0;
        sent.clear();
        sentFrom.clear();
        softResets            = 0;
        resetCommands         = 0;
        receivePointerResets  = 0;
        transmitPointerResets = 0;
        overlappingRequests   = 0;
        registerBursts        = 0;
        droppedOnTheWire      = 0;
        frames                = 0;
        reads.fill(0);
        partnerPausedUntil = {};
        selected           = false;
        memory.fill(std::byte{0});
        resetRegisters();
    }

    // The register defaults of DS Table 5-1, and the memory addresses after a reset: transmission from 0 (DS 8.4),
    // reception into 0C00h (DS 8.5), the host's read and write addresses 0 (DS 5.45, 5.48).
    static void resetRegisters() {
        registers.fill(std::byte{0});
        registers[0x08] = std::byte{0x37};   // BPTR
        registers[0x09] = std::byte{0x38};   // FCTR
        registers[0x0C] = std::byte{0x40};   // EPAR
        registers[0x1E] = std::byte{0x71};   // GPCR
        registers[gpr]  = std::byte{0x01};   // GPR: PHYPD = 1, the PHY is off
        registers[0x38] = std::byte{0x44};   // SBCR
        // PAR: the chip's own address (DS 5.16); the driver writes the application's over it.
        registers[par]     = std::byte{0x02};
        registers[par + 1] = std::byte{0x11};
        registers[par + 2] = std::byte{0x22};
        registers[par + 3] = std::byte{0x33};
        registers[par + 4] = std::byte{0x44};
        registers[par + 5] = std::byte{0x55};
        readAddress        = 0;
        writeAddress       = 0;
        receiveWrite       = receiveBegin;
        transmitRead       = 0;
        overflowed         = false;
        refusedRecord      = 0;
        pauseSent          = false;
        overflowCount      = 0;
        requestPending     = false;
        requestCompleting  = false;
        busyReadsLeft      = 0;
        phyBusyLeft        = 0;
        latch              = std::byte{0};
        memoryReads.fill(0);
    }

    [[nodiscard]] static bool pointerAutoReturn() {
        return (registers[imr] & std::byte{0x80}) != std::byte{0};
    }

    [[nodiscard]] static bool phyOn() { return (registers[gpr] & std::byte{0x01}) == std::byte{0}; }

    [[nodiscard]] static bool receiving() {
        return (registers[rcr] & std::byte{0x01}) != std::byte{0};
    }

    // Bytes waiting in the receive ring between the host's read address and the chip's write address.
    [[nodiscard]] static std::size_t waiting() {
        if(readAddress < receiveBegin || receiveWrite < receiveBegin) { return 0; }
        return (static_cast<std::size_t>(receiveWrite) + receiveBytes - readAddress) % receiveBytes;
    }

    [[nodiscard]] static bool roomFor(std::size_t record) {
        return waiting() + record < receiveBytes;
    }

    // Flow control, see the header comment.
    [[nodiscard]] static bool partnerPaused() { return Clock::current < partnerPausedUntil; }

    static void sendPause() {
        partnerPausedUntil
          = Clock::current + 0xFFFF * std::chrono::nanoseconds{speed10 ? 51'200 : 5'120};
    }

    static void sendResume() { partnerPausedUntil = Clock::current; }

    [[nodiscard]] static bool sendsPauses() {
        return fullDuplex && (registers[fcr] & std::byte{0x20}) != std::byte{0};
    }

    static void watchFreeMemory() {
        if(!sendsPauses()) { return; }
        std::size_t const free       = receiveBytes - waiting();
        auto const        thresholds = std::to_integer<std::size_t>(registers[fctr]);
        if(!pauseSent && free < (thresholds >> 4U) * 1024) {
            sendPause();
            pauseSent = true;
        } else if(pauseSent && free > (thresholds & 0x0FU) * 1024) {
            sendResume();
            pauseSent = false;
        }
    }

    // NSR.RXRDY: the read address is not where the chip's write address is (header comment) - also with the write
    // address below the ring, where nothing the host could read waits.
    [[nodiscard]] static bool saysReady() {
        return receiveWrite < receiveBegin ? readAddress >= receiveBegin : waiting() != 0;
    }

    // IEEE 802.3 frame check sequence: CRC-32, polynomial EDB88320h (reflected), initial value and final complement
    // all ones, sent least significant byte first.
    [[nodiscard]] static std::uint32_t frameCheck(std::span<std::byte const> frame) {
        std::uint32_t crc = 0xFFFFFFFFU;
        for(auto const b : frame) {
            crc ^= std::to_integer<std::uint32_t>(b);
            for(int i = 0; i < 8; ++i) { crc = (crc >> 1U) ^ ((crc & 1U) != 0 ? 0xEDB88320U : 0U); }
        }
        return ~crc;
    }

    // One byte where the chip writes next. Its address returns to the ring's start at the ring's end; from below the
    // ring (a reset that met an arriving frame, header comment) it runs up through the transmit area into the ring.
    static void put(std::byte b) {
        memory[receiveWrite] = b;
        ++receiveWrite;
        if(receiveWrite == receiveEnd) { receiveWrite = receiveBegin; }
    }

    // A frame arrives from the wire: its record goes into the receive ring - unless reception is off, the PHY is off
    // or the link is down, and unless the ring has no room for it, which is an overflow (DS 5.2 RXOV, 5.50 ROS).
    static bool receive(std::span<std::byte const> frame,
                        std::byte                  status = std::byte{0}) {
        if(!answers || deaf || !receiving() || !phyOn() || !linkUp) {
            ++droppedOnTheWire;
            return false;
        }
        std::size_t const record = headerBytes + frame.size() + checkBytes;
        if(!roomFor(record)) {
            overflowed    = true;
            refusedRecord = record;
            registers[isr] |= std::byte{0x04};
            ++droppedOnTheWire;
            // ROCR: every dropped frame, eight bits, wrapping (header comment).
            overflowCount = static_cast<std::uint8_t>(overflowCount + 1U);
            return false;
        }
        std::size_t const length = frame.size() + checkBytes;
        put(std::byte{0x01});
        put(status);
        put(static_cast<std::byte>(length & 0xFFU));
        put(static_cast<std::byte>(length >> 8U));
        for(auto const b : frame) { put(b); }
        auto const check = frameCheck(frame);
        for(unsigned i = 0; i < 4; ++i) {
            put(static_cast<std::byte>((check >> (8U * i)) & 0xFFU));
        }
        memory[receiveWrite] = std::byte{0};   // "no packet" where the next record will start
        registers[isr] |= std::byte{0x01};
        watchFreeMemory();
        return true;
    }

    // ----- the pin -----------------------------------------------------------
    static void chipSelect(bool high) {
        if(!high && !selected) {
            selected    = true;
            haveCommand = false;
            dataBytes   = 0;
            ++frames;
        } else if(high && selected) {
            selected = false;
            if(haveCommand && !isMemory(address) && dataBytes > 1) { ++registerBursts; }
            if(requestCompleting) {
                requestCompleting = false;
                if(!holding()) { busyReadsLeft = transmitBusyReads; }
            }
        }
    }

    // ----- bytes on the bus --------------------------------------------------
    static void clockOut(std::span<std::byte const> mosi) {
        if(!selected) { return; }
        for(auto const b : mosi) {
            if(takeCommand(b)) { continue; }
            ++dataBytes;
            if(writing && address == ncr && dataBytes == 1 && (b & std::byte{0x01}) != std::byte{0})
            {
                ++resetCommands;
            }
            if(writing && answers) { store(b); }
        }
    }

    static void clockIn(std::span<std::byte> miso) {
        for(auto& b : miso) {
            b = silentByte;
            if(!selected) { continue; }
            if(takeCommand(std::byte{0xFF})) { continue; }
            ++dataBytes;
            if(!writing && answers) { b = load(); }
        }
    }

private:
    [[nodiscard]] static bool isMemory(std::uint8_t reg) { return reg == mrcmd || reg == mwcmd; }

    static bool takeCommand(std::byte b) {
        if(haveCommand) { return false; }
        haveCommand = true;
        writing     = (b & std::byte{0x80}) != std::byte{0};
        address     = static_cast<std::uint8_t>(std::to_integer<unsigned>(b) & 0x7FU);
        return true;
    }

    static void advanceRead() {
        ++readAddress;
        if(pointerAutoReturn() && readAddress == receiveEnd) { readAddress = receiveBegin; }
        readAddress = static_cast<std::uint16_t>(readAddress % memoryBytes);
        if(!overflowSticks && roomFor(refusedRecord)) { overflowed = false; }   // header comment
        watchFreeMemory();
    }

    static void advanceWrite() {
        ++writeAddress;
        if(pointerAutoReturn() && writeAddress == transmitEnd) { writeAddress = 0; }
        writeAddress = static_cast<std::uint16_t>(writeAddress % memoryBytes);
    }

    static void writePhy() {
        if((registers[epar] & std::byte{0xC0}) != std::byte{0x40}) { ++phyWrongAddress; }
        auto const reg
          = static_cast<std::uint8_t>(std::to_integer<unsigned>(registers[epar]) & 0x1FU);
        std::uint16_t value
          = static_cast<std::uint16_t>(std::to_integer<unsigned>(registers[epdrl])
                                       | (std::to_integer<unsigned>(registers[epdrh]) << 8U));
        phyWrites.push_back(PhyWritten{reg, value, phyOn()});
        if(reg == 0x00 && (value & 0x0200U) != 0) {
            ++negotiationRestarts;
            advertisedAtRestart = phy[0x04];
            value               = static_cast<std::uint16_t>(value & ~0x0200U);
        }
        phy[reg]    = value;
        phyBusyLeft = phyBusyReads;
    }

    [[nodiscard]] static bool holding() { return holdTransmit || transmitterStopped; }

    static void softReset() {
        ++softResets;
        resetRegisters();
        transmitterStopped = false;
        deaf               = false;
        resetsDuringAFrame = 0;
    }

    static void transmit() {
        if(requestPending) { ++overlappingRequests; }
        std::size_t const      length = std::to_integer<std::size_t>(registers[txpll])
                                      | (std::to_integer<std::size_t>(registers[txplh]) << 8U);
        std::vector<std::byte> frame;
        frame.reserve(length);
        sentFrom.push_back(transmitRead);
        for(std::size_t i = 0; i < length; ++i) {
            frame.push_back(memory[transmitRead]);
            ++transmitRead;
            if(transmitRead == transmitEnd) { transmitRead = 0; }
        }
        sent.push_back(std::move(frame));
        requestPending = true;
        requestCompleting
          = true;   // the frame leaves once the CS frame that asked for it has ended
    }

    static void store(std::byte b) {
        if(address == mwcmd && shortMemoryWrite > 0) {
            if(dataBytes == 1) { alignErrors = static_cast<std::uint8_t>(alignErrors + 1U); }
            --shortMemoryWrite;
            return;
        }
        if(address == mwcmd) {
            memory[writeAddress] = b;
            latch                = b;
            advanceWrite();
            return;
        }
        if(dataBytes > 1) {
            return;
        }   // a register takes one data byte; what more would do is not specified
        switch(address) {
        case ncr:
            if((b & std::byte{0x01}) != std::byte{0}) {
                softReset();
                return;
            }
            registers[ncr]
              = b
              & std::byte{
                0x46};   // WAKEEN, MACPD and LBK are writable; RST reads 0, FDX is read-only
            return;
        case nsr:   // WAKEST, TX2END, TX1END clear by writing 1
            registers[nsr] &= ~(b & std::byte{0x2C});
            return;
        case tcr:
            registers[tcr] = b & std::byte{0x5E};
            if((b & std::byte{0x01}) != std::byte{0}) { transmit(); }
            return;
        case fcr:
            registers[fcr]
              = b & std::byte{0x39};   // TXP0 and TXPF clear by themselves, RXPS and RXPCS are read
            if((b & std::byte{0x80}) != std::byte{0}) { sendResume(); }
            if((b & std::byte{0x40}) != std::byte{0}) { sendPause(); }
            return;
        case alncr: alignErrors = 0; return;
        case epcr:
            if(phyBusyLeft > 0 && (b & std::byte{0x06}) == std::byte{0}) { ++phyCutShort; }
            registers[epcr] = b & std::byte{0x3E};
            // EPOS + ERPRR: the PHY register EPAR names into EPDRL/EPDRH, ERRE set while the access runs.
            if((b & std::byte{0x0C}) == std::byte{0x0C}) {
                ++phyReads;
                if((registers[epar] & std::byte{0xC0}) != std::byte{0x40}) { ++phyWrongAddress; }
                auto const value = phy[std::to_integer<unsigned>(registers[epar]) & 0x1FU];
                registers[epdrl] = static_cast<std::byte>(value & 0xFFU);
                registers[epdrh] = static_cast<std::byte>(value >> 8U);
                phyBusyLeft      = phyBusyReads;
            }
            // EPOS + ERPRW: EPDRL/EPDRH into the PHY register EPAR names.
            if((b & std::byte{0x0A}) == std::byte{0x0A}) { writePhy(); }
            return;
        case mptrcr:
            if((b & std::byte{0x01}) != std::byte{0}) {
                ++receivePointerResets;
                // The addresses, not the memory: what the ring held stays where it was (header comment). The read
                // address to its default, not to the ring (header comment).
                readAddress        = 0;
                readyFlagStuckHigh = false;
                // A frame that is arriving goes on arriving, and the write address ends where its octets after the
                // reset put it, counted from 0000h (header comment).
                if(resetsDuringAFrame > 0) {
                    --resetsDuringAFrame;
                    receiveWrite = octetsAfterTheReset;
                } else {
                    receiveWrite = receiveBegin;
                }
                if(!overflowSticks) { overflowed = false; }
                if(sendsPauses()) { sendPause(); }   // and no resume behind it (header comment)
                pauseSent = false;
            }
            if((b & std::byte{0x02}) != std::byte{0}) {
                ++transmitPointerResets;
                writeAddress = 0;
                transmitRead = 0;
            }
            return;
        // The addresses are 14 bits wide: the memory is 16 KiB.
        case mrrl:
            readAddress
              = static_cast<std::uint16_t>((readAddress & 0xFF00U) | std::to_integer<unsigned>(b));
            return;
        case mrrh:
            readAddress = static_cast<std::uint16_t>(
              ((readAddress & 0x00FFU) | (std::to_integer<unsigned>(b) << 8U)) % memoryBytes);
            return;
        case mwrl:
            writeAddress
              = static_cast<std::uint16_t>((writeAddress & 0xFF00U) | std::to_integer<unsigned>(b));
            return;
        case mwrh:
            writeAddress = static_cast<std::uint16_t>(
              ((writeAddress & 0x00FFU) | (std::to_integer<unsigned>(b) << 8U)) % memoryBytes);
            return;
        case isr: registers[isr] &= ~b; return;
        case imr:
            registers[imr] = b;
            // "It will be set to 0Ch, when IMR bit7 = 1" (DS 5.45, of MRRH).
            if(pointerAutoReturn()) {
                readAddress = static_cast<std::uint16_t>(receiveBegin | (readAddress & 0x00FFU));
            }
            return;
        case vidl:
        case vidl + 1:
        case pidl:
        case pidl + 1:
        case chipr:
        case mrcmdx:
        case mrcmd:    return;   // read-only
        default:       registers[address] = b; return;
        }
    }

    [[nodiscard]] static std::byte load() {
        if(address == mrcmd) {
            auto const b = memory[readAddress];
            ++memoryReads[readAddress];
            latch = b;
            advanceRead();
            return b;
        }
        if(dataBytes > 1) { return std::byte{0}; }   // see store()
        ++reads[address];
        switch(address) {
        case mrcmdx:
            {
                // The stale latch first, then the byte at the read address (see the header comment).
                auto const out = latch;
                latch          = memory[readAddress];
                return out;
            }
        case ncr:
            {
                auto b = registers[ncr];
                if(fullDuplex && linkUp && phyOn()) { b |= std::byte{0x08}; }
                return b;
            }
        case nsr:
            {
                auto b = registers[nsr];
                if(linkUp && phyOn()) {
                    b |= std::byte{0x40};
                    if(speed10) { b |= std::byte{0x80}; }
                }
                if(overflowed) { b |= std::byte{0x02}; }
                if((saysReady() || readyFlagStuckHigh) && !readyFlagStuckLow) {
                    b |= std::byte{0x01};
                }
                return b;
            }
        case tcr:
            {
                auto b = registers[tcr];
                if(requestPending) {
                    if(!holding() && !requestCompleting) {
                        if(busyReadsLeft > 0) {
                            --busyReadsLeft;
                        } else {
                            requestPending = false;
                        }
                    }
                }
                if(requestPending) { b |= std::byte{0x01}; }
                return b;
            }
        case rsr: return overflowed ? std::byte{0x01} : std::byte{0};
        case rocr:
            {
                auto const out = static_cast<std::byte>(overflowCount);
                overflowCount  = 0;   // cleared by the read
                return out;
            }
        case vidl:     return std::byte{0x00};
        case vidl + 1: return std::byte{0x1C};
        case pidl:     return static_cast<std::byte>(productId & 0xFFU);
        case pidl + 1: return static_cast<std::byte>(productId >> 8U);
        case chipr:    return std::byte{0x2B};
        case alncr:    return static_cast<std::byte>(alignErrors);
        case mptrcr:   return std::byte{0};
        case epcr:
            if(phyBusyLeft > 0) {
                --phyBusyLeft;
                return registers[epcr] | std::byte{0x01};
            }
            return registers[epcr];
        case epdrl:
        case epdrh:
            // Before the access is done EPDR holds nothing yet.
            return phyBusyLeft > 0 ? std::byte{0xEE} : registers[address];
        case mrrl: return static_cast<std::byte>(readAddress & 0xFFU);
        case mrrh: return static_cast<std::byte>(readAddress >> 8U);
        case mwrl: return static_cast<std::byte>(writeAddress & 0xFFU);
        case mwrh: return static_cast<std::byte>(writeAddress >> 8U);
        case 0x22: return static_cast<std::byte>(transmitRead & 0xFFU);   // TRPAL
        case 0x23: return static_cast<std::byte>(transmitRead >> 8U);     // TRPAH
        case 0x24: return static_cast<std::byte>(receiveWrite & 0xFFU);   // RWPAL
        case 0x25: return static_cast<std::byte>(receiveWrite >> 8U);     // RWPAH
        default:   return registers[address];
        }
    }
};

// The fake SPI master, in the shape the driver calls. Completion is SYNCHRONOUS (the callback runs before the call
// returns): the driver's ordering is "the request has ended by the time the next command runs", and an immediate end
// satisfies it without a scheduler. Time passes per request at the wire rate, because the driver's loops are bounded
// by time budgets. With `foundByLook` it is a master with no completion interrupt instead.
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
    // The next N requests never complete on their own: the master's timeout (2 ms here) fails them in turn().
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

    // While set, what the driver reads comes from here instead of from the chip model, byte by byte until it runs
    // out: a chip (or a bus) that answers anything at all. The model still sees every access, so its addresses move
    // as the real chip's would.
    static inline std::span<std::uint8_t const> script{};

    static inline int requests{0};   // accepted
    static inline int refused{0};
    static inline int resets{0};
    static inline int timeouts{0};
    static inline int staleCallbacks{0};   // failed callbacks a reset() fired for a pending request
    // A master whose abort completes later: reset() leaves a lost request's `failed` callback pending, and the next
    // turn() fires it - as a completion interrupt already pending when the transfer was aborted would, after the
    // reset returned. The driver's bus generation is what makes it stale (the queued master in kvasir_devices fails
    // everything inside reset(), so on it the generation is belt and braces).
    static inline bool lateCallbackAfterReset{false};
    static inline int  lastMode{-1};                    // the SPI mode of the last request
    static inline bool selectedOutsideRequest{false};   // a request arrived with CS high
    static inline int  submitsWhilePending{
      0};   // a request handed over before the previous one had ended

    static void clear() {
        overrunNext = loseNext = refuseNext = faultAfter = loseDataPartNext = 0;
        lateBy                                                              = {};
        foundByLook                                                         = false;
        script                                                              = {};
        requests = refused = resets = timeouts = staleCallbacks = 0;
        lateCallbackAfterReset                                  = false;
        lastMode                                                = -1;
        selectedOutsideRequest                                  = false;
        submitsWhilePending                                     = 0;
        lost_                                                   = false;
        onWire_                                                 = false;
        partsLeft_                                              = 0;
        dataBytes_                                              = 0;
        partEndsAt_                                             = {};
        dataPartLost_                                           = false;
        dataPartAt_                                             = {};
        endsFound_                                              = 0;
        late_                                                   = false;
        lostAt_                                                 = {};
        submittedAt_                                            = {};
        pending_                                                = {};
    }

    static bool submit(Request const& r) {
        submittedAt_           = Clock::current;
        bool const faultsApply = faultAfter == 0;
        if(faultAfter > 0) { --faultAfter; }
        if((r.command.empty() && r.tx.empty() && r.rx.empty()) || (faultsApply && refuseNext > 0)) {
            if(faultsApply && refuseNext > 0) { --refuseNext; }
            ++refused;
            return false;
        }
        ++requests;
        lastMode = r.setup.mode;
        if(!Chip::selected) { selectedOutsideRequest = true; }
        if(lost_ || onWire_ || late_) { ++submitsWhilePending; }
        // A request that will end `failed` moved only half of its data: the rest never reached the chip (a write) or
        // the buffer (a read) - so a frame it was writing is half in the chip's memory, and the chip's address stands
        // inside it.
        bool const        fails = faultsApply && overrunNext > 0 && loseNext == 0;
        std::size_t const part  = fails ? 2 : 1;
        Chip::clockOut(r.command);
        if(!r.tx.empty()) { Chip::clockOut(r.tx.first(r.tx.size() / part)); }
        if(!r.rx.empty()) {
            std::ranges::fill(r.rx, std::byte{0});
            Chip::clockIn(r.rx.first(r.rx.size() / part));
            for(auto& b : r.rx) {
                if(script.empty()) { break; }
                b      = static_cast<std::byte>(script.front());
                script = script.subspan(1);
            }
        }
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
        Result res = Result::ok;
        if(faultsApply && overrunNext > 0) {
            --overrunNext;
            res = Result::failed;
        }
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
        if(late_) {
            late_ = false;
            ++staleCallbacks;
            auto const cb = pending_;
            cb(Result::failed);
            return;
        }
        if(lost_ && Clock::now() - lostAt_ > std::chrono::milliseconds{2}) {
            lost_ = false;
            ++timeouts;
            auto const cb = pending_;
            cb(Result::failed);
        }
    }

    /// Every queued request fails, synchronously - or, with lateCallbackAfterReset, at the next turn().
    static void reset() {
        ++resets;
        if(onWire_) {
            onWire_ = false;
            ++staleCallbacks;
            auto const cb = pending_;
            cb(Result::failed);
        }
        if(lost_ && lateCallbackAfterReset) {
            lost_ = false;
            late_ = true;   // fired by the next turn()
            return;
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
    // 12.5 MHz: one byte 0.64 us.
    static std::chrono::nanoseconds wireTime(std::size_t bytes) {
        return std::chrono::nanoseconds{static_cast<long>(bytes) * 640};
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
    static inline bool                        late_{false};
    static inline Clock::time_point           lostAt_{};
    static inline Clock::time_point           submittedAt_{};
    static inline std::function<void(Result)> pending_{};
};

struct ChipSelect {
    static void drive(bool high) { Chip::chipSelect(high); }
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

}   // namespace Ch390Test

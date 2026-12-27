#pragma once
/// An SD card in SPI mode for sd_card_test and sd_block_device_test.
#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <map>
#include <optional>
#include <span>
#include <utility>
#include <vector>

namespace Kvasir::Test {

/// A card in SPI mode, byte by byte (SD spec 7).
template<typename Card>
struct SdModel {
    bool          spiMode{};
    bool          appCmd{};
    int           opCondPolls{2};   // ACMD41s before it leaves idle
    std::uint32_t cSize{61'047};    // a "32 GB" card
    std::map<std::uint32_t, std::array<std::uint8_t, 512>> blocks;
    std::deque<std::uint8_t>                               out;
    std::array<std::uint8_t, 6>                            cmd{};
    std::size_t                                            cmdAt{};
    // what a write is waiting for
    enum class Rx : std::uint8_t { command, writeToken, writeData } rx{Rx::command};
    std::uint32_t             writeLba{};
    std::vector<std::uint8_t> writeBuf;
    // faults to play
    bool corruptNextRead{};
    bool noTokenNextRead{};
    bool rejectNextWrite{};
    /// Bits of this command's argument turn over on MOSI, once.
    std::optional<std::uint8_t> flipArgOf{};
    std::uint8_t                flipArgMask{0x04};
    /// A bit of the data turns over on MOSI in this many writes.
    int flipWrites{};
    /// The next write is accepted and then fails while the card programs: only CMD13 says so (7.2.4).
    bool failNextProgramming{};
    /// CMD59 is an illegal command to this card.
    bool noCrcOption{};
    /// A version 1.x card of 1 GB: CMD8 is illegal to it, addresses count bytes.
    bool version1{};
    /// A refusal leaves no cause in the status.
    bool noCause{};
    /// The errors in the R1 of the next CMD13.
    std::uint8_t nextStatusR1{};
    /// What CMD59 set; off after power-up (7.2.2).
    bool crcOn{};
    /// The second byte of R2 (figure 7-10): an error stays in it until it is read (7.3.4, table 7-6).
    std::uint8_t                  status{};
    static constexpr std::uint8_t writeProtected = 0x20;
    static constexpr std::uint8_t outOfRange     = 0x80;
    /// Every command index the card took, in order.
    std::vector<std::uint8_t> commands;
    /// Every read answered with an error token: a bus with no card and MISO floating low.
    bool rejectAllReads{};
    /// 0xFF bytes before a read's data token (the card's access time).
    int tokenDelayBytes{0};
    int busyBytes{3};

    /// CRC16-CCITT, table-driven: independent of the driver's bitwise one.
    static constexpr std::array<std::uint16_t, 256> crc16Table = [] {
        std::array<std::uint16_t, 256> t{};
        for(std::uint32_t n = 0; n < 256; ++n) {
            std::uint32_t c = n << 8U;
            for(int i = 0; i < 8; ++i) {
                c = (c & 0x8000U) != 0 ? ((c << 1U) ^ 0x1021U) : (c << 1U);
            }
            t[n] = static_cast<std::uint16_t>(c & 0xFFFFU);
        }
        return t;
    }();

    static constexpr std::uint16_t crc16(std::span<std::uint8_t const> d) {
        std::uint16_t crc = 0;
        for(auto const b : d) {
            crc = static_cast<std::uint16_t>((crc << 8U) ^ crc16Table[((crc >> 8U) ^ b) & 0xFFU]);
        }
        return crc;
    }

    /// CRC7 as on the wire: << 1 | end bit. Bit by bit, independent of the driver's.
    static constexpr std::uint8_t crc7(std::span<std::uint8_t const> d) {
        unsigned crc = 0;
        for(auto const b : d) {
            for(unsigned bit = 8; bit-- > 0;) {
                unsigned const in = ((b >> bit) & 1U) ^ ((crc >> 6U) & 1U);
                crc               = ((crc << 1U) & 0x7FU) ^ (in * 0x09U);
            }
        }
        return static_cast<std::uint8_t>((crc << 1U) | 1U);
    }

    void block(std::span<std::uint8_t const> d) {
        out.push_back(0xFF);
        out.push_back(0xFE);
        for(auto const b : d) { out.push_back(b); }
        auto crc = crc16(d);
        out.push_back(static_cast<std::uint8_t>(crc >> 8U));
        out.push_back(static_cast<std::uint8_t>(crc));
    }

    void r1(std::uint8_t v) {
        out.push_back(0xFF);   // one byte of NCR
        out.push_back(v);
    }

    /// An address past the end: a parameter error in R1, and in the status that it was the range (7.3.2.1, 7.3.2.3).
    bool refusedForRange(std::uint32_t arg) {
        if(version1 || arg < (cSize + 1U) * 1024U) { return false; }
        r1(0x40);
        status = noCause ? std::uint8_t{} : outOfRange;
        return true;
    }

    void command() {
        auto const index = static_cast<std::uint8_t>(cmd[0] & 0x3FU);
        if(flipArgOf == index) {
            flipArgOf.reset();
            cmd[4] ^= flipArgMask;
        }
        auto const arg  = (std::uint32_t{cmd[1]} << 24U) | (std::uint32_t{cmd[2]} << 16U)
                        | (std::uint32_t{cmd[3]} << 8U) | cmd[4];
        bool const idle = opCondPolls > 0;
        if(!spiMode) {
            // SD mode: only CMD0 with CS low and its CRC 0x95 gets through (7.2.1, 7.2.2)
            if(index == 0 && cmd[5] == 0x95) {
                spiMode = true;
                r1(0x01);
            }
            return;
        }
        auto const was = appCmd;
        appCmd         = false;
        // CMD8's CRC is always checked, the others' once CMD59 switched it on (7.2.2)
        if((crcOn || index == 8) && crc7(std::span{cmd}.first(5)) != cmd[5]) {
            r1(idle ? 0x09 : 0x08);   // com crc error, and nothing after it (7.3.2)
            return;
        }
        commands.push_back(index);
        switch(index) {
        case 0: r1(0x01); break;
        case 8:
            if(version1) {
                r1(0x0D);   // illegal, and the CRC bit set as well
                break;
            }
            r1(idle ? 0x01 : 0x00);
            for(auto b : {0x00, 0x00, 0x01, static_cast<int>(arg & 0xFFU)}) {
                out.push_back(static_cast<std::uint8_t>(b));
            }
            break;
        case 55:
            appCmd = true;
            r1(idle ? 0x01 : 0x00);
            break;
        case 41:
            if(!was) {
                r1(0x05);   // illegal without CMD55
                break;
            }
            if(opCondPolls > 0) { --opCondPolls; }
            r1(opCondPolls > 0 ? 0x01 : 0x00);
            break;
        case 58:
            r1(0x00);
            for(auto b : {version1 ? 0x80 : 0xC0, 0xFF, 0x80, 0x00}) {
                out.push_back(static_cast<std::uint8_t>(b));
            }
            break;
        case 9:
            {
                r1(0x00);
                std::array<std::uint8_t, 16> csd{};
                if(version1) {
                    // version 1.0 (5.3.2): READ_BL_LEN [83:80] 9, C_SIZE [73:62] 4095, C_SIZE_MULT [49:47] 7
                    csd[5]  = 0x09;
                    csd[6]  = 0x03;
                    csd[7]  = 0xFF;
                    csd[8]  = 0xC0;
                    csd[9]  = 0x03;
                    csd[10] = 0x80;
                    block(csd);
                    break;
                }
                csd[0] = 0x40;   // CSD_STRUCTURE 1 (version 2.0)
                // C_SIZE [69:48]: bytes 7 (bits 69:64 in its low 6 bits), 8, 9
                csd[7] = static_cast<std::uint8_t>((cSize >> 16U) & 0x3FU);
                csd[8] = static_cast<std::uint8_t>(cSize >> 8U);
                csd[9] = static_cast<std::uint8_t>(cSize);
                block(csd);
                break;
            }
        case 10:
            {
                r1(0x00);
                std::array<std::uint8_t, 16> cid{0x03,
                                                 'S',
                                                 'D',
                                                 'S',
                                                 'C',
                                                 '3',
                                                 '2',
                                                 'G',
                                                 0x80,
                                                 0x12,
                                                 0x34,
                                                 0x56,
                                                 0x78,
                                                 0x01,
                                                 0x6A,
                                                 0x01};
                block(cid);
                break;
            }
        case 17:
            {
                if(refusedForRange(arg)) { break; }
                r1(0x00);
                if(noTokenNextRead) {
                    noTokenNextRead = false;
                    break;   // no token ever: the host's 100 ms run out
                }
                if(rejectAllReads) {
                    out.push_back(0x00);   // an error token (7.3.3.3), MISO-low style
                    break;
                }
                for(int i = 0; i < tokenDelayBytes; ++i) { out.push_back(0xFF); }
                auto const&                   b    = blocks[arg];
                std::array<std::uint8_t, 512> copy = b;
                block(copy);
                if(corruptNextRead) {
                    corruptNextRead = false;
                    out.back() ^= 0x01U;
                }
                break;
            }
        case 13:
            r1(std::exchange(nextStatusR1, std::uint8_t{}));
            out.push_back(status);
            status = 0;
            break;
        case 59:
            if(noCrcOption) {
                r1(idle ? 0x05 : 0x04);
                break;
            }
            crcOn = (arg & 1U) != 0;
            r1(idle ? 0x01 : 0x00);
            break;
        case 24:
            if(refusedForRange(arg)) { break; }
            r1(0x00);
            writeLba = arg;
            rx       = Rx::writeToken;
            writeBuf.clear();
            break;
        default: r1(0x04); break;
        }
    }

    /// The answer to a byte starts at the next one.
    std::uint8_t exchange(std::uint8_t mosi) {
        std::uint8_t v = 0xFF;
        if(!out.empty()) {
            v = out.front();
            out.pop_front();
        }
        switch(rx) {
        case Rx::command:
            if(cmdAt == 0 && (mosi & 0xC0U) != 0x40U) { break; }
            cmd[cmdAt++] = mosi;
            if(cmdAt == 6) {
                cmdAt = 0;
                command();
            }
            break;
        case Rx::writeToken:
            if(mosi == 0xFE) { rx = Rx::writeData; }
            break;
        case Rx::writeData:
            writeBuf.push_back(mosi);
            if(writeBuf.size() == 514) {
                rx = Rx::command;
                if(rejectNextWrite) {
                    rejectNextWrite = false;
                    out.push_back(0x0D);   // 110: write error, the cause for CMD13 (7.3.3.1)
                    status = noCause ? std::uint8_t{} : writeProtected;
                    break;
                }
                if(flipWrites > 0) {
                    --flipWrites;
                    writeBuf[100] ^= 0x10U;
                }
                if(crcOn
                   && crc16(std::span{writeBuf}.first(512))
                        != ((unsigned{writeBuf[512]} << 8U) | writeBuf[513]))
                {
                    out.push_back(0xEB);   // xxx0 101 1: CRC error
                    break;
                }
                out.push_back(0xE5);   // xxx0 010 1: accepted
                if(failNextProgramming) {
                    failNextProgramming = false;
                    status              = writeProtected;
                } else {
                    std::copy_n(writeBuf.begin(), 512, blocks[writeLba].begin());
                }
                for(int i = 0; i < busyBytes; ++i) { out.push_back(0x00); }
            }
            break;
        }
        return v;
    }

    /// CS going high ends whatever the card was saying (7.2.4: it lets MISO go).
    void deselected() {
        out.clear();
        cmdAt = 0;
    }
};

}   // namespace Kvasir::Test

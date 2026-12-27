#pragma once
// An SD memory card in SPI mode: bring-up, single-block read and write, on a queued SPI master.
// Non-blocking: one request in flight, turn() once a loop turn; a callback only ends the OneFrame
// (Client.hpp) that turn() takes.
//
// Facts from the SD Physical Layer Simplified Specification 9.10 ("SD spec", cited as
// section:line). It leaves out the SPI timing values (7.5), so NCR is our own `responseBytes`.
//
// A command and its data are one CS-low sequence of held requests. A main-loop pause longer than
// the master's holdTimeout between two of them cuts it: the card is parked for retryAfter and
// brought up again. A card that keeps failing waits twice as long before each next bring-up (up to
// ten minutes, or retryAfter if that is longer); one that comes up starts over at retryAfter.
//
// The bring-up switches the card's CRC check on (CMD59; it starts off, 7.2.2:11912-11916): a bit that turns over on
// MOSI, in an address or in a block, is then crcError instead of a wrong block stored or read, and the operation can be
// started again. The check does not cover the CMD59 that switches it on, so it is sent twice. A card that refuses it is
// used without the check (crcChecked(), and a log line).
//
// A write asks for its result with CMD13 (7.2.4:11972): some errors are only found while the card programs. A refused
// operation asks too: the card keeps the cause until it is read (7.3.4), and would report it for the next write.
//
// A pulled card is only seen reliably with a pull-up on MISO (RP2350 pads reset pulled DOWN):
// with MISO low every command reads R1 0x00 and every data phase an error token, hence
// rejectedLost.
#include "../Bytes.hpp"
#include "../Duration.hpp"
#include "../Log.hpp"
#include "../Quantities.hpp"
#include "Client.hpp"
#include "QueueCore.hpp"
#include "kvasir/Hal/Spi.hpp"
#include "kvasir/Log/LogLimited.hpp"
#include "kvasir/Log/RateLimiter.hpp"
#include "kvasir/Port/Hooks.hpp"
#include "kvasir/Runtime/CrcImageEngine.hpp"   // ImageEngine and the software engines (Util/Crc.hpp)
#include "kvasir/Util/Backoff.hpp"
#include "kvasir/Util/Config.hpp"
#include "kvasir/Util/Link.hpp"
#include "kvasir/Util/Periodic.hpp"

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string_view>

namespace Kvasir { namespace SPI {

    struct SdCardDefaults {
        /// SD spec 4.2.1:2790, 4.2:2782, 4.3:3019.
        static constexpr Units::Hertz identificationClock = Units::hertz(400'000);
        /// Default Speed mode (SD spec 2:1404).
        static constexpr Units::Hertz dataClock = Units::hertz(25'000'000);
        /// ACMD41 until the card leaves idle (4.2.3:2829, :2845).
        static constexpr std::chrono::milliseconds initTimeout{1000};
        /// SDHC/SDXC read (4.6.2.1:4639).
        static constexpr std::chrono::milliseconds readTimeout{100};
        /// Busy after a block: 250 ms for SDHC (4.6.2.2:4645), up to 500 ms on SDXC (:4647-4649).
        static constexpr std::chrono::milliseconds writeTimeout{500};
        static constexpr std::chrono::milliseconds retryAfter{1000};
        /// Rejections in a row after which the card counts as lost; one is a bad block.
        static constexpr std::uint8_t rejectedLost = 8;
        /// CRC errors in a row after which it does; one is a disturbed transfer.
        static constexpr std::uint8_t crcErrorsLost = 8;
    };

    enum class SdResult : std::uint8_t {
        ok,
        busy,
        notReady,
        timeout,
        crcError,   ///< a disturbed transfer, whichever side saw it: start it again
        rejected,   ///< R1 or R2 with an error bit, a data error token, or a write not accepted
        busFault,
    };

    template<typename Spi, typename Clock, typename Cs, typename Config = SdCardDefaults>
    class SdCard {
    public:
        static constexpr std::size_t blockBytes    = 512;
        using Block                                = std::span<std::byte, blockBytes>;
        using ConstBlock                           = std::span<std::byte const, blockBytes>;
        static constexpr std::uint8_t rejectedLost = static_cast<std::uint8_t>(
          KVASIR_CONFIG_OR(Config, rejectedLost, SdCardDefaults::rejectedLost));
        static constexpr std::uint8_t crcErrorsLost = static_cast<std::uint8_t>(
          KVASIR_CONFIG_OR(Config, crcErrorsLost, SdCardDefaults::crcErrorsLost));

        SdCard() { Select::release(); }

        SdCard(SdCard const&)            = delete;   // the transfers' callbacks point at it
        SdCard& operator=(SdCard const&) = delete;

        /// SdResult::ok when started; the outcome comes from takeDone().
        SdResult read(std::uint32_t lba,
                      Block         out) {
            if(auto const r = mayStart_(); r != SdResult::ok) { return r; }
            data_   = out.data();
            op_     = Op::read;
            opLba_  = lba;
            opDone_ = {};
            command_(17, address_(lba), 0, After::readToken);
            return SdResult::ok;
        }

        /// `in` must stay put until takeDone().
        SdResult write(std::uint32_t lba,
                       ConstBlock    in) {
            if(auto const r = mayStart_(); r != SdResult::ok) { return r; }
            cdata_  = in.data();
            op_     = Op::write;
            opLba_  = lba;
            opDone_ = {};
            command_(24, address_(lba), 0, After::writeBlock);
            return SdResult::ok;
        }

        std::optional<SdResult> takeDone() {
            auto const d = opDone_;
            opDone_      = {};
            return d;
        }

        [[nodiscard]] bool ready() const { return phase_ == Phase::ready && op_ == Op::none; }

        [[nodiscard]] bool up() const { return phase_ == Phase::ready; }

        [[nodiscard]] bool highCapacity() const { return ccs_; }

        /// Whether the card checks the CRC of what it receives. false: it refused CMD59.
        [[nodiscard]] bool crcChecked() const { return crcChecked_; }

        [[nodiscard]] std::uint32_t blocks() const { return blocks_; }

        [[nodiscard]] std::uint32_t ocr() const { return ocr_; }

        [[nodiscard]] std::array<std::uint8_t,
                                 16> const&
        cid() const {
            return cid_;
        }

        [[nodiscard]] Link link() const { return link_; }

        [[nodiscard]] std::uint32_t bringUps() const { return bringUps_; }

        /// CRC errors the driver saw in what it read, and those the card reported.
        [[nodiscard]] std::uint32_t crcErrors() const { return crcErrors_; }

        [[nodiscard]] std::uint32_t errors() const { return errors_; }

        [[nodiscard]] std::uint8_t rejectedInRow() const { return rejectedInRow_; }

        void turn() {
            auto const now = Clock::now();
            switch(xfer_.take()) {
            case Frame::Poll::running: return;
            case Frame::Poll::failed:  fault_(SdResult::busFault); return;
            case Frame::Poll::ok:      advance_(now); return;
            case Frame::Poll::idle:    break;
            }
            if(phase_ == Phase::waiting && (retry_.failures == 0 || retry_.due(now))) { start_(); }
        }

    private:
        enum class Phase : std::uint8_t { waiting, clocks, bringUp, ready };
        enum class Op : std::uint8_t { none, read, write };
        enum class After : std::uint8_t {
            goIdle,       // CMD0
            ifCond,       // CMD8
            crcOn,        // CMD59, which nothing covers yet
            crcCovered,   // CMD59 again, covered by the first
            appCmd,       // CMD55 before ACMD41
            opCond,       // ACMD41
            readOcr,      // CMD58
            csd,          // CMD9, then its data block
            cidRead,      // CMD10, then its data block
            readToken,    // CMD17, then its data block
            writeBlock,   // CMD24, then the block goes out
            status,   // CMD13, once the card has programmed the block, or for the cause of a refusal
        };
        enum class Step : std::uint8_t {
            command,
            r1,
            extra,
            token,
            dataIn,
            dataOut,
            dataResponse,
            busy,
            gap,
            statusGap,   // the gap between an operation and its CMD13
        };

        // R1 (7.3.2.1, figure 7-9)
        static constexpr std::uint8_t r1IllegalCommand = 0x04;
        static constexpr std::uint8_t r1CrcError       = 0x08;

        static constexpr std::size_t responseBytes = 16;   // NCR bound, see the file comment

        static constexpr typename Spi::Setup identificationSetup = Spi::setup(
          Hal::ClockMode::mode0,
          KVASIR_CONFIG_OR(Config, identificationClock, SdCardDefaults::identificationClock));
        static constexpr typename Spi::Setup dataSetup
          = Spi::setup(Hal::ClockMode::mode0,
                       KVASIR_CONFIG_OR(Config, dataClock, SdCardDefaults::dataClock));

        using Select = ChipSelect<Cs>;
        using Frame  = OneFrame<Spi>;

        /// The card's lines; `select` is the identity of its holds.
        static constexpr Lines csLines = Select::lines;

        Phase                   phase_{Phase::waiting};
        Op                      op_{Op::none};
        Step                    step_{};
        After                   after_{};
        std::optional<SdResult> opDone_;

        /// The pause before the next bring-up: retryAfter, doubling while it keeps failing.
        Kvasir::Backoff<
          Clock,
          Kvasir::RetryFromMs<static_cast<std::uint64_t>(
            Kvasir::asDuration(KVASIR_CONFIG_OR(Config, retryAfter, SdCardDefaults::retryAfter))
              .count())>>
                                     retry_{};   ///< no failure yet: the first bring-up at once
        typename Clock::time_point   deadline_{};
        typename Clock::time_point   initDeadline_{};
        Frame                        xfer_{};   ///< the request on the wire, ended by its callback
        bool                         ccs_{};
        bool                         v2_{};
        bool                         ocrBusy_{};
        bool                         crcChecked_{};
        bool                         refused_{};
        std::uint8_t                 rejectedInRow_{};
        std::uint8_t                 crcErrorsInRow_{};
        std::uint8_t                 cmd_{};
        std::uint8_t                 r1_{};
        std::uint8_t                 polls_{};
        std::uint8_t                 extraBytes_{};
        std::uint32_t                ocr_{};
        std::uint32_t                r7_{};
        std::uint32_t                blocks_{};
        std::uint32_t                opLba_{};
        std::uint32_t                bringUps_{};
        std::uint32_t                crcErrors_{};
        std::uint32_t                errors_{};
        Link                         link_{Link::starting};
        std::byte*                   data_{};
        std::byte const*             cdata_{};
        std::size_t                  dataBytes_{};
        std::array<std::byte, 18>    small_{};   // CSD / CID block + CRC
        std::array<std::byte, 7>     frame_{};
        std::array<std::byte, 4>     extra_{};
        std::array<std::byte, 1>     one_{};
        std::array<std::byte, 2>     crc_{};
        std::array<std::byte, 10>    clocks_{};
        std::array<std::uint8_t, 16> cid_{};
        std::array<std::byte, 1> const startToken{std::byte{0xFE}};

        [[nodiscard]] SdResult mayStart_() const {
            if(phase_ != Phase::ready) { return SdResult::notReady; }
            if(op_ != Op::none || !xfer_.idle()) { return SdResult::busy; }
            return SdResult::ok;
        }

        [[nodiscard]] std::uint32_t address_(std::uint32_t lba) const {
            return ccs_ ? lba : lba * 512U;
        }

        // -- the wire ------------------------------------------------------------------------

        bool submit_(typename Spi::Request r) {
            bool const accepted = xfer_.start(r);
            if(!accepted) {
                // A full queue: the sequence is failed and the card tried again.
                fault_(SdResult::busFault);
            }
            return accepted;
        }

        void send_(std::span<std::byte const> tx,
                   bool                       hold) {
            submit_(
              typename Spi::Request{.setup = setup_(), .lines = csLines, .tx = tx, .hold = hold});
        }

        void receive_(std::span<std::byte> rx) {
            submit_(
              typename Spi::Request{.setup = setup_(), .lines = csLines, .rx = rx, .hold = true});
        }

        [[nodiscard]] typename Spi::Setup setup_() const {
            return phase_ == Phase::ready ? dataSetup : identificationSetup;
        }

        /// CRC7, G(x) = x^7 + x^3 + 1 (SD spec 4.5; CRC-7/MMC), as CRC << 1 | end bit.
        static constexpr std::uint8_t crc7_(std::span<std::byte const> bytes) {
            return static_cast<std::uint8_t>(
              (static_cast<unsigned>(Crc::Crc7Mmc<>::compute(bytes)) << 1U) | 1U);
        }

        static_assert(crc7_(std::array{std::byte{0x40},
                                       std::byte{0},
                                       std::byte{0},
                                       std::byte{0},
                                       std::byte{0}})
                        == 0x95,
                      "CMD0's CRC byte is 0x95 (SD spec 7.2.2)");
        static_assert(crc7_(std::array{std::byte{0x48},
                                       std::byte{0},
                                       std::byte{0},
                                       std::byte{0x01},
                                       std::byte{0xAA}})
                        == 0x87,
                      "CMD8(0x1AA)'s CRC byte is 0x87");

        // Named through the class's own parameters (Port::LateT), so the image's choice (the hook
        // Kvasir::Crc::ImageEngines) is looked up where the image instantiates the card, not where this header
        // is read: the hook may come after this include.
        using BlockCrc = Kvasir::Port::LateT<Crc::ImageEngine<Crc::Presets::crc16Xmodem, 256>, Spi>;

    public:
        /// CRC16-CCITT, G(x) = x^16 + x^12 + x^5 + 1 (SD spec 4.5; CRC-16/XMODEM), over a data
        /// block: the image's engine (Kvasir::Crc::ImageEngine - a chip's hardware where the image names one,
        /// else a byte table, 512 bytes of flash: it runs over every 512-byte block read and written). A constant
        /// expression takes the table, so the vectors below hold whatever the image chose. Always the CRC: an
        /// engine whose hardware fails computes the span in software (kvasir/Runtime/CrcImageEngine.hpp).
        static constexpr std::uint16_t crc16(std::span<std::byte const> bytes) {
            return BlockCrc::compute(bytes);
        }

    private:
        /// Independent vectors: a wrong CRC16 would pass a model that borrowed this function.
        static constexpr std::uint16_t crc16OfBlockFilledWith_(std::uint8_t v) {
            std::array<std::byte, blockBytes> b{};
            for(auto& x : b) { x = std::byte{v}; }
            return crc16(b);
        }

        static_assert(crc16OfBlockFilledWith_(0xFF) == 0x7FA1,
                      "CRC16 of 512 x 0xFF is 0x7FA1");
        static_assert(crc16OfBlockFilledWith_(0x00) == 0x0000,
                      "CRC16 of 512 x 0x00 is 0");

        /// A command token (SD spec 7.3.1.1) after one 0xFF of clocks.
        void command_(std::uint8_t  index,
                      std::uint32_t arg,
                      std::uint8_t  extra,
                      After         after) {
            cmd_        = index;
            extraBytes_ = extra;
            after_      = after;
            frame_[0]   = std::byte{0xFF};
            frame_[1]   = std::byte{static_cast<std::uint8_t>(0x40U | index)};
            putBe32(frame_, 2, arg);
            frame_[6] = std::byte{crc7_(std::span{frame_}.subspan(1, 5))};
            step_     = Step::command;
            polls_    = 0;
            send_(frame_, true);
        }

        /// CS up, then eight clocks so the card lets go of MISO.
        void endSequence_(Step gap = Step::gap) {
            Spi::releaseHold(csLines);
            step_ = gap;
            clocks_.fill(std::byte{0xFF});
            submit_(typename Spi::Request{.setup = setup_(),
                                          .lines = Lines{},
                                          .tx    = std::span{clocks_}.first(1)});
        }

        void start_() {
            // At least 74 clocks with CS high (SD spec 6.4.1:11514).
            phase_      = Phase::clocks;
            link_       = Link::starting;
            ccs_        = false;
            v2_         = false;
            crcChecked_ = false;
            clocks_.fill(std::byte{0xFF});
            step_ = Step::gap;
            submit_(
              typename Spi::Request{.setup = identificationSetup, .lines = Lines{}, .tx = clocks_});
        }

        void fault_(SdResult r) {
            ++errors_;
            Spi::releaseHold(csLines);
            if(op_ != Op::none) {
                opDone_ = r;
                op_     = Op::none;
                if(r == SdResult::rejected) {
                    if(rejectedInRow_ != 0xFF) { ++rejectedInRow_; }
                    if(rejectedInRow_ < rejectedLost) { return; }
                    UC_LOG_W("sd card: {} operations rejected in a row -- lost?", rejectedInRow_);
                }
            }
            if(phase_ == Phase::ready) {
                UC_LOG_W("sd card lost ({}) -- bringing it up again", static_cast<std::uint8_t>(r));
            }
            phase_ = Phase::waiting;
            link_  = Link::absent;
            retry_.failed(Clock::now());
        }

        /// Reported once the sequence and its clocks are over, so the next one can start at once.
        void finishOp_(SdResult r) {
            if(r == SdResult::ok) { rejectedInRow_ = crcErrorsInRow_ = 0; }
            result_ = r;
            endSequence_();
        }

        /// A CRC error, seen by the card or by the driver. In an operation it is a disturbed transfer and no lost card,
        /// unless crcErrorsLost of them come in a row.
        void disturbed_(typename Clock::time_point now) {
            ++crcErrors_;
            if(op_ == Op::none) {
                KVASIR_LOG_LIMITED(log_.allow(crcErrorKey, now),
                                   UC_LOG_W,
                                   "sd card: a CRC error in the bring-up (CMD{})",
                                   cmd_);
                endAndFault_(SdResult::crcError);
                return;
            }
            if(crcErrorsInRow_ != 0xFF) { ++crcErrorsInRow_; }
            KVASIR_LOG_LIMITED(log_.allow(crcErrorKey, now),
                               UC_LOG_W,
                               "sd card: a CRC error with block {}, {} in a row",
                               opLba_,
                               crcErrorsInRow_);
            if(crcErrorsInRow_ < crcErrorsLost) {
                finishOp_(SdResult::crcError);
            } else {
                endAndFault_(SdResult::crcError);
            }
        }

        SdResult result_{};

        void advance_(typename Clock::time_point now) {
            switch(step_) {
            case Step::gap:
                if(phase_ == Phase::clocks) {
                    phase_ = Phase::bringUp;
                    initDeadline_
                      = now
                      + Kvasir::asDuration(
                          KVASIR_CONFIG_OR(Config, initTimeout, SdCardDefaults::initTimeout));
                    command_(0, 0, 0, After::goIdle);
                } else if(phase_ == Phase::bringUp && after_ == After::cidRead) {
                    up_();
                } else if(phase_ == Phase::bringUp) {
                    nextBringUpCommand_(now);
                } else if(op_ != Op::none) {
                    opDone_ = result_;
                    op_     = Op::none;
                }
                return;
            case Step::statusGap: command_(13, 0, 1, After::status); return;
            case Step::command:
                step_ = Step::r1;
                receive_(one_);
                return;
            case Step::r1:
                {
                    auto const b = std::to_integer<std::uint8_t>(one_[0]);
                    if((b & 0x80U) != 0) {   // not a response yet: the MSB of R1 is 0 (7.3.2.1)
                        if(++polls_ >= responseBytes) {
                            endAndFault_(SdResult::timeout);
                            return;
                        }
                        receive_(one_);
                        return;
                    }
                    r1_ = b;
                    if(extraBytes_ != 0) {
                        step_ = Step::extra;
                        receive_(std::span{extra_}.first(extraBytes_));
                        return;
                    }
                    afterResponse_(now);
                    return;
                }
            case Step::extra: afterResponse_(now); return;
            case Step::token:
                {
                    auto const b = std::to_integer<std::uint8_t>(one_[0]);
                    if(b == 0xFF) {
                        if(now > deadline_) {
                            endAndFault_(SdResult::timeout);
                            return;
                        }
                        receive_(one_);
                        return;
                    }
                    if(b != 0xFE) {   // a data error token (7.3.3.3)
                        endAndFault_(SdResult::rejected);
                        return;
                    }
                    step_ = Step::dataIn;
                    if(after_ == After::readToken) {
                        receive_(std::span{data_, blockBytes});
                    } else {
                        receive_(std::span{small_}.first(16));
                    }
                    return;
                }
            case Step::dataIn:
                step_ = Step::dataResponse;   // the CRC16 after the data
                receive_(crc_);
                return;
            case Step::dataOut:
                if(sendParts_ < 3) {
                    sendNextPart_();
                    return;
                }
                step_ = Step::dataResponse;
                receive_(one_);
                return;
            case Step::dataResponse:
                if(after_ == After::writeBlock) {
                    // xxx0sss1: 010 accepted, 101 CRC error, 110 write error (7.3.3.1)
                    auto const b = std::to_integer<std::uint8_t>(one_[0]) & 0x1FU;
                    if(b == 0x0BU) {
                        disturbed_(now);
                        return;
                    }
                    if(b != 0x05U && b != 0x0DU) {
                        endAndFault_(SdResult::rejected);
                        return;
                    }
                    refused_ = b == 0x0DU;
                    step_    = Step::busy;
                    deadline_
                      = now
                      + Kvasir::asDuration(
                          KVASIR_CONFIG_OR(Config, writeTimeout, SdCardDefaults::writeTimeout));
                    receive_(one_);
                    return;
                }
                blockIn_(now);
                return;
            case Step::busy:
                // The card holds MISO low while it programs (7.2.4, R1b 7.3.2.2)
                if(std::to_integer<std::uint8_t>(one_[0]) == 0x00) {
                    if(now > deadline_) {
                        endAndFault_(SdResult::timeout);
                        return;
                    }
                    receive_(one_);
                    return;
                }
                endSequence_(Step::statusGap);
                return;
            }
        }

        void blockIn_(typename Clock::time_point now) {
            auto const got = Bytes{crc_}.be16(0);
            if(after_ == After::readToken) {
                if(crc16(std::span<std::byte const>{data_, blockBytes}) != got) {
                    disturbed_(now);
                } else {
                    finishOp_(SdResult::ok);
                }
                return;
            }
            if(crc16(std::span{small_}.first(16)) != got) {
                disturbed_(now);
                return;
            }
            if(after_ == After::csd) {
                csd_();
            } else {
                for(std::size_t i = 0; i < 16; ++i) {
                    cid_[i] = std::to_integer<std::uint8_t>(small_[i]);
                }
            }
            endSequence_();
        }

        void csd_() {
            auto const bit = [this](unsigned hi, unsigned lo) {
                // 128 bits, MSB first
                std::uint32_t v = 0;
                for(unsigned b = hi + 1; b-- > lo;) {
                    auto const byte = std::to_integer<std::uint8_t>(small_[15U - b / 8U]);
                    v               = (v << 1U) | ((byte >> (b % 8U)) & 1U);
                }
                return v;
            };
            if(bit(127, 126) == 1) {
                // CSD version 2.0: C_SIZE [69:48], capacity (C_SIZE + 1) x 512 KByte (5.3.3)
                blocks_ = (bit(69, 48) + 1U) * 1024U;
            } else {
                // version 1.0: (C_SIZE + 1) x 2^(C_SIZE_MULT + 2) x 2^READ_BL_LEN bytes (5.3.2)
                auto const bytes = (bit(73, 62) + 1U) << (bit(49, 47) + 2U + bit(83, 80));
                blocks_          = bytes / 512U;
            }
        }

        void endAndFault_(SdResult r) {
            Spi::releaseHold(csLines);
            fault_(r);
        }

        void afterResponse_(typename Clock::time_point now) {
            auto const extra = [this] { return Bytes{extra_}.be32(0); };
            // CMD8 answers so whatever CMD59 says (table 7-5); an illegal command is judged below.
            if((r1_ & (r1CrcError | r1IllegalCommand)) == r1CrcError) {
                disturbed_(now);
                return;
            }
            switch(after_) {
            case After::goIdle:
                // R1 0x01: in idle state, in SPI mode (7.2.1)
                if(r1_ != 0x01) {
                    endAndFault_(SdResult::notReady);
                    return;
                }
                break;
            case After::ifCond:
                if((r1_ & r1IllegalCommand) != 0) {
                    v2_ = false;   // a version 1.x card (figure 7-2)
                } else if((extra() & 0xFFFU) == 0x1AAU) {
                    v2_ = true;   // VHS 2.7-3.6 V accepted, check pattern echoed (7.3.2.6)
                    r7_ = extra();
                } else {
                    endAndFault_(SdResult::rejected);   // "unusable card"
                    return;
                }
                break;
            case After::crcOn: break;   // the second answer counts
            case After::crcCovered:
                crcChecked_ = (r1_ & 0x7EU) == 0;
                if(!crcChecked_) {
                    UC_LOG_W("sd card: no CRC check of what it receives (CMD59 answered {:#04x})",
                             r1_);
                }
                break;
            case After::appCmd: break;
            case After::opCond:
                if((r1_ & 0x7EU) != 0) {
                    endAndFault_(SdResult::rejected);
                    return;
                }
                break;
            case After::readOcr:
                ocr_ = extra();
                // Bit 31 is the card power-up status: "CCS is valid when the card returns
                // ready (the busy bit is set to 1)" (4.2.3:2833, 5.1:9403, Figure 4-4:2896).
                // ACMD41 said it left idle, so it should be; if not, ACMD41 is polled on.
                ocrBusy_ = (ocr_ & (1U << 31U)) == 0;
                ccs_     = v2_ && !ocrBusy_ && (ocr_ & (1U << 30U)) != 0;   // CCS, bit 30
                break;
            case After::csd:
            case After::cidRead:
            case After::readToken:
                if(r1_ != 0) {
                    if(op_ != Op::none) {
                        askWhyRefused_();
                    } else {
                        endAndFault_(SdResult::rejected);
                    }
                    return;
                }
                step_     = Step::token;
                deadline_ = now
                          + Kvasir::asDuration(
                              KVASIR_CONFIG_OR(Config, readTimeout, SdCardDefaults::readTimeout));
                receive_(one_);
                return;
            case After::status:
                // R2: R1, then the errors of the operation (7.3.2.3, figure 7-10)
                if(refused_ || r1_ != 0 || extra_[0] != std::byte{0}) {
                    KVASIR_LOG_LIMITED(log_.allow(rejectedKey, now),
                                       UC_LOG_W,
                                       "sd card: block {} rejected, status {:#04x} {:#04x}",
                                       opLba_,
                                       r1_,
                                       std::to_integer<unsigned>(extra_[0]));
                    endAndFault_(SdResult::rejected);
                    return;
                }
                finishOp_(SdResult::ok);
                return;
            case After::writeBlock:
                if(r1_ != 0) {
                    askWhyRefused_();
                    return;
                }
                // start token, block, CRC16: one held request each
                step_     = Step::dataOut;
                writeCrc_ = crc16(std::span<std::byte const>{cdata_, blockBytes});
                putBe16(crc_, 0, writeCrc_);
                sendParts_ = 0;
                sendNextPart_();
                return;
            }
            endSequence_();
        }

        /// The command of an operation came back with an error in R1: rejected, and CMD13 says why.
        void askWhyRefused_() {
            refused_ = true;
            endSequence_(Step::statusGap);
        }

        std::uint16_t                               writeCrc_{};
        std::uint8_t                                sendParts_{};
        static constexpr std::uint32_t              rejectedKey = rateLimitKey(13);
        static constexpr std::uint32_t              crcErrorKey = rateLimitKey(59);
        [[no_unique_address]] LogRateLimiter<Clock> log_{};

        void sendNextPart_() {
            switch(sendParts_++) {
            case 0:  send_(startToken, true); break;
            case 1:  send_(std::span<std::byte const>{cdata_, blockBytes}, true); break;
            default: send_(crc_, true); break;
            }
        }

        void nextBringUpCommand_(typename Clock::time_point now) {
            switch(after_) {
            case After::goIdle: command_(8, 0x1AAU, 4, After::ifCond); return;
            case After::ifCond: command_(59, 1, 0, After::crcOn); return;   // before ACMD41 (7.2.2)
            case After::crcOn:  command_(59, 1, 0, After::crcCovered); return;
            case After::crcCovered: command_(55, 0, 0, After::appCmd); return;
            case After::appCmd:     command_(41, v2_ ? (1U << 30U) : 0U, 0, After::opCond); return;
            case After::opCond:
                if((r1_ & 0x01U) != 0) {   // still idle: ACMD41 again (7.2.1)
                    if(now > initDeadline_) {
                        fault_(SdResult::timeout);
                        return;
                    }
                    command_(55, 0, 0, After::appCmd);
                    return;
                }
                command_(58, 0, 4, After::readOcr);
                return;
            case After::readOcr:
                if(ocrBusy_) {   // not powered up yet by its own OCR: ACMD41 again
                    if(now > initDeadline_) {
                        fault_(SdResult::timeout);
                        return;
                    }
                    command_(55, 0, 0, After::appCmd);
                    return;
                }
                command_(9, 0, 0, After::csd);
                return;
            case After::csd: command_(10, 0, 0, After::cidRead); return;
            default:         return;
            }
        }

        void up_() {
            phase_         = Phase::ready;
            link_          = Link::answering;
            rejectedInRow_ = crcErrorsInRow_ = 0;
            retry_.succeeded();
            ++bringUps_;
            // CID (5.2): MID [127:120], OID [119:104], PNM [103:64], PSN [55:24]
            UC_LOG_D(
              "sd card up: {}, OCR {:#010x}, {} blocks, CID MID {:#04x} OID {:#06x} PSN "
              "{:#010x}",
              std::string_view{ccs_ ? "SDHC/SDXC" : "SDSC"},
              ocr_,
              blocks_,
              cid_[0],
              static_cast<std::uint16_t>((cid_[1] << 8U) | cid_[2]),
              (std::uint32_t{cid_[9]} << 24U) | (std::uint32_t{cid_[10]} << 16U)
                | (std::uint32_t{cid_[11]} << 8U) | std::uint32_t{cid_[12]});
        }
    };

}}   // namespace Kvasir::SPI

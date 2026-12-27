// The link driver contract (LinkContract.hpp) on Tc6Raw, against the scripted TC6 bus of Tc6Harness.hpp. The harness
// is a bus, not a LAN8650: the chip policy here finishes bring-up at once (as test_tc6_datapath.cpp's) and names a
// register for the link, which the harness's register file answers. Frames go in as receive chunks (OPEN Alliance
// TC6 footers: DV, SV, EV, EBO, RBA - Tc6Protocol.hpp's layout), frames out are put together again from the data
// chunks the driver clocks out (their headers' DV, SV, SWO, EV, EBO). The medium is the PLCA status bit; a held
// transmit is a footer granting no credit; a chip that stops working is the command queue that stops retiring
// (FaultKind::cmdQStall), which the driver's watchdog answers with a re-initialisation.
//
// The PLCA beacon is not what ready() means on this driver (Tc6Raw::linkUp): the chip still sends and receives on
// a segment without one, so the stack is told of the loss and the driver stays ready.
#include "LinkContract.hpp"
#include "Tc6Harness.hpp"
#include "kvasir/Net/Endian.hpp"
#include "kvasir/Net/drivers/Tc6/Lan8650BringUp.hpp"
#include "kvasir/Net/drivers/Tc6/Lan8650Registers.hpp"
#include "kvasir/Net/drivers/Tc6/Tc6Protocol.hpp"
#include "kvasir/Net/drivers/Tc6/Tc6Raw.hpp"

#include <array>
#include <memory>
#include <optional>

namespace {

using LinkContract::Bytes;
using Tc6Test::Spi;
using namespace Kvasir::Tc6;

struct SpiConfig : LinkContract::Config {
    static constexpr auto spiCeiling
      = Kvasir::Units::hertz(15'625'000);   // the fake bus takes any clock
};

// Bring-up done at once; the link is Lan8650's PLCA status bit (Lan8650Registers.hpp).
struct ContractDevice {
    struct BringUp {
        explicit BringUp(int /* options */) {}

        [[nodiscard]] std::optional<Lan8650::ControlOperation> next() const { return std::nullopt; }

        void complete(std::uint32_t) {}

        [[nodiscard]] bool failed() const { return false; }
    };

    static constexpr std::uint8_t blockPayloadSizeShift = 6;
    static constexpr std::size_t  receiveBufferBytes    = Kvasir::Tc6::Lan8650::receiveBufferBytes;
    static constexpr bool         usesProtectedControl  = false;

    static constexpr int options() { return 0; }

    [[nodiscard]] static constexpr std::optional<RegisterAddress>
    linkStatusRegister(int /* options */) {
        return Lan8650::plcaStatus;
    }

    [[nodiscard]] static constexpr bool linkIsUp(std::uint32_t status) {
        return (status & Lan8650::PlcaStatusBits::plcaStatus) != 0;
    }
};

// Tc6Raw takes a window of exactly the two full frames the LAN8650's receive buffer holds (read on the part), shared as
// the T1S firmware shares it (tcp.linkRxBytes under a larger rxBytes); three do not compile (traits_fail.cpp
// WINDOW_TC6).
struct AtTheBuffer : LinkContract::Sizing {
    static constexpr Kvasir::Net::TcpSizing tcp{.connections = 2,
                                                .listeners   = 1,
                                                .rxBytes     = 16384,
                                                .txBytes     = 2048,
                                                .oooBlocks   = 4,
                                                .linkRxBytes = 2 * 1448,
                                                .linkRxFills = Lan8650::receiveBufferFills};
};

struct AtTheBufferConfig : SpiConfig {
    using Traits = Kvasir::Net::ResolvedTraits<AtTheBuffer>;
};

static_assert(Kvasir::Net::tcpWindowFrames<AtTheBufferConfig::Traits>() == 2);
static_assert(sizeof(Tc6Raw<Tc6Test::Clock,
                            Spi,
                            Tc6Test::ChipSelect,
                            Tc6Test::Reset,
                            AtTheBufferConfig,
                            ContractDevice>)
              != 0);

constexpr std::size_t payloadBytes = 64;
constexpr std::size_t chunkBytes   = 4 + payloadBytes;

[[nodiscard]] std::uint32_t wordAt(std::span<std::byte const> bytes,
                                   std::size_t                at) {
    std::uint32_t value = 0;
    for(std::size_t i = 0; i < 4; ++i) {
        value = (value << 8U) | std::to_integer<std::uint32_t>(bytes[at + i]);
    }
    return value;
}

// One receive chunk: payload, then the footer (Tc6Protocol.hpp ReceiveFooter, odd parity).
[[nodiscard]] Bytes chunk(ReceiveFooter const&       footer,
                          std::span<std::byte const> payload) {
    Bytes out(payloadBytes, std::byte{0});
    std::ranges::copy(payload, out.begin());
    std::uint32_t const word
      = placeFlag(footer.synchronised, 29) | place(footer.receiveBlocksAvailable, 24, 0x1fU)
      | placeFlag(footer.dataValid, 21) | placeFlag(footer.startValid, 20)
      | placeFlag(footer.extendedStatus, 31) | placeFlag(footer.endValid, 14)
      | place(footer.endByteOffset, 8, 0x3fU) | place(footer.transmitCredits, 1, 0x1fU);
    std::array<std::byte, 4> bytes{};
    Kvasir::Net::storeBigEndian<std::uint32_t>(bytes, 0, withOddParity(word));
    out.insert(out.end(), bytes.begin(), bytes.end());
    return out;
}

struct Tc6Rig {
    using Clock = Tc6Test::Clock;
    using Driver
      = Tc6Raw<Clock, Spi, Tc6Test::ChipSelect, Tc6Test::Reset, SpiConfig, ContractDevice>;

    static constexpr std::string_view name             = "Tc6Raw";
    static constexpr bool             readyFollowsLink = false;
    static constexpr bool             restarts         = true;
    static constexpr bool             countsInjectedTx = true;
    static constexpr bool             toldOfLoss       = true;
    // The PLCA beacon lost, the chip still sends: what is staged stays.
    static constexpr bool dropsStagedAtLoss = false;
    // STATUS0.RXBOE behind a footer's EXST (Tc6Protocol.hpp Status0Bits).
    static constexpr bool reportsRxOverflow = true;
    static constexpr bool infersRxOverflow  = false;
    // The warning lines of its cases (LinkContract.hpp).
    static constexpr std::array<std::string_view, 0> saysOfLoss{};
    static constexpr std::array<std::string_view, 1> saysOfBrokenChip{"tc6: command queue stalled"};
    static constexpr std::array<std::string_view, 0> saysOfHeldTransmit{};
    static constexpr std::array<std::string_view, 1> saysOfRxOverflow{
      "tc6: chip reported a data-path error"};

    std::unique_ptr<Driver> eth;
    std::uint8_t            credits{31};
    bool                    oneChunkAPass{false};
    std::vector<Bytes> out{};   // frames put together from the driver's chunks, not handed out yet
    Bytes              building{};
    bool               inFrame{false};

    Tc6Rig() {
        Clock::reset();
        Spi::clearScript();
        Kvasir::Net::FaultInjectorT<true>::instance().disarm();
        // RESETC, which bring-up waits for, and the link up.
        Spi::registers[Spi::key(0, static_cast<std::uint16_t>(StandardRegister::status0))]
          = Status0Bits::resetComplete;
        restoreLink();
        idle();
        eth = std::make_unique<Driver>(NetFuzz::testKey());
    }

    void idle() const { Spi::idleAnswer = nothingFor(credits); }

    // The chip's answer with nothing received, and room for so many chunks.
    static std::vector<std::byte> nothingFor(std::uint8_t credits) {
        ReceiveFooter footer{};
        footer.synchronised    = true;
        footer.transmitCredits = credits;
        return chunk(footer, {});
    }

    Driver& driver() { return *eth; }

    // The driver's data chunks into frames; the exchanges dropped once read (a pass every 200 us for seconds).
    void collect() {
        for(auto const& exchange : Spi::exchanges) {
            if(exchange.mosi.size() % chunkBytes != 0) { continue; }   // a control transaction
            for(std::size_t at = 0; at < exchange.mosi.size(); at += chunkBytes) {
                auto const header = wordAt(exchange.mosi, at);
                auto const payload
                  = std::span<std::byte const>{exchange.mosi}.subspan(at + 4, payloadBytes);
                if(!bitAt(header, 21)) { continue; }   // DV clear: an idle chunk
                bool const        start = bitAt(header, 20);
                bool const        end   = bitAt(header, 14);
                std::size_t const from  = start ? fieldAt(header, 16, 0x0fU) * 4U : 0U;
                std::size_t const upTo  = end ? fieldAt(header, 8, 0x3fU) + 1U : payloadBytes;
                if(start) {
                    building.clear();
                    inFrame = true;
                }
                if(!inFrame) { continue; }
                building.insert(building.end(),
                                payload.begin() + static_cast<std::ptrdiff_t>(from),
                                payload.begin()
                                  + static_cast<std::ptrdiff_t>(std::max(from, upTo)));
                if(end) {
                    out.push_back(building);
                    inFrame = false;
                }
            }
        }
        Spi::exchanges.clear();
    }

    void pass() {
        if(oneChunkAPass && Spi::scripted.empty()) { Spi::replyWith(nothingFor(1)); }
        eth->poll();
        Spi::turn();
        collect();
        Clock::current += std::chrono::microseconds{200};
    }

    void start() {}

    // A frame from the wire, as the chip hands it over: chunk after chunk, the footer saying where it starts and
    // ends and how many more wait (RBA, five bits).
    void inject(Bytes const& frame,
                bool         extendedStatus = false) const {
        std::size_t const chunks = (frame.size() + payloadBytes - 1) / payloadBytes;
        for(std::size_t i = 0; i < chunks; ++i) {
            auto const piece = std::span<std::byte const>{frame}.subspan(
              i * payloadBytes,
              std::min(payloadBytes, frame.size() - (i * payloadBytes)));
            ReceiveFooter footer{};
            footer.synchronised  = true;
            footer.dataValid     = true;
            footer.startValid    = i == 0;
            footer.endValid      = i + 1 == chunks;
            footer.endByteOffset = static_cast<std::uint8_t>(piece.size() - 1);
            footer.receiveBlocksAvailable
              = static_cast<std::uint8_t>(std::min<std::size_t>(31, chunks - i - 1));
            footer.transmitCredits = credits;
            footer.extendedStatus  = extendedStatus && footer.endValid;
            Spi::replyWith(chunk(footer, piece));
        }
    }

    std::vector<Bytes> sent() { return std::exchange(out, {}); }

    void loseLink() const {
        Spi::registers[Spi::key(static_cast<std::uint8_t>(Lan8650::plcaStatus.map),
                                Lan8650::plcaStatus.offset)] = 0;
    }

    void restoreLink() const {
        Spi::registers[Spi::key(static_cast<std::uint8_t>(Lan8650::plcaStatus.map),
                                Lan8650::plcaStatus.offset)] = Lan8650::PlcaStatusBits::plcaStatus;
    }

    void holdTransmit(bool hold) {
        credits = hold ? 0 : 31;
        idle();
    }

    static constexpr bool readsWhileHeld = true;

    // The one whose chunks are going out.
    static constexpr std::size_t leavesAfterItsAddress = 1;

    // The chip has room for one chunk a pass: an acknowledgement of two stays at the front of the staging ring, its
    // first one sent, while the stack goes on.
    bool transfersTakeTime(bool on) {
        oneChunkAPass = on;
        credits       = on ? 0 : 31;
        idle();
        return true;
    }

    void breakChip() const {
        Kvasir::Net::FaultInjectorT<true>::instance().arm(Kvasir::Net::FaultKind::cmdQStall, 1);
    }

    [[nodiscard]] std::uint32_t restartCount() const { return eth->health().commandQStalls; }

    static int chipResets() { return Tc6Test::Reset::pulls; }

    [[nodiscard]] std::uint32_t stageDrops() const { return eth->health().stageDrops; }

    [[nodiscard]] std::uint32_t injectedTxDrops() const { return eth->health().injectedDrops; }

    [[nodiscard]] std::uint32_t stageLost() const { return eth->health().stageLost; }

    [[nodiscard]] std::size_t staged() const { return eth->txStage.size(); }

    // The receive buffer holds what the first two frames need and drops the rest; the chip says so in STATUS0.RXBOE
    // and flags it with EXST in the next footer, the second frame's last.
    [[nodiscard]] std::size_t overflowReceive(std::vector<Bytes> const& frames) const {
        constexpr std::size_t kept = 2;
        Spi::registers[Spi::key(0, static_cast<std::uint16_t>(StandardRegister::status0))]
          |= Status0Bits::receiveBufferOverflow;
        for(std::size_t i = 0; i < kept; ++i) { inject(frames[i], i + 1 == kept); }
        return kept;
    }

    [[nodiscard]] std::uint32_t rxOverflows() const { return eth->health().dataPathErrors; }
};

}   // namespace

int main() { return LinkContract::run<Tc6Rig>(); }

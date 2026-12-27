// The TC6 (10BASE-T1S) data path, driven by arbitrary bus traffic.
//
// WHY THIS TARGET EXISTS
//
// Every other target here fuzzes something that arrives from the NETWORK. This
// one fuzzes what arrives from the BUS, and the distinction matters: a bus is
// usually trusted, so its parsers get written as if the bytes were well formed.
// The CYW43 driver had exactly one bug of that shape - an SDPCM header length
// read off the wire and used unvalidated on two of three channels - and the
// only reason it was found was somebody reading it.
//
// TC6 is the better candidate for a machine to read instead:
//
//   * it is a binary chunked protocol with a 4-byte footer carrying frame
//     boundaries (SWO/EBO), credit counts, parity and a SYNC bit - every one
//     of them an offset or a length that reassembly acts on;
//   * the driver has NEVER RUN ON HARDWARE, so nothing has ever handed it a
//     chunk it did not construct itself;
//   * its unit tests supply well-formed footers by construction, which is
//     precisely the input class that cannot find a missing bound.
//
// WHAT THE INPUT MEANS
//
// A stream of 68-byte MISO chunks: 64 payload bytes then the footer word. The
// fuzzer's bytes ARE the bus, footer included, so parity, frame boundaries,
// credits and SYNC are all under its control - including combinations the chip
// would never produce, which is the point. Short trailing data is padded, so
// every input is a valid length and the fuzzer never wastes a run on framing.
//
// The oracle is ASan/UBSan plus the driver's own state: a hang, an
// out-of-bounds reassembly, or an unsigned underflow in a chunk offset all
// surface here rather than on a bus nobody is watching.

#include "Tc6Harness.hpp"
#include "TestKey.hpp"
#include "kvasir/Net/NetStack.hpp"
#include "kvasir/Net/drivers/Tc6/Lan8650BringUp.hpp"
#include "kvasir/Net/drivers/Tc6/Tc6Protocol.hpp"
#include "kvasir/Net/drivers/Tc6/Tc6Raw.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string_view>
#include <vector>

using namespace Kvasir::Tc6;
using namespace Kvasir::Net;

namespace {

struct Sizing : Kvasir::Net::BaseNetTraits {
    static constexpr Kvasir::Net::TcpSizing     tcp{.connections = 2,
                                                    .listeners   = 1,
                                                    .rxBytes     = 2048,
                                                    .txBytes     = 2048,
                                                    .oooBlocks   = 4};
    static constexpr Kvasir::Net::PacketSizing  packets{.count = 16, .largeSlots = 1};
    static constexpr Kvasir::Net::UdpSizing     udp{.sockets = 4, .rxDatagrams = 4};
    static constexpr Kvasir::Net::ServiceSizing services{.txStagingFrames = 4};
};

struct Config {
    using Traits = Kvasir::Net::ResolvedTraits<Sizing>;

    static constexpr Kvasir::Net::MacAddress mac = "de:ad:be:ef:00:03"_mac;

    static constexpr std::string_view hostname = "t1s-fuzz";

    static constexpr auto spiCeiling
      = Kvasir::Units::hertz(15'625'000);   // the host fake takes any clock

    static constexpr Kvasir::Net::StaticIpConfig ipConfig{"198.51.100.65"_ip,
                                                          "198.51.100.1"_gateway,
                                                          "255.255.255.0"_subnet_mask};
};

// Bring-up is a different state machine and a different target; this one is
// about what the driver does with chunks once it is running.
struct NoBringUp {
    enum class Failure : std::uint8_t { none };

    struct BringUp {
        explicit BringUp(int) {}

        [[nodiscard]] std::optional<Lan8650::ControlOperation> next() const { return std::nullopt; }

        void complete(std::uint32_t) {}

        [[nodiscard]] bool finished() const { return true; }

        [[nodiscard]] bool failed() const { return false; }

        [[nodiscard]] Failure failure() const { return Failure::none; }

        [[nodiscard]] std::uint8_t revision() const { return 1; }

        [[nodiscard]] std::size_t operationsIssued() const { return 0; }
    };

    static constexpr std::uint8_t blockPayloadSizeShift = 6;
    static constexpr std::size_t  receiveBufferBytes    = Kvasir::Tc6::Lan8650::receiveBufferBytes;
    static constexpr bool         usesProtectedControl  = false;

    static constexpr int options() { return 0; }

    [[nodiscard]] static constexpr std::optional<RegisterAddress>
    linkStatusRegister(int /* options */) {
        return std::nullopt;
    }

    [[nodiscard]] static constexpr bool linkIsUp(std::uint32_t) { return true; }

    [[nodiscard]] static constexpr std::string_view describe(Failure) { return "none"; }
};

using Driver
  = Tc6Raw<Tc6Test::Clock, Tc6Test::Spi, Tc6Test::ChipSelect, Tc6Test::Reset, Config, NoBringUp>;

constexpr std::size_t chunkBytes = 68;   // 64 payload + 4 footer

}   // namespace

extern "C" int LLVMFuzzerTestOneInput(std::uint8_t const* data,
                                      std::size_t         size) {
    // A whole driver per input. Chunk reassembly is stateful across chunks -
    // that is the interesting part - but state carried across INPUTS would make
    // a crash depend on everything the fuzzer ran before it, and an
    // unreproducible crash is not a finding.
    Tc6Test::Clock::reset();
    Tc6Test::Spi::clearScript();
    Tc6Test::Spi::registers[Tc6Test::Spi::key(
      0,
      static_cast<std::uint16_t>(StandardRegister::status0))] = Status0Bits::resetComplete;

    Driver driver{NetFuzz::testKey()};
    for(int i = 0; i < 40 && !driver.ready(); ++i) {
        driver.poll();
        Tc6Test::Clock::advance(std::chrono::milliseconds{5});
    }
    if(!driver.ready()) { return 0; }

    // Bounded, so one input cannot run for ever: the fuzzer's job is to find a
    // crash in a few chunks, not to soak.
    constexpr std::size_t maxChunks = 64;
    std::size_t const     chunks    = std::min(maxChunks, size / chunkBytes + 1);

    for(std::size_t index = 0; index < chunks; ++index) {
        std::vector<std::byte> chunk(chunkBytes, std::byte{0});
        std::size_t const      at = index * chunkBytes;
        for(std::size_t i = 0; i < chunkBytes && at + i < size; ++i) {
            chunk[i] = static_cast<std::byte>(data[at + i]);
        }
        Tc6Test::Spi::replyWith(std::move(chunk));
        Tc6Test::Clock::advance(std::chrono::milliseconds{1});
        driver.poll();
    }

    // And a few polls with nothing to say, so timers and recovery paths run.
    for(int i = 0; i < 4; ++i) {
        Tc6Test::Clock::advance(std::chrono::milliseconds{5});
        driver.poll();
    }
    return 0;
}

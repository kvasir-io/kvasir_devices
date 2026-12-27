#pragma once
// What the debug port layer (Dap.hpp) asks of whatever moves the bits: a chip's driver for the two pins, or a simulated
// target in a host test. A Phy sends every transfer of a call whatever the target acknowledges - the protocol's shape
// while the port's overrun detection is on (IHI 0074E B4.1.1), which the layer above sees to - and hands back what the
// line said. It retries nothing and knows no register.
//
// A DataPhasePhy can also leave out the data phase of a WAIT or FAULT, for a host that runs the port with overrun
// detection off (DataPhase::afterOk).
#include "Protocol.hpp"

#include <concepts>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <optional>
#include <span>

namespace Kvasir { namespace Swd {

    /// A call the Phy could not carry out; nothing the target did.
    enum class PhyFault : std::uint8_t {
        samplesLost,   // what the line said was not all taken: nothing of the call can be trusted
        timeout        // the transfers did not finish
    };

    /// How far a run of equal requests got.
    struct RunResult {
        /// Transfers from the first on that were acknowledged OK (a read's parity right).
        std::size_t good{};
        /// good < the run's length: what transfer `good` got instead.
        Answer stop{};
    };

    template<typename P>
    concept Phy = requires(P&                             phy,
                           std::span<std::uint32_t const> words,
                           std::size_t                    bits,
                           std::span<Transfer const>      transfers,
                           std::span<Answer>              answers,
                           std::uint8_t                   request,
                           std::span<std::uint32_t>       data) {
        /// `bits` bits driven as they are, bit 0 of words[0] first. The Phy may let idle cycles (the line low) follow.
        { phy.drive(words, bits) } -> std::same_as<std::expected<void, PhyFault>>;
        /// Each transfer in turn, answers[i] for transfers[i].
        { phy.transfer(transfers, answers) } -> std::same_as<std::expected<void, PhyFault>>;
        /// data.size() transfers of one read request back to back, data[i] what transfer i read.
        { phy.read(request, data) } -> std::same_as<std::expected<RunResult, PhyFault>>;
        /// One write of `request` per word.
        { phy.write(request, words) } -> std::same_as<std::expected<RunResult, PhyFault>>;
        /// A slower clock from now on, for a target that answers WAIT or a line that damages data. False: there is none.
        { phy.slower() } -> std::same_as<bool>;
    };

    /// Which answers a transfer's data phase follows (IHI 0074E B4.1.1: it "is only present when either: a data read or
    /// data write request is followed by a valid (OK) acknowledge response; the CTRL/STAT.ORUNDETECT flag is 0b1").
    enum class DataPhase : std::uint8_t {
        /// Every answer: the shape while CTRL/STAT.ORUNDETECT is set (B4.2.6). What a Phy does by itself.
        always,
        /// An OK only: a WAIT or FAULT ends with the turnaround behind the ACK (B4.2.3, B4.2.4) - what a port with
        /// ORUNDETECT clear wants; sent to it, `always` is a protocol error (B4.2.5). A line nobody answers on reads as
        /// no ACK and gets the data phase's time released (Table B4-6: "back off because of possible data phase"). With
        /// no sticky overrun to stop them, the transfers of a call behind a WAIT or FAULT are sent and the port may
        /// carry them out: RunResult::good counts up to the first answer that is not OK all the same.
        afterOk
    };

    /// A Phy whose data phase can follow an OK only.
    template<typename P>
    concept DataPhasePhy = Phy<P> && requires(P& phy, P const& constPhy, DataPhase phase) {
        /// From the next call on. False: this Phy cannot, the phase is what it was.
        { phy.dataPhase(phase) } -> std::same_as<bool>;
        { constPhy.dataPhase() } -> std::same_as<DataPhase>;
    };

    /// Where a Phy that looks for its sample point by itself (SampledPhy) takes the line's bits: what its last search
    /// found. In the Phy's own cycles, `cyclesPerBit` of them a period of SWCLK.
    struct SampleWindow {
        /// The cycle an answer's first bit is taken at, from the SWCLK edge on at which the target begins to drive it:
        /// what the target's delay and the way there and back come to, and the way into the bit's eye.
        std::int8_t delay{};
        /// The cycles in a row, that one the middle of them, from which every read of the search came whole.
        std::uint8_t width{};
        std::uint8_t cyclesPerBit{};

        /// The good cycles on both sides of the one taken: what the answer may come early or late by, and is read.
        [[nodiscard]] constexpr unsigned margin() const {
            return width == 0 ? 0U : (width - 1U) / 2U;
        }

        /// The cycle in front of the one taken read wrong, or the one behind it.
        [[nodiscard]] constexpr bool narrow() const { return margin() == 0; }

        bool operator==(SampleWindow const&) const = default;
    };

    /// A Phy that knows its sample point to be one a search found.
    template<typename P>
    concept SampledPhy = Phy<P> && requires(P const& phy) {
        /// nullopt: none found for the clock as it is, or the connection behind the last line sequence.
        { phy.sampleWindow() } -> std::same_as<std::optional<SampleWindow>>;
    };

}}   // namespace Kvasir::Swd

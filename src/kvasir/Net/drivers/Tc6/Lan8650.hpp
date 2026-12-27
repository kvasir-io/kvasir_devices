#pragma once
// Microchip LAN8650/1 10BASE-T1S MAC-PHY on SPI.
//
// This is the file an application includes. It binds the generic TC6 driver
// (Tc6Raw.hpp) to this particular part by supplying the chip policy - the
// bring-up sequence, what the chunk payload size is, and where link state is
// reported - and re-exports the address types an application names when it
// writes its network configuration, so `NetCfg` reads the same here as it does
// for the W5500.
//
//     using Eth = Kvasir::Tc6::Lan8650Raw<Clock, Spi,
//                                         HW::Pin::t1s_cs, HW::Pin::t1s_rst,
//                                         NetCfg>;
//
// Beyond the usual driver configuration, `NetCfg` may declare one optional
// member to describe the segment this node sits on:
//
//     static constexpr Kvasir::Tc6::Lan8650::LinkOptions tc6Link{
//       .plca = {.enable = true, .nodeIdentifier = 0, .nodeCount = 8}};
//
// Without it the chip runs plain CSMA/CD, which is the safe default: it needs
// no agreement with the other nodes on the segment, whereas PLCA needs every
// node to share a node count and hold a distinct identifier.

#include "kvasir/Net/Address.hpp"
#include "kvasir/Net/drivers/Tc6/Lan8650BringUp.hpp"
#include "kvasir/Net/drivers/Tc6/Lan8650Registers.hpp"
#include "kvasir/Net/drivers/Tc6/Tc6Protocol.hpp"
#include "kvasir/Net/drivers/Tc6/Tc6Raw.hpp"

#include <cstdint>
#include <optional>
#include <string_view>

namespace Kvasir::Tc6 {

// What an application may say about the medium this node is attached to.
// Everything here has a defensible default, which is why it is optional.
struct LinkOptions {
    Lan8650::PlcaConfiguration plca{};
    // Cut-through trades the MAC's ability to drop a corrupt frame before it
    // reaches us for lower latency. Off is the chip's own default.
    bool transmitCutThrough{false};
    bool receiveCutThrough{false};
};

namespace Detail {

    template<typename Config>
    [[nodiscard]] constexpr LinkOptions linkOptionsOf() {
        if constexpr(requires { Config::tc6Link; }) {
            return Config::tc6Link;
        } else {
            return LinkOptions{};
        }
    }

}   // namespace Detail

// ---------------------------------------------------------------------------
// The chip policy
//
// Everything Tc6Raw needs to know that is specific to this part, and nothing
// else. A second TC6 part would be a second one of these and would reuse the
// driver and the protocol layer unchanged.
// ---------------------------------------------------------------------------
template<typename Config, std::uint8_t PayloadShift = 6>
struct Lan8650Device {
    using BringUp = Lan8650::BringUp;
    using Failure = Lan8650::Failure;

    // The chunk payload is 2^this bytes. Tc6Raw sizes its buffers from the
    // same constant and asserts that the two agree, so this cannot be changed
    // here alone.
    static constexpr std::uint8_t blockPayloadSizeShift = PayloadShift;

    // The driver's control path sends plain words; the bring-up sequence
    // leaves CONFIG0.PROTE clear to match.
    static constexpr bool usesProtectedControl = false;

    // The octets of frame data the receive side can hold at most (Lan8650Registers.hpp: what the shared SRAM leaves
    // beside the transmit buffers). Tc6Raw asserts the TCP receive window fits it.
    static constexpr std::size_t receiveBufferBytes = Lan8650::receiveBufferBytes;

    [[nodiscard]] static constexpr Lan8650::Options options() {
        constexpr auto link = Detail::linkOptionsOf<Config>();
        return Lan8650::Options{.mac                   = Config::mac.octets,
                                .plca                  = link.plca,
                                .transmitCutThrough    = link.transmitCutThrough,
                                .receiveCutThrough     = link.receiveCutThrough,
                                .blockPayloadSizeShift = PayloadShift};
    }

    // Where the chip reports whether the medium is usable, if it reports it at
    // all.
    //
    // With PLCA running, that is the beacon status: a node that stops seeing
    // beacons has lost its coordinator. With PLCA disabled there is nothing to
    // report - CSMA/CD on a shared bus has no link state, and a node with
    // nobody to talk to is indistinguishable from a quiet segment - so this
    // names no register and the driver treats the link as permanently up.
    //
    // Takes the CURRENT options rather than reading Config, because the PLCA
    // role is runtime-replaceable (Tc6Raw::configureLink) and the answer has
    // to follow the role the chip actually holds.
    [[nodiscard]] static constexpr std::optional<RegisterAddress>
    linkStatusRegister(Lan8650::Options const& options) {
        if(options.plca.enable) { return Lan8650::plcaStatus; }
        return std::nullopt;
    }

    [[nodiscard]] static constexpr bool linkIsUp(std::uint32_t plcaStatus) {
        return isSet(plcaStatus, Lan8650::PlcaStatusBits::plcaStatus);
    }

    // What the chip is told when linkIsUp() changes. With the beacon gone it falls back to CSMA/CD, where collision
    // detection must be on; with the beacon there it is better off (data sheet 8.5; AN1760 "Managing Collision
    // Detection"). Written once at bring-up for PLCA, it left a follower without a coordinator sending blind.
    [[nodiscard]] static constexpr Lan8650::ControlOperation linkStatusWrite(bool up) {
        return {.write   = true,
                .address = Lan8650::collisionDetectControl0,
                .value   = up ? Lan8650::collisionDetectForPlca : Lan8650::collisionDetectForCsma};
    }

    // The STATUS1 bits that ask for a reset of the chip, and IMASK1 with all of them masked, which a reset of the chip
    // undoes with the rest of its configuration (Tc6Raw::chipErrorConfirmed).
    static constexpr std::uint32_t chipErrors       = Lan8650::Status1Bits::resetRequired;
    static constexpr std::uint32_t chipErrorsMasked = Lan8650::interruptMask1Reset;

    [[nodiscard]] static constexpr std::string_view describe(Failure failure) {
        return Lan8650::describe(failure);
    }
};

// ---------------------------------------------------------------------------
// The driver, bound to this part
// ---------------------------------------------------------------------------
template<typename Clock,
         typename SPI,
         typename Cs,
         typename Rst,
         typename Config,
         typename DriverTraits = DefaultTraits>
using Lan8650Raw = Tc6Raw<Clock, SPI, Cs, Rst, Config, Lan8650Device<Config>, DriverTraits>;

}   // namespace Kvasir::Tc6

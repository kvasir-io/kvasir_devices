#pragma once

#include "BulkEndpoints.hpp"
#include "Config.hpp"
#include "Descriptors.hpp"
#include "Device.hpp"
#include "Mixins.hpp"

#include <cstddef>
#include <cstdint>
#include <span>

namespace Kvasir::USB::SimpleBulk {
namespace Descriptors {
    /// One vendor bulk interface: one IN endpoint, plus the matching OUT endpoint when the
    /// interface is bidirectional. bInterfaceProtocol tells a host the device's interfaces apart;
    /// StringIndex is its iInterface (0: none).
    template<std::uint8_t InterfaceID,
             std::uint8_t DataEndpointID,
             bool         Bidirectional,
             std::uint8_t Protocol,
             std::uint8_t StringIndex>
    consteval auto makeInterfaceDescriptorArrays() {
        constexpr USB::Descriptors::Interface interfaceDescriptor{
          .bInterfaceNumber{InterfaceID},
          .bAlternateSetting{0},
          .bNumEndpoints{Bidirectional ? std::uint8_t{2} : std::uint8_t{1}},
          .bInterfaceClass{255},
          .bInterfaceSubClass{0},
          .bInterfaceProtocol{Protocol},
          .iInterface{StringIndex}};

        constexpr auto dataInEndpointDescriptor
          = USB::Descriptors::endpoint(EndpointDirection::in,
                                       DataEndpointID,
                                       EndpointTransferType::bulk);
        constexpr auto dataOutEndpointDescriptor
          = USB::Descriptors::endpoint(EndpointDirection::out,
                                       DataEndpointID,
                                       EndpointTransferType::bulk);

        if constexpr(Bidirectional) {
            return USB::Descriptors::generateArray(interfaceDescriptor,
                                                   dataOutEndpointDescriptor,
                                                   dataInEndpointDescriptor);
        } else {
            return USB::Descriptors::generateArray(interfaceDescriptor, dataInEndpointDescriptor);
        }
    }
}   // namespace Descriptors

/// A vendor bulk interface, in the shape the application needs:
///
///   Framed          send() is one message, and the host reads exactly that message. Without it
///                   the endpoint carries a byte stream: write() what there is room for, flush()
///                   where the host's transfer should end.
///   Bidirectional   an OUT endpoint too, whose data waits in getRecvBuffer() and whose queue
///                   NAKs the host when it is full.
///   Protocol        bInterfaceProtocol, to tell a device's interfaces apart on the host.
///
/// Its string (iInterface) is the config's interfaceString(FirstInterfaceNumber), where it has
/// one (Config.hpp); Config::shortMessages(FirstInterfaceNumber) makes a framed one send each
/// message as one packet with no zero-length packet behind a full one (BulkEndpoints.hpp).
///
/// A device with several of these addresses them by their type rather than through the device:
///
///     using Commands = Kvasir::USB::SimpleBulk::Mixin<Clock, Config, Usb, 0, 1>;
///     Commands::send(payload);
template<typename Clock,
         typename Config,
         typename Derived,
         std::size_t  FirstInterfaceNumber,
         std::size_t  FirstEndpointNumber,
         bool         Framed        = true,
         bool         Bidirectional = true,
         std::uint8_t Protocol      = 0>
struct Mixin {
private:
    friend Derived;
    friend struct Kvasir::USB::MixinTraits;

    using Self = Mixin<Clock,
                       Config,
                       Derived,
                       FirstInterfaceNumber,
                       FirstEndpointNumber,
                       Framed,
                       Bidirectional,
                       Protocol>;

    static constexpr std::size_t dataEndpointNumber = FirstEndpointNumber;
    static constexpr std::size_t interfaceCount     = 1;
    static constexpr std::size_t endpointCount      = 1;

    static constexpr auto interfaceDescriptor
      = Descriptors::makeInterfaceDescriptorArrays<FirstInterfaceNumber,
                                                   dataEndpointNumber,
                                                   Bidirectional,
                                                   Protocol,
                                                   interfaceStringIndex<Config>(
                                                     FirstInterfaceNumber)>();

    using DataEndpointHandler = Kvasir::USB::Detail::BulkDataAdapter<Clock,
                                                                     Config,
                                                                     Derived,
                                                                     Self,
                                                                     FirstInterfaceNumber,
                                                                     dataEndpointNumber,
                                                                     Framed,
                                                                     Bidirectional>;

    // Callbacks
    static void setupEndpointsCallback() { DataEndpointHandler::setupEndpointsCallback(); }

    static bool setupPacketRequestCallback(SetupPacket const& pkt) {
        return Detail::handleSetInterface<Derived, &DataEndpointHandler::restart>(
                 pkt,
                 FirstInterfaceNumber)
            || DataEndpointHandler::setupPacketRequestCallback(pkt);
    }

    static bool endpointHandlerCallback(std::size_t epNum,
                                        bool        in) {
        return DataEndpointHandler::endpointHandlerCallback(epNum, in);
    }

    static bool abortDoneCallback(std::size_t epNum,
                                  bool        in) {
        return DataEndpointHandler::abortDoneCallback(epNum, in);
    }

    static void resetCallback() { DataEndpointHandler::resetCallback(); }

    static void configuredCallback(std::uint8_t configuration) {
        DataEndpointHandler::configuredCallback(configuration);
    }

public:
    /// Connected means configured: a vendor bulk interface has no "open" the way CDC-ACM has DTR.
    static bool isConnected() { return Derived::isConfigured(); }

    static bool isSendReady() { return DataEndpointHandler::isSendReady() && isConnected(); }

    static bool send(std::span<std::byte const> data) { return DataEndpointHandler::send(data); }

    static std::size_t write(std::span<std::byte const> data)
        requires(!Framed)
    {
        return DataEndpointHandler::write(data);
    }

    static std::size_t writeAvailable() { return DataEndpointHandler::writeAvailable(); }

    static void flush()
        requires(!Framed)
    {
        DataEndpointHandler::flush();
    }

    static auto& getRecvBuffer()
        requires Bidirectional
    {
        return DataEndpointHandler::getRecvBuffer();
    }

    /// Where the IN side stands, for a test or a log that wants to report it.
    static auto sendDiagnostics() { return DataEndpointHandler::sendDiagnostics(); }

    /// The RAM its endpoints take (BulkDataAdapter::ramBytes).
    static constexpr std::size_t ramBytes = DataEndpointHandler::ramBytes;

    /// Zero what this interface received and the application has read (BulkDataAdapter::wipeReceived, BulkEndpoints.hpp):
    /// for requests that carry secrets, called once one is read, before its answer goes out. False while a packet waits
    /// in the controller unread: call it again later.
    static bool wipeReceived()
        requires Bidirectional
    {
        return DataEndpointHandler::wipeReceived();
    }

    /// What SET_INTERFACE does to this interface, asked by the application: everything queued both ways dropped, the
    /// packets the controller holds taken back, the data toggles at DATA0 and a halt ended (BulkDataAdapter::restart;
    /// USB 2.0 specification 9.1.1.5 and 9.4.5).
    /// For a protocol whose sessions begin with a request of its own: nothing the session before left reaches the
    /// next one. The host's side of the toggles is its own to reset before the first packet (a SET_INTERFACE of its
    /// own, or CLEAR_FEATURE(ENDPOINT_HALT) on each endpoint). From the application or from inside the interrupt.
    static void restart() {
        Derived::withIsrMasked([] { DataEndpointHandler::restart(); });
    }

    /// A session of a protocol of its own begins, the host having restarted the interface just before (its
    /// SET_INTERFACE, which resets both sides' data toggles): nothing the session before left reaches the new one -
    /// what is queued to send dropped and its packets taken back, what was received dropped - but the OUT endpoint
    /// stays armed with its toggle (BulkDataAdapter::newSession): the host may write at once. restart() instead
    /// cancels OUT too and sets its toggle to DATA0 on the device's side alone - right only when the host resets its
    /// own after the request. From the application or from inside the interrupt.
    static void newSession() {
        Derived::withIsrMasked([] { DataEndpointHandler::newSession(); });
    }

    /// The interface's endpoints halted, as SET_FEATURE(ENDPOINT_HALT) halts one: every transfer of the host on them
    /// ends with a STALL until it clears the halt, or SET_INTERFACE or SET_CONFIGURATION ends it - how a device tells
    /// a host that what it began there is over. What is queued stays; restart() drops it.
    static void halt() {
        Derived::withIsrMasked([] {
            DataEndpointHandler::In::halt();
            if constexpr(Bidirectional) { DataEndpointHandler::Out::halt(); }
        });
    }
};

/// A byte stream in both directions.
template<typename Clock,
         typename Config,
         typename Derived,
         std::size_t FirstInterfaceNumber,
         std::size_t FirstEndpointNumber>
using StreamMixin
  = Mixin<Clock, Config, Derived, FirstInterfaceNumber, FirstEndpointNumber, false, true, 4>;

/// Device-to-host only, in messages.
template<typename Clock,
         typename Config,
         typename Derived,
         std::size_t FirstInterfaceNumber,
         std::size_t FirstEndpointNumber>
using InMixin
  = Mixin<Clock, Config, Derived, FirstInterfaceNumber, FirstEndpointNumber, true, false, 2>;
}   // namespace Kvasir::USB::SimpleBulk

namespace Kvasir::USB {
/// A vendor bulk device: SimpleBulk::Mixin as interface 0, plus whatever further mixins. Device
/// class EF/02/01: a composite device.
template<template<typename, typename> class BackendT,
         typename Clock,
         typename Config,
         template<typename, typename, typename, std::size_t, std::size_t> class... Mixins>
using Bulk = Device<BackendT,
                    Clock,
                    Config,
                    DeviceClass::miscellaneous,
                    DeviceClass::commonClass,
                    0,   // FirstInterfaceNumber
                    1,   // FirstEndpointNumber
                    SimpleBulk::Mixin,
                    Mixins...>;
}   // namespace Kvasir::USB

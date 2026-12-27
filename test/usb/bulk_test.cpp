// A vendor bulk device with a byte-stream interface and the WinUSB descriptors: write() and
// flush(), the BOS and MS OS 2.0 descriptors, SET_INTERFACE, and the picotool-style reset
// interface with a chip's actions plugged in. Against both kinds of controller.
#include "UsbHost.hpp"
//
#include <algorithm>
#include <chrono>
#include <kvasir/Devices/USB/SimpleBulk.hpp>
#include <kvasir/Devices/USB/VendorReset.hpp>
#include <kvasir/Devices/USB/WinUsb.hpp>
#include <span>
#include <string>
#include <string_view>
#include <vector>

using namespace Kvasir::Test;
using namespace Kvasir::Test::Usb;
using DT = Kvasir::USB::DescriptorType;

namespace {
struct Config : TestConfig {
    static constexpr auto        productString  = "bulk";
    static constexpr auto        productId      = 0x0003;
    static constexpr std::size_t sendBufferSize = 256;
    static constexpr std::size_t recvBufferSize = 256;
};

struct ResetActions {
    static inline int bootloaders{};
    static inline int reboots{};

    static void bootloader() { ++bootloaders; }

    static void reboot() { ++reboots; }
};

template<typename C, typename Cfg, typename D, std::size_t I, std::size_t E>
using Reset = Kvasir::USB::VendorReset::Mixin<C, Cfg, D, I, E, ResetActions>;

template<typename Fake>
void run(char const* name) {
    // interface 0: messages on endpoint 1; interface 1: the byte stream on endpoint 2;
    // interface 2: the reset interface; WinUsb has no interface of its own.
    using Device = Kvasir::USB::Bulk<Fake::template Backend,
                                     Clock,
                                     Config,
                                     Kvasir::USB::SimpleBulk::StreamMixin,
                                     Reset,
                                     Kvasir::USB::WinUsb::Mixin>;
    using Host   = UsbHost<Fake, Device>;
    using Data   = Kvasir::USB::SimpleBulk::Mixin<Clock, Config, Device, 0, 1>;
    using Stream = Kvasir::USB::SimpleBulk::StreamMixin<Clock, Config, Device, 1, 2>;
    std::printf("== %s\n", name);

    testCase("WinUSB raises bcdUSB to 2.01 and adds the BOS and MS OS 2.0 descriptors");
    Host::plugIn();
    check(Host::enumerate(), "enumerated");
    {
        auto const dev = Host::getDescriptor(DT::device, 0, 18);
        check(dev.ok() && std::to_integer<int>(dev.data[2]) == 0x01
                && std::to_integer<int>(dev.data[3]) == 0x02,
              "bcdUSB 0x0201");
        auto const bos = Host::getDescriptor(DT::bos, 0, 255);
        check(bos.ok() && bos.data.size() > 5, "a BOS descriptor");
        auto const msos
          = Host::controlIn(Host::makeSetup(vendorFromDevice,
                                            std::uint8_t{0x57},
                                            0,
                                            Kvasir::USB::WinUsb::MsOs20::descriptorIndex,
                                            1024));
        check(msos.ok() && msos.data.size() > 10, "the MS OS 2.0 descriptor set");
    }

    testCase("messages and the byte stream side by side, each on its own endpoint");
    {
        auto const msg = pattern(100);
        check(Data::isSendReady() && Data::send(msg), "a message on interface 0");
        auto const bytes = pattern(64, 1);
        checkEq(Stream::write(bytes), 64U, "64 bytes into the stream");
        check(Host::bulkIn(1).data == msg, "the message");
        auto r = Host::bulkIn(2);
        check(r.data == bytes && !r.endedShort, "the stream's packet, and the transfer stays open");
        Stream::flush();
        r = Host::bulkIn(2);
        check(r.data.empty() && r.endedShort, "flush() after a full packet: a zero-length one");
        checkEq(Stream::write(pattern(10, 2)), 10U, "10 more");
        Stream::flush();
        r = Host::bulkIn(2);
        check(r.data.size() == 10 && r.data1.size() == 1, "a short packet needs none");
        Stream::flush();
        check(Host::bulkIn(2).data1.empty(), "and a flush with nothing written sends nothing");
        std::size_t const room = Stream::writeAvailable();
        check(room > 0 && room <= 256, "the send buffer's room");
        checkEq(Stream::write(pattern(1000, 3)), room, "write() takes what there is room for");
        checkEq(Host::bulkIn(2, room).data.size(), room, "which the host reads");
    }

    testCase("SET_INTERFACE restarts that interface only");
    {
        check(Data::send(pattern(200, 4)), "a message in flight on interface 0");
        checkEq(Stream::write(pattern(100, 5)), 100U, "and stream bytes on interface 1");
        check(Host::controlOut(Host::makeSetup(toInterface, Setup::Request::setInterface, 0, 1, 0))
                .ok(),
              "SET_INTERFACE(1, 0)");
        check(Host::bulkIn(2).data.empty(), "the stream's bytes are dropped");
        check(Host::bulkIn(1).data == pattern(200, 4), "the message is not");
        check(Host::controlOut(Host::makeSetup(toInterface, Setup::Request::setInterface, 1, 1, 0))
                .stalled,
              "there is no alternate setting 1");
        auto const alt
          = Host::controlIn(Host::makeSetup(fromInterface, Setup::Request::getInterface, 0, 1, 1));
        check(alt.ok() && std::to_integer<int>(alt.data[0]) == 0, "GET_INTERFACE: 0");
    }

    // restart() and halt(), what a protocol with sessions of its own does with an interface. Mutations: restart()
    // leaving the ring (the old bytes arrive), the toggle not reset (DATA1 first), halt() halting IN only (the OUT is
    // taken), halting the other interface too (its message stalls).
    testCase("restart() and halt(): the application drops what is queued, and ends the interface");
    {
        auto& received = Stream::getRecvBuffer();
        checkEq(received.size(), 0U, "the stream's OUT side, read after the SET_INTERFACE before");
        checkEq(Stream::write(pattern(100, 6)), 100U, "stream bytes queued for the host");
        checkEq(Host::bulkOut(2, pattern(20, 7)), 20U, "and 20 bytes from the host");
        Stream::restart();
        Host::pump();   // where the controller answers a cancel later
        check(Host::bulkIn(2).data.empty(), "restart(): what was queued for the host is dropped");
        checkEq(received.size(), 0U, "and what came from it");
        checkEq(Stream::write(pattern(10, 8)), 10U, "a new byte stream");
        Stream::flush();
        auto const fresh = Host::bulkIn(2);
        check(fresh.data == pattern(10, 8) && fresh.data1 == std::vector<bool>{false},
              "goes out alone, from DATA0");
        checkEq(Host::bulkOut(2, pattern(5, 9)), 5U, "the host's bytes are taken again");
        checkEq(received.size(), 5U, "and arrive");
        checkEq(Stream::write(pattern(3, 10)), 3U, "three more bytes queued");
        Stream::halt();
        check(Host::bulkIn(2).stalled, "halt(): an IN of the host gets a STALL");
        check(Fake::hostOut(2, pattern(4, 11)) == Fake::Handshake::stall, "so does an OUT");
        check(Data::isSendReady() && Data::send(pattern(10, 12)), "the other interface goes on");
        check(Host::bulkIn(1).data == pattern(10, 12), "its message arrives");
        check(Host::controlOut(Host::makeSetup(toInterface, Setup::Request::setInterface, 0, 1, 0))
                .ok(),
              "SET_INTERFACE(1, 0) ends the halt");
        Host::pump();
        checkEq(received.size(), 0U, "and drops what was queued from the host");
        check(Host::bulkIn(2).data.empty(), "and for it");
        checkEq(Host::bulkOut(2, pattern(6, 13)), 6U, "the host's OUT is taken again");
        checkEq(Stream::write(pattern(7, 14)), 7U, "and the device's IN");
        Stream::flush();
        check(Host::bulkIn(2).data == pattern(7, 14), "which arrives");
        std::vector<std::byte> left(6);
        check(received.popInto(left) && left == pattern(6, 13), "both ways");
    }

    // A protocol with sessions restarts the interface, and the host writes the next session's first bytes at once,
    // before the reading side has looked again. Mutations: arming only after the reading side's drop (the bytes are
    // refused - on an RP2350 an arm that then meets the host's retries loses the packet as a toggle error), the drop
    // taking everything queued (the new bytes go with the old).
    testCase(
      "restart(): the next bytes from the host are taken at once and kept, the old ones dropped");
    {
        checkEq(Host::bulkOut(2, pattern(20, 70)), 20U, "20 bytes of the session before");
        Stream::restart();
        Host::pump();   // where the controller answers a cancel later
        checkEq(Host::bulkOut(2, pattern(9, 71)),
                9U,
                "the next session's first bytes, taken while the reading side is not there");
        auto& received = Stream::getRecvBuffer();
        checkEq(received.size(), 9U, "they alone are queued");
        std::vector<std::byte> got(9);
        check(received.popInto(got) && got == pattern(9, 71), "the new ones");
        Stream::restart();
        Host::pump();
        checkEq(received.size(), 0U, "a restart with nothing new: nothing");
        checkEq(Host::bulkOut(2, pattern(5, 72)), 5U, "and bytes after it");
        checkEq(received.size(), 5U, "arrive");
        std::vector<std::byte> last(5);
        check(received.popInto(last) && last == pattern(5, 72), "whole");
    }

    // newSession(), a protocol's own session begun after the host restarted the interface itself (its SET_INTERFACE):
    // the OUT endpoint stays armed with its toggle, only what came before is dropped. The old full packets leave a
    // transfer of several packets open (taken back and dropped), and the toggle at DATA1. Mutations: newSession() as
    // restart() (the host's next packet NAKed until the controller answers the cancel, the device's toggle at DATA0
    // where the host's is at DATA1 - on an RP2350 that packet is ACKed and dropped), the received bytes kept, IN's
    // queue kept.
    testCase(
      "newSession(): the host's next bytes are taken at once, with its toggle; the old ones "
      "dropped");
    {
        auto& received = Stream::getRecvBuffer();
        checkEq(Host::bulkOut(2, pattern(64, 80)), 64U, "a packet of the session before");
        if(!Fake::endpoints[2][0].data1) {
            checkEq(Host::bulkOut(2, pattern(64, 84)), 64U, "and one more, for DATA1 next");
        }
        check(Fake::endpoints[2][0].data1, "the host's next packet is a DATA1");
        checkEq(Stream::write(pattern(30, 81)), 30U, "and 30 bytes queued for the host");
        Stream::newSession();
        check(Fake::endpoints[2][0].data1, "the OUT toggle stays where the host has it");
        check(Fake::hostOut(2, pattern(9, 82)) == Fake::Handshake::ack,
              "the next session's first packet: taken at once, nothing in between");
        Host::pump();
        checkEq(received.size(), 9U, "it alone is queued");
        std::vector<std::byte> got(9);
        check(received.popInto(got) && got == pattern(9, 82), "the new bytes");
        check(Host::bulkIn(2).data.empty(), "what was queued for the host is dropped");
        checkEq(Stream::write(pattern(4, 83)), 4U, "a new byte stream");
        Stream::flush();
        auto const fresh = Host::bulkIn(2);
        check(fresh.data == pattern(4, 83) && fresh.data1 == std::vector<bool>{false},
              "goes out alone, from DATA0");
    }

    // A transfer gathered in place that completed before a session's start or a stop, its completion not handled
    // yet (a SAM interrupt handles EP0's SETUP before the endpoint's completion): its bytes are the session before's.
    // Mutations: bufferDone() pushing them anyway, dropReceived() or takeBack() not marking the completion.
    if constexpr(Fake::inPlace) {
        testCase("newSession() and restart(): a completion still to come is the session before's");
        auto& received = Stream::getRecvBuffer();
        checkEq(received.size(), 0U, "nothing queued");
        check(Fake::hostOut(2, pattern(64, 90)) == Fake::Handshake::ack
                && Fake::hostOut(2, pattern(10, 91)) == Fake::Handshake::ack,
              "a transfer the host ends with a short packet, its completion not handled");
        Stream::newSession();
        Host::pump();
        checkEq(received.size(), 0U, "newSession(): its bytes dropped at its completion");
        checkEq(Host::bulkOut(2, pattern(7, 92)), 7U, "the next bytes");
        checkEq(received.size(), 7U, "alone");
        std::vector<std::byte> first(7);
        check(received.popInto(first) && first == pattern(7, 92), "whole");
        check(Fake::hostOut(2, pattern(64, 93)) == Fake::Handshake::ack
                && Fake::hostOut(2, pattern(10, 94)) == Fake::Handshake::ack,
              "again, before a SET_INTERFACE");
        Stream::restart();
        Host::pump();
        checkEq(received.size(), 0U, "restart(): dropped too");
        checkEq(Host::bulkOut(2, pattern(5, 95)), 5U, "the next bytes");
        std::vector<std::byte> second(5);
        check(received.popInto(second) && second == pattern(5, 95), "arrive alone");
        checkEq(received.size(), 0U, "and nothing after them");
    }

    // sendDiagnostics().armedBytes, what a protocol tells a host that has not read from one whose transfer ended full
    // by. Mutations: counting the zero-length packet's slot as full, counting every slot rather than the armed ones.
    testCase(
      "sendDiagnostics(): the bytes with the controller, none for a zero-length packet alone");
    {
        checkEq(Stream::write(pattern(10, 15)), 10U, "10 bytes");
        Stream::flush();
        auto const ten = Stream::sendDiagnostics();
        check(ten.armed && ten.armedBytes == 10 && ten.queuedBytes == 0 && ten.heldBytes == 0,
              "all 10 with the controller");
        check(Host::bulkIn(2).data == pattern(10, 15), "read");
        auto const none = Stream::sendDiagnostics();
        check(!none.armed && none.armedBytes == 0, "nothing armed after it");
        checkEq(Stream::write(pattern(64, 16)), 64U, "one whole packet");
        Stream::flush();
        auto const full = Host::bulkIn(2, 64);
        check(full.data == pattern(64, 16) && !full.endedShort,
              "a host that asked for 64 bytes has its transfer whole");
        Host::pump();
        auto const zlp = Stream::sendDiagnostics();
        check(zlp.armed && zlp.armedBytes == 0 && zlp.queuedBytes == 0,
              "the zero-length packet behind it is armed and carries nothing");
        auto const end = Host::bulkIn(2);
        check(end.data.empty() && end.endedShort, "the next read takes it");
    }

    testCase("the reset interface runs the chip's actions, and only for its own requests");
    {
        ResetActions::bootloaders = 0;
        ResetActions::reboots     = 0;
        check(Host::controlOut(Host::makeSetup(toInterface, Setup::Request::clearFeature, 0, 2, 0))
                .stalled,
              "a standard request to it is not a reboot");
        checkEq(ResetActions::bootloaders + ResetActions::reboots, 0, "nothing ran");
        Fake::hostSetup(
          Host::makeSetup(vendorToInterface, Kvasir::USB::VendorReset::bootselRequest, 0, 2, 0));
        Host::pump();
        checkEq(ResetActions::bootloaders, 1, "request 1: the bootloader");
        Fake::hostSetup(
          Host::makeSetup(vendorToInterface, Kvasir::USB::VendorReset::flashRequest, 0, 2, 0));
        Host::pump();
        checkEq(ResetActions::reboots, 1, "request 2: a reboot");
    }

    // Host to device. Where the controller gathers a transfer by itself, whole packets without a
    // short one behind them wait in it: the reading side has to get them all the same, in order,
    // once, and a halt clear must not lose what was acknowledged.
    auto readAll = [] {
        std::vector<std::byte> got;
        std::byte              b{};
        while(Data::getRecvBuffer().popInto(b)) { got.push_back(b); }
        return got;
    };
    auto const readWithin = [&](std::chrono::milliseconds time) {
        auto got = readAll();
        for(auto waited = std::chrono::milliseconds{0}; waited < time; ++waited) {
            Clock::advance(std::chrono::milliseconds{1});
            auto const more = readAll();
            got.insert(got.end(), more.begin(), more.end());
        }
        return got;
    };

    testCase("host to device: what the host wrote arrives, whatever its length");
    {
        check(readWithin(std::chrono::milliseconds{5}).empty(), "nothing is waiting");
        for(std::size_t const length : {1U, 63U, 64U, 65U, 128U, 192U, 256U, 257U, 600U}) {
            // The queue is smaller than the longest of these: the host is held back until the
            // application has read, so both take turns.
            auto const             data = pattern(length, static_cast<unsigned>(length));
            std::vector<std::byte> got;
            std::size_t            sent = 0;
            for(int turn = 0; turn != 40 && got.size() != length; ++turn) {
                sent += Host::bulkOut(1, std::span{data}.subspan(sent));
                auto const more = readWithin(std::chrono::milliseconds{3});
                got.insert(got.end(), more.begin(), more.end());
            }
            checkEq(sent, length, "the device takes all of it");
            check(got == data, "and hands it up, whole and in order");
        }
    }

    testCase("host to device: a write that ends in a short packet needs no waiting");
    {
        auto const data = pattern(100, 77);
        checkEq(Host::bulkOut(1, data), 100U, "taken");
        check(readAll() == data, "there at once");
    }

    // wipeReceived(): a request that carried a secret is read, and nothing of it stays in the receive queue or the
    // staging - what was not read yet stays as it came. Mutation: Queue::wipeFree() leaving the slots (or
    // wipeReceived() not calling it) - the secret is found in the queue.
    testCase("host to device: wipeReceived() zeroes what was read and keeps what was not");
    {
        using Out = Kvasir::USB::Detail::BulkOutEndpoint<Clock, Device, 1, Config::recvBufferSize>;
        auto const holdsRunOf
          = [](std::span<std::byte const> where, std::span<std::byte const> secret) {
                return !std::ranges::search(where, secret.first(16)).empty();
            };
        auto const secret = pattern(100, 91);
        checkEq(Host::bulkOut(1, secret), 100U, "taken");
        check(readAll() == secret, "read");
        auto const queueBytes   = std::as_bytes(std::span{&Out::queue, 1});
        auto const stagingBytes = std::as_bytes(std::span{Out::staging});
        check(holdsRunOf(queueBytes, secret) || holdsRunOf(stagingBytes, secret),
              "read and gone from the queue's size, it is still in its storage");
        auto const unread = pattern(40, 92);
        checkEq(Host::bulkOut(1, unread), 40U, "40 more, not read yet");
        check(Data::wipeReceived(), "wiped");
        check(!holdsRunOf(queueBytes, secret), "nothing of what was read is left in the queue");
        check(!holdsRunOf(stagingBytes, secret), "nor in the staging");
        check(readAll() == unread, "what was not read comes out as it came");
    }

    testCase("host to device: whole packets, then more - order is kept across the take-back");
    {
        auto const first  = pattern(128, 31);
        auto const second = pattern(70, 32);
        checkEq(Host::bulkOut(1, first), 128U, "two full packets");
        auto got = readWithin(std::chrono::milliseconds{1});   // looked at, not yet given up on
        checkEq(Host::bulkOut(1, second), 70U, "a full and a short one behind them");
        auto const rest = readWithin(std::chrono::milliseconds{5});
        got.insert(got.end(), rest.begin(), rest.end());
        auto expected = first;
        expected.insert(expected.end(), second.begin(), second.end());
        check(got == expected, "198 bytes, in order, once");
    }

    testCase("host to device: a nearly full queue - a transfer is never larger than its room");
    {
        // The queue holds 255 bytes. What is armed has to fit behind what is already there, in
        // whole packets, also when it is taken back half filled.
        auto const first = pattern(100, 61);
        checkEq(Host::bulkOut(1, first), 100U, "100 bytes queued and left there: room for 155");
        auto const second = pattern(64, 62);
        checkEq(Host::bulkOut(1, second), 64U, "a full packet into the two that fit");
        // Looked at twice without reading: taken back into the queue, which leaves room for 91.
        // (Where packets are armed one by one it is there at once.)
        static_cast<void>(Data::getRecvBuffer().size());
        Clock::advance(std::chrono::milliseconds{3});
        checkEq(Data::getRecvBuffer().size(), 164U, "both are in the queue");
        auto const third = pattern(64, 63);
        checkEq(Host::bulkOut(1, third), 64U, "one more packet fits");
        checkEq(Host::bulkOut(1, pattern(64, 64)), 0U, "and then none: room for 27");
        auto expected = first;
        expected.insert(expected.end(), second.begin(), second.end());
        expected.insert(expected.end(), third.begin(), third.end());
        check(readWithin(std::chrono::milliseconds{5}) == expected, "228 bytes, in order, once");
        auto const after = pattern(30, 65);
        checkEq(Host::bulkOut(1, after), 30U, "read empty, the endpoint takes data again");
        check(readAll() == after, "which arrives");
    }

    testCase("host to device: a halt clear keeps what was acknowledged");
    {
        auto const data = pattern(128, 41);
        checkEq(Host::bulkOut(1, data), 128U, "two full packets, acknowledged");
        check(Host::setHalt(0x01).ok(), "SET_FEATURE(ENDPOINT_HALT)");
        check(Host::clearHalt(0x01).ok(), "CLEAR_FEATURE(ENDPOINT_HALT)");
        check(readWithin(std::chrono::milliseconds{5}) == data, "they are read all the same");
        auto const after = pattern(10, 42);
        checkEq(Host::bulkOut(1, after), 10U, "and the endpoint takes data again");
        check(readAll() == after, "which arrives");
    }

    testCase("host to device: a reconfiguration drops what the controller still held");
    {
        checkEq(Host::bulkOut(1, pattern(64, 51)), 64U, "one full packet, acknowledged");
        check(Host::controlOut(Host::makeSetup(toDevice, Setup::Request::setConfiguration, 1, 0, 0))
                .ok(),
              "SET_CONFIGURATION(1)");
        check(readWithin(std::chrono::milliseconds{5}).empty(), "gone, like the queue");
        auto const after = pattern(30, 52);
        checkEq(Host::bulkOut(1, after), 30U, "new data is taken");
        check(readAll() == after, "and arrives alone");
    }

    checkEq(Fake::violations, 0, "the device kept to the backend contract throughout");
}

// An interface with a string of its own and short messages (CMSIS-DAP v2's interface: the host finds it by its
// string, and reads each response with a read of one packet).
struct NamedConfig : TestConfig {
    static constexpr auto productString = "named";
    static constexpr auto productId     = 0x0004;

    static constexpr std::size_t sendBufferSize(std::size_t interfaceNumber) {
        return interfaceNumber == 1 ? 64 : 256;
    }

    static constexpr std::size_t recvBufferSize(std::size_t) { return 256; }

    static constexpr std::string_view interfaceString(std::size_t interfaceNumber) {
        return interfaceNumber == 1 ? std::string_view{"Kvasir test CMSIS-DAP"}
                                    : std::string_view{};
    }

    static constexpr bool shortMessages(std::size_t interfaceNumber) {
        return interfaceNumber == 1;
    }
};

template<typename Fake>
void runNamed(char const* name) {
    using Device = Kvasir::USB::
      Bulk<Fake::template Backend, Clock, NamedConfig, Kvasir::USB::SimpleBulk::Mixin>;
    using Host  = UsbHost<Fake, Device>;
    using Plain = Kvasir::USB::SimpleBulk::Mixin<Clock, NamedConfig, Device, 0, 1>;
    using Named = Kvasir::USB::SimpleBulk::Mixin<Clock, NamedConfig, Device, 1, 2>;
    std::printf("== %s, an interface's string and short messages\n", name);

    testCase("an interface's own string: iInterface 5 on interface 1, none on interface 0");
    Host::plugIn();
    check(Host::enumerate(), "enumerated");
    {
        auto const config = Host::getDescriptor(DT::configuration, 0, 255);
        check(config.ok(), "the configuration descriptor");
        std::vector<int> strings;
        for(std::size_t at = 0; at + 1 < config.data.size();
            at += std::to_integer<std::size_t>(config.data[at]))
        {
            if(std::to_integer<int>(config.data[at]) == 0) { break; }
            if(std::to_integer<int>(config.data[at + 1]) == 4 && at + 8 < config.data.size()) {
                strings.push_back(std::to_integer<int>(config.data[at + 8]));
            }
        }
        check((strings == std::vector<int>{0, 5}), "iInterface 0 and 5");
        auto const  text = Host::getDescriptor(DT::string, 5, 255);
        std::string seen;
        for(std::size_t i = 2; i + 1 < text.data.size(); i += 2) {
            seen.push_back(static_cast<char>(std::to_integer<int>(text.data[i])));
        }
        check(text.ok() && std::to_integer<std::size_t>(text.data[0]) == text.data.size()
                && seen == "Kvasir test CMSIS-DAP",
              "string 5: the interface's");
        check(Host::getDescriptor(DT::string, 4, 255).stalled,
              "string 4 (interface 0 has none): STALL");
        check(Host::getDescriptor(DT::string, 6, 255).stalled, "string 6 (no interface 2): STALL");
    }

    // Mutation: the zero-length packet kept behind a full short message (the 10-byte one reads as an empty one).
    testCase(
      "short messages: one packet each, none behind a full one; the other interface keeps its ZLP");
    {
        check(Named::send(pattern(64, 1)), "a 64-byte message");
        check(Named::send(pattern(10, 2)), "a 10-byte one behind it");
        check(Named::send(pattern(1, 3)), "and a 1-byte one");
        auto r = Host::bulkIn(2, 64);
        check(r.data == pattern(64, 1) && r.data1.size() == 1, "the first: one full packet");
        r = Host::bulkIn(2, 64);
        check(r.data == pattern(10, 2) && r.endedShort,
              "the next read: the second, not a zero-length packet");
        check(Host::bulkIn(2, 64).data == pattern(1, 3), "the third");
        check(Host::bulkIn(2, 64).data1.empty(), "nothing more");
        check(Plain::send(pattern(64, 4)), "a full message on interface 0");
        r = Host::bulkIn(1);
        check(r.data == pattern(64, 4) && r.data1.size() == 2 && r.endedShort,
              "there a zero-length packet still ends it");
    }

    checkEq(Fake::violations, 0, "the device kept to the backend contract throughout");
}
}   // namespace

int main() {
    run<FakeUsb<1, false>>("one packet per endpoint, cancel done on return");
    run<FakeUsb<2, true>>("two IN packets armed, cancel answered later");
    run<FakeUsb<1, false, 256>>("transfers of up to four packets, in place, cancel done on return");
    runNamed<FakeUsb<1, false>>("one packet per endpoint");
    runNamed<FakeUsb<2, true>>("two IN packets armed");
    runNamed<FakeUsb<1, false, 256>>("transfers of up to four packets");
    return finish();
}

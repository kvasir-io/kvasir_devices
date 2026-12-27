// IPv6 header chains: extension headers, fragments, and the walk between them.
//
// This target exists because of a bug that was found by hand and should have
// been found here. The extension-header walk held a computed length in a
// `std::uint8_t`, so a header length field of 31 - and every other multiple of
// 32 - truncated to zero. The offset then never advanced, and if the next
// header field named another skippable header the loop read the same two bytes
// FOR EVER. One 62-byte packet from any host on the link stopped the device
// permanently.
//
// `fuzz_frame` reaches this code and would have generated such a packet given
// time. What it could not do is NOTICE: libFuzzer treats a hang as a timeout,
// and the suite ran with libFuzzer's default of twenty minutes per input, so
// the run looked slow rather than broken. `just net-fuzz` now passes a short
// `-timeout`, which is what turns an infinite loop into a reported crash with
// a reproducer - and this target concentrates the whole budget on the chain
// walk where that class of bug lives.
//
// Input format is the same as fuzz_frame's: 2-byte length prefix, then that
// many bytes of frame, repeated. Every frame is forced to carry an IPv6
// EtherType and a v6 version nibble, so the fuzzer spends its budget on the
// header chain instead of rediscovering that 0x86dd means IPv6.

#include "FrameMutatorHook.hpp"
#include "HostEnvironment.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <span>
#include <vector>

extern "C" int LLVMFuzzerTestOneInput(std::uint8_t const* data,
                                      std::size_t         size) {
    NetFuzz::FuzzClock::reset();
    // CorpusLink, not NullLink - see the note on CorpusLink. The corpus is full
    // of real IPv6 frames addressed to the board in frames/device.json, and
    // with the wrong identity they were dropped before the chain walk.
    NetFuzz::CorpusLink link{};

    auto echo = link.stack.openUdp(9000);
    (void)echo;
    (void)link.stack.tcpListen(8080);

    std::size_t offset = 0;
    while(offset + 2 <= size) {
        std::size_t const want = static_cast<std::size_t>(data[offset]) << 8 | data[offset + 1];
        offset += 2;
        std::size_t const len = std::min(want, size - offset);
        if(len == 0) { break; }

        std::vector<std::byte> frame(len);
        std::memcpy(frame.data(), data + offset, len);

        // Steer input that is not already an IP frame at the IPv6 path, and
        // address it to us so it survives the "is this ours" test and reaches
        // the chain walk. Without this the fuzzer spends most of its budget on
        // frames that are not IPv6 at all, which fuzz_frame already covers.
        //
        // Input that IS already an IP frame is left alone: it came from the
        // corpus, it is already addressed to this device, and forcing an IPv6
        // ethertype onto a captured IPv4 datagram destroys the seed rather than
        // converting it.
        if(frame.size() >= 15 && !NetFuzz::alreadyIp(frame)) {
            frame[12] = std::byte{0x86};
            frame[13] = std::byte{0xdd};
            frame[14]
              = static_cast<std::byte>(0x60 | (std::to_integer<std::uint8_t>(frame[14]) & 0x0f));
            auto const mac = link.stack.host.mac.octets;
            std::ranges::copy(mac, frame.begin());
        }

        link.receive(std::span<std::byte>{frame});
        offset += len;

        // Advance time so fragment reassembly timeouts are reachable.
        link.tick(std::chrono::milliseconds{250});
    }

    // Nothing may stay held once the application has let go of its datagrams and the link is gone
    // (HostEnvironment.hpp, requireNothingHeld).
    while(auto datagram = echo.receive()) { (void)datagram->data.size(); }
    NetFuzz::requireNothingHeld(link.stack, NetFuzz::FuzzClock::now());
    return 0;
}

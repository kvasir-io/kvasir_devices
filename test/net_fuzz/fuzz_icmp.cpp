// ICMP, ICMPv6 and Neighbor Discovery.
//
// These are the paths that ANSWER, which makes them different from the rest of
// the stack in a way worth targeting separately: a parser that merely accepts
// a bad packet drops it, while one of these composes a reply out of it and
// sends that reply to whoever asked. An error here does not stay inside the
// device.
//
// Two of the three checksum bugs the frame corpus turned up were on these
// paths - ICMPv4 never verified its checksum at all, so a corrupted echo
// request was answered and the reply carried the corruption back with a
// freshly computed checksum that made it look correct. NDP is here too because
// it is reachable from any host on the link with no prior state, and because
// what it writes into is the neighbour cache the rest of the stack trusts.
//
// Input format matches fuzz_frame: 2-byte length prefix, then that many bytes
// of frame, repeated, so one input can be a solicitation followed by whatever
// the fuzzer wants to make of the advertisement.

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
    // CorpusLink, not NullLink: this target is seeded from the frame corpus,
    // and the corpus frames are addressed to the board in frames/device.json.
    // See the note on CorpusLink - with the wrong identity every unicast seed
    // died at the destination check and this target covered half as much.
    NetFuzz::CorpusLink link{};

    std::size_t offset = 0;
    while(offset + 2 <= size) {
        std::size_t const want = static_cast<std::size_t>(data[offset]) << 8 | data[offset + 1];
        offset += 2;
        std::size_t const len = std::min(want, size - offset);
        if(len == 0) { break; }

        std::vector<std::byte> frame(len);
        std::memcpy(frame.data(), data + offset, len);

        // Steer arbitrary bytes into one of the two ICMP paths, chosen by a bit
        // of the input so the fuzzer controls it and a reproducer stays
        // reproducible. A frame that is ALREADY IP is left exactly as it is:
        // rewriting a captured IPv4 datagram's ethertype to IPv6 does not
        // produce an ICMPv6 message, it produces rubbish, and the seed it came
        // from is worth more intact.
        if(frame.size() >= 24 && !NetFuzz::alreadyIp(frame)) {
            auto const mac = link.stack.host.mac.octets;
            std::ranges::copy(mac, frame.begin());

            bool const v6 = (static_cast<std::uint8_t>(frame[15]) & 1U) != 0;
            if(v6) {
                frame[12] = std::byte{0x86};
                frame[13] = std::byte{0xdd};
                frame[14] = static_cast<std::byte>(
                  0x60 | (std::to_integer<std::uint8_t>(frame[14]) & 0x0f));
                frame[20] = std::byte{58};   // next header: ICMPv6
            } else {
                frame[12] = std::byte{0x08};
                frame[13] = std::byte{0x00};
                frame[14] = static_cast<std::byte>(
                  0x45 | (std::to_integer<std::uint8_t>(frame[14]) & 0x00));
                frame[23] = std::byte{1};   // protocol: ICMP
            }
        }

        link.receive(std::span<std::byte>{frame});
        offset += len;

        // Let the neighbour cache and any solicitation retries tick over.
        link.tick(std::chrono::milliseconds{500});
    }
    // Nothing may stay held once the link is gone (HostEnvironment.hpp, requireNothingHeld).
    NetFuzz::requireNothingHeld(link.stack, NetFuzz::FuzzClock::now());
    return 0;
}

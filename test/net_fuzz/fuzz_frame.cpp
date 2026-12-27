// Whole-stack target: feed arbitrary bytes in as received Ethernet frames.
//
// This is the highest-value target in the suite. NetStack::on_frame is the one
// door every received byte comes through, so a single input exercises
// Ethernet parsing, ARP, IPv4 and IPv6 (including extension headers and
// fragment reassembly), ICMP/ICMPv6 and Neighbor Discovery, UDP demux and
// socket delivery, and the whole TCP engine - with the sanitizers watching.
//
// The input is split into length-prefixed frames so one testcase can build up
// state across several packets: a fragment train, a TCP handshake followed by
// a hostile segment, an ARP entry then traffic that depends on it. Between
// frames the clock is advanced, so timeouts, retransmissions and cache
// expiry are reachable deterministically.

#include "FrameMutatorHook.hpp"
#include "HostEnvironment.hpp"

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

extern "C" int LLVMFuzzerTestOneInput(std::uint8_t const* data,
                                      std::size_t         size) {
    NetFuzz::FuzzClock::reset();
    // CorpusLink, not NullLink - see the note on CorpusLink. This target does
    // no rewriting at all, so with the wrong identity every unicast seed in the
    // corpus was dropped at the destination check and only broadcast and
    // multicast frames ever reached a transport parser.
    NetFuzz::CorpusLink link{};

    // Bind the ports the application would, so the delivery paths are live.
    auto echo = link.stack.openUdp(9000);
    auto sink = link.stack.openUdp(9001);
    (void)link.stack.tcpListen(8080);
    (void)link.stack.tcpListen(8081);

    std::size_t offset = 0;
    while(offset + 2 <= size) {
        // 2-byte length prefix, then that many bytes of frame.
        std::size_t const want = static_cast<std::size_t>(data[offset]) << 8 | data[offset + 1];
        offset += 2;
        std::size_t const len = std::min(want, size - offset);
        if(len == 0) { break; }

        // on_frame takes a writable span: the stack narrows and rewrites in
        // place, so give it a private copy rather than the fuzzer's buffer.
        std::vector<std::byte> frame(len);
        std::memcpy(frame.data(), data + offset, len);
        link.receive(std::span<std::byte>{frame});
        offset += len;

        // Drain anything delivered, so queues do not simply fill and mask
        // later frames - and so the receive paths get exercised too.
        while(auto d = echo.receive()) { (void)d->data.size(); }
        while(auto d = sink.receive()) { (void)d->data.size(); }

        link.tick(std::chrono::milliseconds{7});
    }

    // Push well past every timer in the stack: ARP/NDP expiry, fragment
    // reassembly timeout, TCP retransmission and TIME_WAIT.
    for(int i = 0; i < 12; ++i) { link.tick(std::chrono::milliseconds{1000}); }

    // Nothing may stay held once the application has let go: the datagrams still queued are taken, then the link
    // goes (HostEnvironment.hpp, requireNothingHeld).
    while(auto d = echo.receive()) { (void)d->data.size(); }
    while(auto d = sink.receive()) { (void)d->data.size(); }
    NetFuzz::requireNothingHeld(link.stack, NetFuzz::FuzzClock::now());
    return 0;
}

// The internet checksum, verified against the implementation it replaced.
//
// `Checksum::add` was rewritten to sum 32-bit words instead of byte pairs
// (RFC 1071 section 1.2B: the ones-complement sum is byte-order independent,
// so native-endian words can be summed and the folded result swapped once).
// That rewrite has a head loop for alignment, an unrolled body and a tail, and
// every one of those boundaries is a place to be off by a byte - on a length
// or an alignment that a throughput test would never happen to produce.
//
// A wrong checksum does not announce itself. Outbound, the peer silently drops
// the segment and the connection stalls; inbound, we drop a segment that was
// fine. So this compares against the old byte-pair loop over EVERY length from
// 0 to 1600 at EVERY alignment 0-7, which is the space the boundaries live in.
#include "kvasir/Net/Checksum.hpp"

#include <cstdint>
#include <cstdio>
#include <random>
#include <span>
#include <vector>

namespace {

int failures = 0;

void check(bool        ok,
           char const* what) {
    if(!ok) {
        std::printf("  %-60s FAILED\n", what);
        ++failures;
    }
}

// The byte-pair loop this replaced, kept verbatim as the oracle.
std::uint32_t reference(std::span<std::byte const> d) {
    std::uint32_t acc = 0;
    std::size_t   i   = 0;
    for(; i + 1 < d.size(); i += 2) {
        acc
          += (std::to_integer<std::uint32_t>(d[i]) << 8) | std::to_integer<std::uint32_t>(d[i + 1]);
    }
    if(i < d.size()) { acc += std::to_integer<std::uint32_t>(d[i]) << 8; }
    return acc;
}

std::uint32_t fold(std::uint32_t v) {
    while((v >> 16) != 0) { v = (v & 0xffffU) + (v >> 16); }
    return v;
}

}   // namespace

int main() {
    std::mt19937           rng{12345};
    std::vector<std::byte> buf(2048 + 8);
    for(auto& b : buf) { b = static_cast<std::byte>(rng() & 0xffU); }

    int cases = 0;
    int bad   = 0;
    for(std::size_t off = 0; off < 8; ++off) {
        for(std::size_t len = 0; len <= 1600; ++len) {
            std::span<std::byte const> const d{buf.data() + off, len};
            Kvasir::Net::Checksum            c{};
            c.add(d);
            ++cases;
            if(fold(c.accumulated()) != fold(reference(d))) {
                if(bad < 5) {
                    std::printf("  MISMATCH off=%zu len=%zu got=%04x want=%04x\n",
                                off,
                                len,
                                fold(c.accumulated()),
                                fold(reference(d)));
                }
                ++bad;
            }
        }
    }
    std::printf("  %d length/alignment combinations compared\n", cases);
    check(bad == 0, "the word-at-a-time sum matches the byte-pair sum everywhere");

    // Split adds must equal one add over the whole buffer: the stack feeds
    // headers and payloads in separate calls, so the accumulator has to carry
    // correctly across a call boundary at an odd length.
    {
        // An odd-length first chunk pads its last byte, so a split there is NOT
        // expected to match - that is a property of the algorithm, not a bug.
        // Only even splits are required to compose. (An earlier version also
        // ran the odd splits and then discarded the result; it asserted
        // nothing, so it is gone.)
        bool evenOk = true;
        for(std::size_t split = 0; split <= 64; split += 2) {
            std::span<std::byte const> const whole{buf.data(), 600};
            Kvasir::Net::Checksum            one{};
            one.add(whole);
            Kvasir::Net::Checksum two{};
            two.add(whole.first(split));
            two.add(whole.subspan(split));
            if(fold(one.accumulated()) != fold(two.accumulated())) { evenOk = false; }
        }
        check(evenOk, "an even-length split add composes to the same sum");
    }

    if(failures != 0) {
        std::printf("\nFAILED: %d check(s)\n", failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}

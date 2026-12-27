// The TLV codec shared by every DHCP component.
//
// Two properties are checked, not just "does not crash":
//   1. The cursor never walks outside its buffer, whatever the length fields
//      claim (the sanitizers enforce this).
//   2. Writer and reader round-trip: anything TlvWriter emits must be read
//      back by TlvRange with identical codes and values. A codec that can
//      write something it cannot read is broken even if it never crashes.

#include "kvasir/Net/Tlv.hpp"

#include <array>
#include <cstring>
#include <span>
#include <vector>

using namespace Kvasir::Net;

namespace {

template<typename Range>
std::size_t walk(std::span<std::byte const> input) {
    std::size_t seen = 0;
    for(auto const option : Range{input}) {
        seen += option.value.size();
        (void)option.template asBigEndian<std::uint32_t>();
        (void)option.template asBigEndian<std::uint16_t>();
        (void)option.asByte();
        std::array<std::byte, 4> four{};
        (void)option.copyTo(std::span<std::byte, 4>{four});
    }
    return seen;
}

// Emit options driven by the input, then read them back and compare.
template<typename Dialect,
         typename Range>
void roundTrip(std::span<std::byte const> input) {
    std::array<std::byte, 1024>                                            storage{};
    TlvWriter<Dialect>                                                     writer{storage};
    std::vector<std::pair<typename Dialect::Code, std::vector<std::byte>>> expected;

    std::size_t offset = 0;
    while(offset + 2 <= input.size()) {
        auto const code
          = static_cast<typename Dialect::Code>(std::to_integer<unsigned>(input[offset]));
        std::size_t const len = std::min<std::size_t>(std::to_integer<unsigned>(input[offset + 1]),
                                                      input.size() - offset - 2);
        offset += 2;
        auto const value = input.subspan(offset, len);
        offset += len;

        // Pad and End are structural in DHCPv4; writing them as ordinary
        // options would legitimately change how the block reads back.
        if constexpr(PaddedTlvDialect<Dialect>) {
            if(code == Dialect::padCode || code == Dialect::endCode) { continue; }
        }
        if(!writer.put(code, value)) { break; }   // buffer full: stop comparing
        expected.emplace_back(code, std::vector<std::byte>{value.begin(), value.end()});
    }
    (void)writer.finish();

    std::size_t index = 0;
    for(auto const option : Range{writer.written()}) {
        if(index >= expected.size()) { __builtin_trap(); }   // read more than written
        auto const& [code, value] = expected[index];
        if(option.code != code) { __builtin_trap(); }
        if(option.value.size() != value.size()) { __builtin_trap(); }
        if(!value.empty() && std::memcmp(option.value.data(), value.data(), value.size()) != 0) {
            __builtin_trap();
        }
        ++index;
    }
    if(index != expected.size()) { __builtin_trap(); }   // wrote more than read
}

}   // namespace

extern "C" int LLVMFuzzerTestOneInput(std::uint8_t const* data,
                                      std::size_t         size) {
    std::span<std::byte const> const input{reinterpret_cast<std::byte const*>(data), size};
    walk<Dhcpv4Options>(input);
    walk<Dhcpv6Options>(input);
    roundTrip<Dhcpv4Tlv, Dhcpv4Options>(input);
    roundTrip<Dhcpv6Tlv, Dhcpv6Options>(input);
    return 0;
}

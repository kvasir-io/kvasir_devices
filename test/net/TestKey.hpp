#pragma once
// A fixed key for a host stack. NetStack - and every driver and Node holding
// one - takes its 128-bit key at construction (kvasir/Net/Isn.hpp), and a host
// test wants the same sequence numbers and ports on every run. `n` gives a
// test or a second stack a key of its own.
#include "kvasir/Net/Isn.hpp"

#include <cstdint>

namespace NetFuzz {

[[nodiscard]] constexpr Kvasir::Net::SecretKey testKey(std::uint64_t n = 1) {
    return {.k0 = 0x7465'7374'6b65'7930ULL ^ n, .k1 = 0x6e65'7466'757a'7a30ULL ^ (n << 7)};
}

}   // namespace NetFuzz

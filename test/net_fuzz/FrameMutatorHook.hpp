#pragma once
// The custom mutator of the frame targets (fuzz_frame, fuzz_icmp, fuzz_ipv6): FrameMutator.hpp, with the identity of
// the link they all play (CorpusLink, HostEnvironment.hpp) - its addresses are among the classes a mutation moves an
// address into. Included by exactly one source file of a target: it defines libFuzzer's hook.

#include "FrameMutator.hpp"
#include "HostEnvironment.hpp"

#include <cstddef>
#include <cstdint>

extern "C" std::size_t LLVMFuzzerMutate(std::uint8_t* data,
                                        std::size_t   size,
                                        std::size_t   maxSize);

extern "C" std::size_t LLVMFuzzerCustomMutator(std::uint8_t* data,
                                               std::size_t   size,
                                               std::size_t   maxSize,
                                               unsigned int  seed);

extern "C" std::size_t LLVMFuzzerCustomMutator(std::uint8_t* data,
                                               std::size_t   size,
                                               std::size_t   maxSize,
                                               unsigned int  seed) {
    FrameMutator::Identity us{};
    auto const&            config = NetFuzz::CorpusConfig::ipConfig;
    for(std::size_t i = 0; i < us.mac.size(); ++i) {
        us.mac[i] = std::to_integer<std::uint8_t>(NetFuzz::CorpusConfig::mac.octets[i]);
    }
    for(std::size_t i = 0; i < us.ip.size(); ++i) {
        us.ip[i]   = std::to_integer<std::uint8_t>(config.ownIp.octets[i]);
        us.mask[i] = std::to_integer<std::uint8_t>(config.subnetMask.octets[i]);
    }
    return FrameMutator::mutate(data, size, maxSize, seed, us, LLVMFuzzerMutate);
}

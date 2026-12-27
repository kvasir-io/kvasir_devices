#pragma once
// A capture file in the classic pcap format (link type 1, Ethernet; microsecond time stamps): what Wireshark, tshark
// and tools/net_pcap_judge.py read. The time of each frame is the caller's - the real clock for a node on a real
// network, the simulation's for a simulated one.
//
// std only.

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <span>

namespace NetSim {

// A C stream that closes itself.
using CFile = std::unique_ptr<std::FILE, int (*)(std::FILE*)>;

class PcapFile {
public:
    [[nodiscard]] bool open(char const* path) {
        file_ = CFile{std::fopen(path, "wb"), &std::fclose};
        if(file_ == nullptr) { return false; }
        // magic, version 2.4, zone 0, accuracy 0, snap length, link type - all in this machine's byte order, which
        // the magic number tells a reader.
        std::array<std::uint32_t, 6> const header{0xa1b2'c3d4, 0x0004'0002, 0, 0, 65535, 1};
        return std::fwrite(header.data(), sizeof(header), 1, file_.get()) == 1;
    }

    [[nodiscard]] bool isOpen() const { return file_ != nullptr; }

    // One frame, at `sinceEpoch` after the capture's epoch.
    void frame(std::span<std::byte const> bytes,
               std::chrono::microseconds  sinceEpoch) {
        if(file_ == nullptr) { return; }
        auto const seconds = std::chrono::duration_cast<std::chrono::seconds>(sinceEpoch);
        std::array<std::uint32_t, 4> const record{
          static_cast<std::uint32_t>(seconds.count()),
          static_cast<std::uint32_t>((sinceEpoch - seconds).count()),
          static_cast<std::uint32_t>(bytes.size()),
          static_cast<std::uint32_t>(bytes.size())};
        (void)std::fwrite(record.data(), sizeof(record), 1, file_.get());
        (void)std::fwrite(bytes.data(), 1, bytes.size(), file_.get());
    }

    void flush() {
        if(file_ != nullptr) { (void)std::fflush(file_.get()); }
    }

private:
    CFile file_{nullptr, &std::fclose};
};

}   // namespace NetSim

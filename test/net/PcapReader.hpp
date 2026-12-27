#pragma once
// PcapReader: the frames of a capture file, one at a time, with the time each was seen at - what PcapFile.hpp writes,
// and what tcpdump, dumpcap -P and Wireshark write as classic pcap: either byte order, micro- or nanoseconds, link
// type Ethernet. `-` reads the standard input. std only.

#include <array>
#include <bit>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <span>
#include <string_view>
#include <vector>

namespace NetSim {

class PcapReader {
public:
    // Whether `path` is a capture of Ethernet frames it can read.
    [[nodiscard]] bool open(char const* path) {
        if(std::string_view{path} == "-") {
            file_ = stdin;
        } else {
            opened_ = File{std::fopen(path, "rb"), &std::fclose};
            file_   = opened_.get();
        }
        if(file_ == nullptr) { return false; }
        std::array<std::uint32_t, 6> header{};
        if(std::fread(header.data(), sizeof(header), 1, file_) != 1) { return false; }
        switch(header[0]) {
        case 0xa1b2'c3d4: break;
        case 0xa1b2'3c4d: nanoseconds_ = true; break;
        case 0xd4c3'b2a1: swapped_ = true; break;
        case 0x4d3c'b2a1:
            swapped_     = true;
            nanoseconds_ = true;
            break;
        default: return false;
        }
        return word(header[5]) == 1;   // link type: Ethernet
    }

    // Reads the next frame; false at the end. The frame is the reader's (frame()), with its time since the epoch.
    [[nodiscard]] bool next() {
        std::array<std::uint32_t, 4> record{};
        if(std::fread(record.data(), sizeof(record), 1, file_) != 1) { return false; }
        std::uint32_t const length = word(record[2]);
        // No Ethernet capture has frames like that: the file is not one.
        if(length > 262144) { return false; }
        frame_.resize(length);
        if(length != 0 && std::fread(frame_.data(), 1, length, file_) != length) { return false; }
        auto const fraction
          = std::chrono::microseconds{nanoseconds_ ? word(record[1]) / 1000 : word(record[1])};
        when_ = std::chrono::seconds{word(record[0])} + fraction;
        return true;
    }

    [[nodiscard]] std::span<std::byte> frame() { return frame_; }

    [[nodiscard]] std::chrono::microseconds when() const { return when_; }

private:
    [[nodiscard]] std::uint32_t word(std::uint32_t value) const {
        return swapped_ ? std::byteswap(value) : value;
    }

    using File = std::unique_ptr<std::FILE, int (*)(std::FILE*)>;

    File                      opened_{nullptr, &std::fclose};
    std::FILE*                file_{nullptr};   // opened_, or the standard input
    bool                      swapped_{false};
    bool                      nanoseconds_{false};
    std::vector<std::byte>    frame_{};
    std::chrono::microseconds when_{};
};

}   // namespace NetSim

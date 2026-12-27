#pragma once
// A capture file in the pcapng format (draft-ietf-opsawg-pcapng-05): one interface for each port of a wire, each frame
// with a comment - what SimWire's capture of offered frames writes, every frame a station put on the wire with what
// the wire did to it ("dropped", "corrupted,duplicated"), lost ones included. Wireshark and tshark read it: the port
// is `frame.interface_name`, the fate `frame.comment`.
//
// Blocks in this machine's byte order (the Section Header's byte-order magic tells a reader), time stamps in
// microseconds (no if_tsresol: the default, section 4.2), link type 1 (Ethernet). std only.

#include "PcapFile.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <span>
#include <string_view>
#include <vector>

namespace NetSim {

class PcapNgFile {
public:
    // A new file with one interface for each name, numbered from 0 in that order.
    [[nodiscard]] bool open(char const*                       path,
                            std::span<std::string_view const> interfaces) {
        file_ = CFile{std::fopen(path, "wb"), &std::fclose};
        if(file_ == nullptr) { return false; }
        interfaces_ = interfaces.size();
        // Section 4.1: block type 0x0A0D0D0A, the byte-order magic 0x1A2B3C4D, version 1.0, section length -1 (not
        // given), no options.
        Block shb{0x0A0D'0D0AU};
        shb.word(0x1A2B'3C4DU);
        shb.halves(1, 0);
        shb.word(0xFFFF'FFFFU);
        shb.word(0xFFFF'FFFFU);
        if(!write(shb)) { return false; }
        for(auto const name : interfaces) {
            // Section 4.2: block type 1, link type 1 and two reserved octets, the snap length, then if_name (2).
            Block idb{0x0000'0001U};
            idb.word(0x0000'0001U);
            idb.word(65535U);
            idb.option(2, name);
            idb.endOfOptions();
            if(!write(idb)) { return false; }
        }
        return true;
    }

    [[nodiscard]] bool isOpen() const { return file_ != nullptr; }

    // One frame of `interface`, at `sinceEpoch` after the capture's epoch, with a comment (opt_comment, section 3.5).
    void frame(std::size_t                interface,
               std::span<std::byte const> bytes,
               std::chrono::microseconds  sinceEpoch,
               std::string_view           comment) {
        if(file_ == nullptr || interface >= interfaces_) { return; }
        // Section 4.3: block type 6, the interface, the time stamp as two 32-bit halves (upper first), the captured
        // and the original length, the data padded to 32 bits, the options.
        auto const stamp = static_cast<std::uint64_t>(sinceEpoch.count());
        Block      epb{0x0000'0006U};
        epb.word(static_cast<std::uint32_t>(interface));
        epb.word(static_cast<std::uint32_t>(stamp >> 32U));
        epb.word(static_cast<std::uint32_t>(stamp));
        epb.word(static_cast<std::uint32_t>(bytes.size()));
        epb.word(static_cast<std::uint32_t>(bytes.size()));
        epb.bytes(bytes);
        epb.option(1, comment);
        epb.endOfOptions();
        (void)write(epb);
    }

    void flush() {
        if(file_ != nullptr) { (void)std::fflush(file_.get()); }
    }

private:
    // Section 3.1: block type, block total length, body, the total length again.
    class Block {
    public:
        explicit Block(std::uint32_t type) {
            word(type);
            word(0);   // the total length, once known
        }

        void word(std::uint32_t value) {
            auto const raw = std::bit_cast<std::array<std::byte, 4>>(value);
            body_.insert(body_.end(), raw.begin(), raw.end());
        }

        // Two 16-bit fields, in this order.
        void halves(std::uint16_t first,
                    std::uint16_t second) {
            auto const raw = std::bit_cast<std::array<std::byte, 4>>(
              std::array<std::uint16_t, 2>{first, second});
            body_.insert(body_.end(), raw.begin(), raw.end());
        }

        // Padded with zeros to 32 bits.
        void bytes(std::span<std::byte const> data) {
            body_.insert(body_.end(), data.begin(), data.end());
            body_.resize((body_.size() + 3U) & ~std::size_t{3});
        }

        // Section 3.5: type and length, 16 bits each, the value padded to 32 bits.
        void option(std::uint16_t    type,
                    std::string_view value) {
            halves(type, static_cast<std::uint16_t>(value.size()));
            bytes(std::as_bytes(std::span{value.data(), value.size()}));
        }

        // opt_endofopt: type 0, length 0.
        void endOfOptions() { halves(0, 0); }

        [[nodiscard]] std::span<std::byte const> finished() {
            word(0);
            auto const total
              = std::bit_cast<std::array<std::byte, 4>>(static_cast<std::uint32_t>(body_.size()));
            std::ranges::copy(total, body_.begin() + 4);
            std::ranges::copy(total, body_.end() - 4);
            return body_;
        }

    private:
        std::vector<std::byte> body_{};
    };

    [[nodiscard]] bool write(Block& block) {
        auto const bytes = block.finished();
        return std::fwrite(bytes.data(), 1, bytes.size(), file_.get()) == bytes.size();
    }

    CFile       file_{nullptr, &std::fclose};
    std::size_t interfaces_{0};
};

}   // namespace NetSim

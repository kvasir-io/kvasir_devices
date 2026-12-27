// The captive portal's DNS responder (CaptiveDns.hpp): every query a phone on the device's own network sends.
//
// WHY THIS TARGET EXISTS
//
// While the device is the network, port 53 answers anyone on it, and the reply is built from the query: the id,
// the question's name - decompressed by the stack's DNS reader - its type and class, all echoed. It had no test of
// any kind, on the host or on a board.
//
// WHAT THE INPUT MEANS
//
// The first byte's bit 0 says whether the device has an address to answer with; the rest is the UDP payload of
// one query, up to the 512 bytes the service reads (RFC 1035 section 4.2.1).
//
// THE ORACLE
//
// ASan/UBSan for the parsing, and what RFC 1035 says a reply is, each a trap:
//   * it fits a UDP message, 512 bytes (section 4.2.1);
//   * it parses with the stack's own reader and holds exactly its sections, nothing behind them;
//   * its header (section 4.1.1): the query's id, QR set, OPCODE and RD copied from the query, one question;
//   * the question is the query's own (name, type and class);
//   * a standard query (OPCODE 0) of type A, with an address, has one answer: the question's name, type A, class
//     IN, the TTL, and the address; anything else none;
//   * a query that is not a standard one (OPCODE other than 0) is refused as Not Implemented (RCODE 4).

#include "kvasir/Net/CaptiveDns.hpp"
#include "kvasir/Net/DnsMessage.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

using namespace Kvasir::Net;

namespace {

void require(bool holds) {
    if(!holds) { __builtin_trap(); }
}

constexpr std::uint16_t opcodeMask = 0x7800;
constexpr std::uint16_t rdFlag     = 0x0100;

void checkReply(std::span<std::byte const> query,
                std::span<std::byte const> reply,
                std::optional<Ipv4Address> self) {
    require(reply.size() <= 512);
    require(reply.size() >= dns::headerSize);
    auto const queryFlags = loadBigEndian<std::uint16_t>(query, dns::flagsOffset);
    auto const flags      = loadBigEndian<std::uint16_t>(reply, dns::flagsOffset);
    require(loadBigEndian<std::uint16_t>(reply, dns::idOffset)
            == loadBigEndian<std::uint16_t>(query, dns::idOffset));
    require((flags & dns::flagResponse) != 0);
    require((flags & opcodeMask) == (queryFlags & opcodeMask));
    require((flags & rdFlag) == (queryFlags & rdFlag));
    require(loadBigEndian<std::uint16_t>(reply, dns::qdCountOffset) == 1);
    require(loadBigEndian<std::uint16_t>(reply, dns::nsCountOffset) == 0);
    require(loadBigEndian<std::uint16_t>(reply, dns::arCountOffset) == 0);

    DnsReader asked{query, dns::headerSize};
    // The optionals are checked with a trap in place, not through require(): clang-tidy's optional-access check
    // follows a branch, not a call.
    auto const question = asked.question();
    if(!question) { __builtin_trap(); }

    DnsReader  reader{reply, dns::headerSize};
    auto const echoed = reader.question();
    if(!echoed) { __builtin_trap(); }
    require(echoed->name == question->name && echoed->type == question->type
            && echoed->klass == question->klass);

    bool const standard = (queryFlags & opcodeMask) == 0;
    if(!standard) { require((flags & dns::rcodeMask) == 4); }
    bool const asksForA = standard && question->type == dns::typeA;
    require(loadBigEndian<std::uint16_t>(reply, dns::anCountOffset) == (asksForA && self ? 1 : 0));
    if(asksForA && self) {
        auto const record = reader.record();
        if(!record) { __builtin_trap(); }
        require(record->owner == question->name && record->type == dns::typeA
                && record->klass == dns::classIn && record->ttl == dns::captiveTtl
                && record->rdlength == 4);
        require(std::ranges::equal(reply.subspan(record->rdataPos, 4), self->octets));
    }
    require(reader.pos == reply.size());
}

}   // namespace

extern "C" int LLVMFuzzerTestOneInput(std::uint8_t const* data,
                                      std::size_t         size) {
    if(size < 1) { return 0; }
    std::optional<Ipv4Address> const self
      = (data[0] & 1U) != 0 ? std::optional{Ipv4Address{"192.0.2.1"}} : std::nullopt;
    // The query is its own allocation of exactly its size, so a read past it is AddressSanitizer's.
    auto const query = std::as_bytes(std::span{data + 1, std::min<std::size_t>(size - 1, 512)});

    std::array<std::byte, dns::captiveReplyCapacity> out{};
    auto const                                       reply = dns::captiveReply(query, self, out);
    if(reply.empty()) { return 0; }
    require(reply.data() == out.data());
    checkReply(query, reply, self);
    return 0;
}

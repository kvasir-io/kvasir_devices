#pragma once
#include "kvasir/Net/Durations.hpp"
#include "kvasir/Net/Endian.hpp"
#include "kvasir/Net/IpAddr.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string_view>

namespace Kvasir::Net {

// ---------------------------------------------------------------------------
// DNS wire format (RFC 1035), parsing only what a stub resolver needs.
//
// This is the most hostile parser in the stack. A DNS response arrives from a
// server we did not authenticate, over UDP, from an address anyone can forge,
// and it contains a *pointer-based compression scheme* - which is to say, a
// tiny instruction set that the parser executes on attacker-supplied input.
// The two classic ways to get this wrong:
//
//   * a compression pointer that points forwards, or at itself, makes a naive
//     decompressor loop forever;
//   * a length byte that runs past the end of the packet reads memory that is
//     not ours.
//
// Both are handled by construction here: pointers must strictly decrease, the
// number of jumps is bounded, and every read is bounds-checked against the
// message rather than against the record.
// ---------------------------------------------------------------------------

namespace dns {

    inline constexpr std::size_t headerSize = 12;
    inline constexpr std::size_t maxName    = 255;
    inline constexpr std::size_t maxLabel   = 63;
    inline constexpr std::size_t maxJumps   = 16;   // far more than any real name needs

    // RFC 1035 section 3.2.2 (A, NS, CNAME, SOA), RFC 3596 section 2.1 (AAAA).
    inline constexpr std::uint16_t typeA     = 1;
    inline constexpr std::uint16_t typeNs    = 2;
    inline constexpr std::uint16_t typeCname = 5;
    inline constexpr std::uint16_t typeSoa   = 6;
    inline constexpr std::uint16_t typeAaaa  = 28;
    inline constexpr std::uint16_t classIn   = 1;

    inline constexpr std::uint16_t flagResponse = 0x8000;
    // TC, RFC 1035 section 4.1.1: the answer did not fit in the datagram and
    // has been cut short. What is present may be a prefix of the truth or none
    // of it, so it is not usable as an answer (RFC 2181 section 9: ignore it).
    inline constexpr std::uint16_t flagTruncated = 0x0200;
    inline constexpr std::uint16_t rcodeMask     = 0x000f;
    inline constexpr std::uint16_t rcodeNoError  = 0;
    inline constexpr std::uint16_t rcodeFormErr  = 1;
    inline constexpr std::uint16_t rcodeNxDomain = 3;

    // Header field offsets.
    inline constexpr std::size_t idOffset      = 0;
    inline constexpr std::size_t flagsOffset   = 2;
    inline constexpr std::size_t qdCountOffset = 4;
    inline constexpr std::size_t anCountOffset = 6;
    inline constexpr std::size_t nsCountOffset = 8;
    inline constexpr std::size_t arCountOffset = 10;

    // The twelve-byte header, and what follows it. Every message this stack
    // emits - a stub query and an mDNS answer - carries an id, the flags and
    // the four section counts, of which the authority and additional counts are
    // always zero. Both builders wrote the six stores out by hand.
    // EDNS(0), RFC 6891 section 6.1.2: the OPT pseudo-record. Its NAME is the root (one zero octet), its CLASS the
    // sender's UDP payload size, its TTL the extended RCODE, version and flags; without options it is eleven
    // octets.
    inline constexpr std::uint16_t typeOpt       = 41;
    inline constexpr std::size_t   optRecordSize = 1 + 2 + 2 + 4 + 2;

    inline std::span<std::byte> writeHeader(std::span<std::byte> message,
                                            std::uint16_t        id,
                                            std::uint16_t        flags,
                                            std::uint16_t        questionCount,
                                            std::uint16_t        answerCount,
                                            std::uint16_t        additionalCount = 0) {
        auto const header = message.first(headerSize);
        storeBigEndian<std::uint16_t>(header, idOffset, id);
        storeBigEndian<std::uint16_t>(header, flagsOffset, flags);
        storeBigEndian<std::uint16_t>(header, qdCountOffset, questionCount);
        storeBigEndian<std::uint16_t>(header, anCountOffset, answerCount);
        storeBigEndian<std::uint16_t>(header, nsCountOffset, 0);
        storeBigEndian<std::uint16_t>(header, arCountOffset, additionalCount);
        return message.subspan(headerSize);
    }

}   // namespace dns

// A domain name held as its wire encoding, so comparisons never need to
// allocate or decompress: "www.example.com" becomes 3www7example3com0.
struct DnsName {
    std::array<std::byte, dns::maxName> bytes{};
    std::uint8_t                        length{0};

    [[nodiscard]] constexpr bool empty() const { return length == 0; }

    [[nodiscard]] constexpr std::span<std::byte const> wire() const {
        return std::span<std::byte const>{bytes.data(), length};
    }

    // DNS names compare without regard to case, and a server is free to echo
    // the question back in a different one.
    [[nodiscard]] constexpr bool operator==(DnsName const& other) const {
        return std::ranges::equal(wire(), other.wire(), {}, lower, lower);
    }

    [[nodiscard]] static constexpr std::uint8_t lower(std::byte octet) {
        auto const value = std::to_integer<std::uint8_t>(octet);
        return (value >= 'A' && value <= 'Z') ? static_cast<std::uint8_t>(value + 32) : value;
    }

    // Append one label in wire form: a length byte and its characters. False
    // when the label is empty, too long, or would overrun the name.
    [[nodiscard]] constexpr bool pushLabel(std::string_view label) {
        if(label.empty() || label.size() > dns::maxLabel) { return false; }
        if(length + 1 + label.size() + 1 > dns::maxName) { return false; }
        bytes[length++] = static_cast<std::byte>(label.size());
        for(char const character : label) { bytes[length++] = static_cast<std::byte>(character); }
        return true;
    }

    // Encode "example.com" into the wire form. Returns false for anything that
    // cannot be a legal name - too long, an empty label, a trailing dot run.
    static constexpr std::optional<DnsName> fromText(std::string_view text) {
        if(text.empty() || text.size() > dns::maxName - 2) { return std::nullopt; }
        if(text.back() == '.') { text.remove_suffix(1); }   // "example.com." is the same name
        if(text.empty()) { return std::nullopt; }

        DnsName     encoded{};
        std::size_t labelStart = 0;
        auto const  pushLabel  = [&](std::size_t labelEnd) {
            return encoded.pushLabel(text.substr(labelStart, labelEnd - labelStart));
        };

        for(std::size_t index = 0; index < text.size(); ++index) {
            if(text[index] == '.') {
                if(!pushLabel(index)) { return std::nullopt; }
                labelStart = index + 1;
            }
        }
        if(!pushLabel(text.size())) { return std::nullopt; }
        encoded.bytes[encoded.length++] = std::byte{0};   // root label
        return encoded;
    }
};

// One entry of the question section: the name, then QTYPE and QCLASS.
struct DnsQuestion {
    DnsName       name{};
    std::uint16_t type{};
    std::uint16_t klass{};
};

// The head of one resource record, everything before its RDATA.
//
// `rdata` is a POSITION in the message and deliberately not a span: a CNAME's
// target is compressed against the whole message, so following it needs a
// reader over all of it and not just over this record's bytes.
struct DnsRecord {
    DnsName       owner{};
    std::uint16_t type{};
    std::uint16_t klass{};
    Seconds32     ttl{};
    std::size_t   rdataPos{};
    std::uint16_t rdlength{};
};

// A cursor over a DNS message that knows how to step over compressed names.
struct DnsReader {
    std::span<std::byte const> msg;
    std::size_t                pos{0};

    // One reader per width, selected by the type asked for - the same rule the
    // byte-order helpers follow, so a field's width lives in the type and not
    // in a function name.
    template<NetworkInteger Value>
    [[nodiscard]] std::optional<Value> read() {
        if(pos + sizeof(Value) > msg.size()) { return std::nullopt; }
        auto const value = loadBigEndian<Value>(msg, pos);
        pos += sizeof(Value);
        return value;
    }

    // Read a (possibly compressed) name into `out` and leave `pos` just past
    // the name *as it appeared here* - which for a compressed name is right
    // after the two pointer bytes, not at the end of what it pointed to.
    [[nodiscard]] bool name(DnsName& out) {
        out.length         = 0;
        std::size_t at     = pos;
        std::size_t jumps  = 0;
        bool        jumped = false;
        std::size_t resume = 0;

        while(true) {
            if(at >= msg.size()) { return false; }
            auto const b = std::to_integer<std::uint8_t>(msg[at]);

            if((b & 0xc0) == 0xc0) {
                // A compression pointer. Two rules keep this terminating:
                // there is a hard cap on how many we will follow, and each one
                // must point strictly backwards - a pointer to itself or
                // forwards is the whole infinite-loop attack.
                if(at + 2 > msg.size()) { return false; }
                std::size_t const target = static_cast<std::size_t>(
                  ((b & 0x3f) << 8) | std::to_integer<std::uint8_t>(msg[at + 1]));
                if(target >= at) { return false; }
                if(++jumps > dns::maxJumps) { return false; }
                if(!jumped) {
                    resume = at + 2;
                    jumped = true;
                }
                at = target;
                continue;
            }
            if((b & 0xc0) != 0) { return false; }   // reserved label type

            if(b == 0) {   // root label ends the name
                if(std::size_t{out.length} + 1 > dns::maxName) { return false; }
                out.bytes[out.length++] = std::byte{0};
                ++at;
                break;
            }
            if(b > dns::maxLabel) { return false; }
            if(at + 1 + b > msg.size()) { return false; }
            if(std::size_t{out.length} + 1 + b > dns::maxName) { return false; }
            out.bytes[out.length++] = static_cast<std::byte>(b);
            for(std::size_t i = 0; i < b; ++i) { out.bytes[out.length++] = msg[at + 1 + i]; }
            at += 1 + b;
        }

        pos = jumped ? resume : at;
        return true;
    }

    // The reader stopped at primitive reads, so both DNS components assembled
    // these two out of a name() and three or four read<>()s - four sites, and
    // the record's rdlength bound written out at three of them. The bound is
    // the security-relevant part: it is what stops an attacker-supplied length
    // running the cursor off the end of the message.
    [[nodiscard]] std::optional<DnsQuestion> question() {
        DnsQuestion question{};
        if(!name(question.name)) { return std::nullopt; }
        auto const type  = read<std::uint16_t>();
        auto const klass = read<std::uint16_t>();
        if(!type || !klass) { return std::nullopt; }
        question.type  = *type;
        question.klass = *klass;
        return question;
    }

    // Leaves `pos` on the record that follows: RDATA is validated against the
    // message and stepped over here, so no caller has to remember to do either.
    [[nodiscard]] std::optional<DnsRecord> record() {
        DnsRecord record{};
        if(!name(record.owner)) { return std::nullopt; }
        auto const type     = read<std::uint16_t>();
        auto const klass    = read<std::uint16_t>();
        auto const ttl      = read<std::uint32_t>();
        auto const rdlength = read<std::uint16_t>();
        if(!type || !klass || !ttl || !rdlength) { return std::nullopt; }
        if(pos + *rdlength > msg.size()) { return std::nullopt; }
        // RFC 2181 section 8: a TTL is at most 2^31 - 1, and one "received with the most significant bit set" is
        // treated "as if the entire value received was zero" - here, where every record is read, so an answer's
        // TTL and a negative answer's SOA both are.
        record.type     = *type;
        record.klass    = *klass;
        record.ttl      = Seconds32{(*ttl & 0x8000'0000U) != 0 ? 0U : *ttl};
        record.rdlength = *rdlength;
        record.rdataPos = pos;
        pos += *rdlength;
        return record;
    }

    // How long the negative answer an SOA record came with may be cached: the smaller of the record's TTL and its
    // MINIMUM field (RFC 2308 section 3 and 5). The SOA RDATA is MNAME and RNAME, then SERIAL, REFRESH, RETRY, EXPIRE
    // and MINIMUM as 32-bit fields (RFC 1035 section 3.3.13); all of it must lie inside the record's rdlength.
    // Nullopt when it does not. `pos` is left alone.
    [[nodiscard]] std::optional<Seconds32> soaNegativeTtl(DnsRecord const& soa) const {
        DnsReader rdata{msg, soa.rdataPos};
        DnsName   skipped{};
        if(!rdata.name(skipped) || !rdata.name(skipped)) { return std::nullopt; }
        constexpr std::size_t fields = 5 * sizeof(std::uint32_t);
        if(rdata.pos + fields > soa.rdataPos + soa.rdlength) { return std::nullopt; }
        auto const minimum
          = loadBigEndian<std::uint32_t>(msg, rdata.pos + fields - sizeof(std::uint32_t));
        return std::min(soa.ttl, Seconds32{minimum});
    }
};

}   // namespace Kvasir::Net

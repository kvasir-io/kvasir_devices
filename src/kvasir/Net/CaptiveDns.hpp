#pragma once
// The DNS half of a captive portal: while this device IS the network (its own access point), every name resolves
// to it. A phone that joins the network then has its connectivity probe answered by this device, gets a redirect
// instead of the answer it expected, and opens the provisioning page by itself.
//
// This is the wire half only - one query in, the reply out - so it can be tested and fuzzed on its own. WHEN to
// answer is the caller's: only while the device is the network. A resolver that answered every query with this
// device's address on a network it merely JOINED would break name resolution for every other host there.
//
// The parsing is the stack's own codec (DnsReader, DnsName, dns::writeHeader, DnsMessage.hpp), the answer is
// written the way Mdns.hpp writes one.

#include "kvasir/Net/Address.hpp"
#include "kvasir/Net/DnsMessage.hpp"
#include "kvasir/Net/Durations.hpp"
#include "kvasir/Net/Endian.hpp"
#include "kvasir/Net/FrameWriter.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace Kvasir::Net::dns {

// A minute: long enough that a phone does not ask again for every probe, short enough that the answer expires soon
// after the device stops being the network.
inline constexpr Seconds32 captiveTtl{60};

// The header bits the reply sets or copies (RFC 1035 section 4.1.1): AA, OPCODE (bits 14..11) and RD are the
// query's, RCODE 4 is Not Implemented.
inline constexpr std::uint16_t flagAuthoritative    = 0x0400;
inline constexpr std::uint16_t flagRecursionDesired = 0x0100;
inline constexpr std::uint16_t opcodeMask           = 0x7800;
inline constexpr std::uint16_t rcodeNotImplemented  = 4;
// The answer names the question by a compression pointer to it (section 4.1.4): it starts right behind the header.
inline constexpr std::uint16_t pointerToQuestionName = 0xc000 | headerSize;

// What the reply can take: the header, the question echoed (a name of at most 255 bytes, QTYPE, QCLASS) and one A
// record (its name a 2-byte pointer, TYPE, CLASS, TTL, RDLENGTH, the address) - 287 bytes, within the 512 a UDP
// message may carry (section 4.2.1). With the name written out again it was 540 for the longest name.
inline constexpr std::size_t captiveReplyCapacity = headerSize + maxName + 4 + 2 + 10 + 4;

// The reply to `query`, written into `out`: empty when the message gets none.
//
// One question, one answer. A resolver may ask several in one message; none in practice does, and answering the
// first is what every captive portal does. An A question is answered with `self`; any other type - and an A
// question while the device has no address - gets an empty NOERROR, "no records of that type". AAAA in particular:
// a phone that gets an IPv6 answer prefers it, and the connectivity probes and the redirect are built around the
// IPv4 address - handing out a v6 answer for every name on the internet is a much larger lie than this one. A
// message that is not a standard query (OPCODE other than 0: an inverse query, a status request, a NOTIFY, an
// UPDATE) is answered Not Implemented.
//
// No reply at all to a response, to a message without a question, to a question that does not parse, or to a
// class other than IN.
[[nodiscard]] inline std::span<std::byte const> captiveReply(std::span<std::byte const>      query,
                                                             std::optional<Ipv4Address>      self,
                                                             std::span<std::byte,
                                                                       captiveReplyCapacity> out,
                                                             Seconds32 ttl = captiveTtl) {
    if(query.size() < headerSize) { return {}; }
    auto const id        = loadBigEndian<std::uint16_t>(query, idOffset);
    auto const flags     = loadBigEndian<std::uint16_t>(query, flagsOffset);
    auto const questions = loadBigEndian<std::uint16_t>(query, qdCountOffset);
    // Only a query, and only one that actually asks something.
    if((flags & flagResponse) != 0 || questions == 0) { return {}; }

    DnsReader  reader{query, headerSize};
    auto const question = reader.question();
    if(!question || question->klass != classIn) { return {}; }

    FrameWriter writer{out};
    bool const  standard  = (flags & opcodeMask) == 0;
    bool const  answering = standard && question->type == typeA && self.has_value();
    // OPCODE and RD are "copied into the response" (section 4.1.1); a resolver that set RD and gets it back clear
    // may take the reply for some other server's.
    auto const replyFlags = static_cast<std::uint16_t>(
      flagResponse | flagAuthoritative | (flags & (opcodeMask | flagRecursionDesired))
      | (standard ? rcodeNoError : rcodeNotImplemented));
    writer.advanceTo(writeHeader(writer.remaining(), id, replyFlags, 1, answering ? 1 : 0));
    // The question is echoed back verbatim, which is what a resolver expects and what lets it match the answer to
    // what it asked.
    writer.write(question->name.wire());
    auto const asked = writer.carve(4);
    storeBigEndian<std::uint16_t>(asked, 0, question->type);
    storeBigEndian<std::uint16_t>(asked, 2, question->klass);

    if(answering) {
        auto const owner = writer.carve(2);
        storeBigEndian<std::uint16_t>(owner, 0, pointerToQuestionName);
        auto const head = writer.carve(10);
        storeBigEndian<std::uint16_t>(head, 0, typeA);
        storeBigEndian<std::uint16_t>(head, 2, classIn);
        storeBigEndian<std::uint32_t>(head, 4, ttl.count());
        storeBigEndian<std::uint16_t>(head, 8, 4);
        writer.write(self->octets);
    }
    if(writer.overflowed()) { return {}; }
    return writer.bytes();
}

}   // namespace Kvasir::Net::dns

// The captive portal's DNS reply (CaptiveDns.hpp, dns::captiveReply): what a phone on the device's own network
// gets for each query. The expected bytes are written out from RFC 1035, not read back out of the code: the header
// (section 4.1.1), the question (4.1.2), the resource record (4.1.3), the compression pointer (4.1.4) and the
// 512-byte UDP limit (4.2.1).
#include "kvasir/Net/CaptiveDns.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <initializer_list>
#include <optional>
#include <span>
#include <string>
#include <vector>

using namespace Kvasir::Net;

namespace {

int failures = 0;
int checks   = 0;

void check(bool               ok,
           std::string const& what) {
    ++checks;
    std::printf("  %-70s %s\n", what.c_str(), ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

std::vector<std::byte> bytes(std::initializer_list<int> values) {
    std::vector<std::byte> out;
    for(auto const v : values) { out.push_back(static_cast<std::byte>(v)); }
    return out;
}

void append(std::vector<std::byte>&       to,
            std::vector<std::byte> const& more) {
    to.insert(to.end(), more.begin(), more.end());
}

// "example.com" as labels: 7 example 3 com 0.
std::vector<std::byte> const exampleCom
  = bytes({7, 'e', 'x', 'a', 'm', 'p', 'l', 'e', 3, 'c', 'o', 'm', 0});

// A query: id 0xbeef, the given flags, one question for `name`, QTYPE `type`, QCLASS `klass`.
std::vector<std::byte> query(int                           flagsHigh,
                             int                           flagsLow,
                             std::vector<std::byte> const& name,
                             int                           type,
                             int                           klass     = 1,
                             int                           questions = 1) {
    auto message = bytes({0xbe, 0xef, flagsHigh, flagsLow, 0, questions, 0, 0, 0, 0, 0, 0});
    append(message, name);
    append(message, bytes({0, type, 0, klass}));
    return message;
}

Ipv4Address const self{"192.0.2.1"};

std::vector<std::byte> replyTo(std::vector<std::byte> const& message,
                               std::optional<Ipv4Address>    address = self) {
    std::array<std::byte, dns::captiveReplyCapacity> out{};
    auto const reply = dns::captiveReply(std::span<std::byte const>{message}, address, out);
    return {reply.begin(), reply.end()};
}

void anAQuestionIsAnsweredWithTheDevice() {
    std::printf("an A question\n");
    // RD set (0x0100): recursion desired, as every stub resolver asks.
    auto const reply = replyTo(query(0x01, 0x00, exampleCom, 1));
    // Header: the id; QR 1, OPCODE 0, AA 1, TC 0, RD 1 (copied, section 4.1.1), RA 0, RCODE 0 = 0x8500;
    // QDCOUNT 1, ANCOUNT 1, NSCOUNT 0, ARCOUNT 0.
    auto expected = bytes({0xbe, 0xef, 0x85, 0x00, 0, 1, 0, 1, 0, 0, 0, 0});
    append(expected, exampleCom);   // the question, as asked
    append(expected, bytes({0, 1, 0, 1}));
    // The answer: a pointer to the question's name at offset 12 (11 then 12 in 14 bits, section 4.1.4), TYPE A,
    // CLASS IN, TTL 60, RDLENGTH 4, the address.
    append(expected, bytes({0xc0, 0x0c, 0, 1, 0, 1, 0, 0, 0, 60, 0, 4, 192, 0, 2, 1}));
    check(reply == expected, "the reply is header, question and one A record for the device");
}

void otherQuestionsGetAnEmptyAnswer() {
    std::printf("questions it does not answer\n");
    auto const aaaa    = replyTo(query(0x01, 0x00, exampleCom, 28));
    auto       noData  = bytes({0xbe, 0xef, 0x85, 0x00, 0, 1, 0, 0, 0, 0, 0, 0});
    auto       askedV6 = noData;
    append(askedV6, exampleCom);
    append(askedV6, bytes({0, 28, 0, 1}));
    check(aaaa == askedV6, "AAAA: NOERROR, the question, no answer");

    auto const noAddress = replyTo(query(0x01, 0x00, exampleCom, 1), std::nullopt);
    auto       askedV4   = noData;
    append(askedV4, exampleCom);
    append(askedV4, bytes({0, 1, 0, 1}));
    check(noAddress == askedV4, "A without an address: the same, no answer");

    // RD clear in the query: clear in the reply.
    auto const noRecursion = replyTo(query(0x00, 0x00, exampleCom, 1));
    check(noRecursion.size() > 3 && noRecursion[2] == std::byte{0x84},
          "RD is copied when it is clear, too (QR AA = 0x84)");
}

void aQueryOfAnotherKindIsNotImplemented() {
    std::printf("OPCODE other than QUERY\n");
    // OPCODE 2 (STATUS) in bits 14..11 of the flags = 0x1000. Reply: QR, OPCODE 2 copied, AA, RCODE 4 (Not
    // Implemented) = 0x9404, the question, no answer.
    auto const reply    = replyTo(query(0x10, 0x00, exampleCom, 1));
    auto       expected = bytes({0xbe, 0xef, 0x94, 0x04, 0, 1, 0, 0, 0, 0, 0, 0});
    append(expected, exampleCom);
    append(expected, bytes({0, 1, 0, 1}));
    check(reply == expected, "NOTIMP, OPCODE copied, no answer");
}

void theLongestNameFitsAUdpMessage() {
    std::printf("the longest name\n");
    // 63 + 63 + 63 + 61 characters in four labels: 4 length bytes + 250 + the root = 255 bytes, the limit
    // (section 2.3.4).
    std::vector<std::byte> name;
    for(int const length : {63, 63, 63, 61}) {
        name.push_back(static_cast<std::byte>(length));
        for(int i = 0; i < length; ++i) { name.push_back(std::byte{'a'}); }
    }
    name.push_back(std::byte{0});
    auto const reply = replyTo(query(0x01, 0x00, name, 1));
    // 12 + 255 + 4 + an answer with a 2-byte pointer for its name (2 + 10 + 4) = 287; with the name written out
    // again it was 540, over the 512 a UDP message may carry (section 4.2.1) - and nothing set TC.
    check(reply.size() == 287, "the reply is 287 bytes (" + std::to_string(reply.size()) + ")");
    check(reply.size() <= 512, "within the 512 of a UDP message");
}

void noReplyAtAll() {
    std::printf("messages that get no reply\n");
    check(replyTo(query(0x81, 0x80, exampleCom, 1)).empty(), "a response (QR set)");
    check(replyTo(query(0x01, 0x00, exampleCom, 1, 1, 0)).empty(), "a query without a question");
    check(replyTo(query(0x01, 0x00, exampleCom, 1, 3)).empty(), "a question of class CH");
    auto truncated = query(0x01, 0x00, exampleCom, 1);
    truncated.resize(truncated.size() - 3);   // QCLASS cut short
    check(replyTo(truncated).empty(), "a question cut short");
    check(replyTo(bytes({0xbe, 0xef, 0x01, 0x00, 0, 1})).empty(),
          "a message shorter than the header");
}

}   // namespace

int main() {
    anAQuestionIsAnsweredWithTheDevice();
    otherQuestionsGetAnEmptyAnswer();
    aQueryOfAnotherKindIsNotImplemented();
    theLongestNameFitsAUdpMessage();
    noReplyAtAll();
    std::printf("%d checks, %d failed\n", checks, failures);
    return failures == 0 ? 0 : 1;
}

// Tests for the escan codec - the request the chip is asked to scan with, and
// the parser for the results it sends back.
//
// This is the one place in the CYW43 driver where a stranger's beacon reaches
// a fixed-offset parser with lengths inside it, so the malformed cases below
// are the reason the file exists. They run under ASan and UBSan with
// -fno-sanitize-recover, which means an out-of-bounds read here is a failed
// test rather than a hardware mystery.

#include "kvasir/Net/drivers/Cyw43/Cyw43Scan.hpp"

#include <array>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string_view>
#include <utility>
#include <vector>

using namespace Kvasir::CYW43;
using Kvasir::CYW43::ScanParse;

namespace {

int failures = 0;

void check(bool        ok,
           char const* what) {
    std::printf("  %-68s %s\n", what, ok ? "ok" : "FAILED");
    if(!ok) { ++failures; }
}

// ---- a synthetic escan result -------------------------------------------
//
// Built field by field at the offsets Cyw43Scan.hpp documents, so the test
// asserts against the vendor layout rather than against the parser's own idea
// of it. If an offset there is wrong, this disagrees.
struct Beacon {
    std::vector<std::uint8_t> bytes;

    void le16(std::size_t   at,
              std::uint16_t v) {
        bytes[at]     = static_cast<std::uint8_t>(v & 0xff);
        bytes[at + 1] = static_cast<std::uint8_t>(v >> 8);
    }

    void le32(std::size_t   at,
              std::uint32_t v) {
        for(std::size_t i = 0; i < 4; ++i) {
            bytes[at + i] = static_cast<std::uint8_t>((v >> (8 * i)) & 0xff);
        }
    }

    [[nodiscard]] std::span<std::uint8_t const> view() const { return bytes; }
};

// `ies` are appended after the fixed BSS block, and ie_offset points at them
// relative to the start of the BSS - which is how the firmware lays it out.
Beacon makeBeacon(std::string_view                 ssid,
                  std::int16_t                     rssi,
                  std::uint8_t                     channel,
                  std::uint16_t                    capability,
                  std::vector<std::uint8_t> const& ies) {
    namespace E = escan;
    Beacon b{};
    b.bytes.assign(E::minResultSize + ies.size(), 0);

    b.le32(0, static_cast<std::uint32_t>(b.bytes.size()));   // buflen
    b.le32(4, 1);                                            // version
    b.le16(8, 1);                                            // sync_id
    b.le16(10, 1);                                           // bss_count

    b.le32(E::bssAt, 109);   // bss.version
    b.le32(E::bssLengthAt, static_cast<std::uint32_t>(E::bssInfoSize + ies.size()));
    for(std::size_t i = 0; i < 6; ++i) {
        b.bytes[E::bssidAt + i] = static_cast<std::uint8_t>(0xa0 + i);
    }
    b.le16(E::capabilityAt, capability);
    b.bytes[E::ssidLenAt] = static_cast<std::uint8_t>(ssid.size());
    std::memcpy(b.bytes.data() + E::ssidAt, ssid.data(), ssid.size());
    b.le16(E::chanspecAt, static_cast<std::uint16_t>(0x1000 | channel));
    b.le16(E::rssiAt, static_cast<std::uint16_t>(rssi));
    b.le16(E::ieOffsetAt, static_cast<std::uint16_t>(E::bssInfoSize));
    b.le32(E::ieLengthAt, static_cast<std::uint32_t>(ies.size()));
    if(!ies.empty()) {
        std::memcpy(b.bytes.data() + E::bssAt + E::bssInfoSize, ies.data(), ies.size());
    }
    return b;
}

std::vector<std::uint8_t> rsnIe() { return {48, 2, 0x01, 0x00}; }

std::vector<std::uint8_t> wpaIe() { return {221, 6, 0x00, 0x50, 0xf2, 0x01, 0x01, 0x00}; }

}   // namespace

int main() {
    namespace E = escan;
    std::printf("cyw43 scan codec\n");

    // ---- the offsets themselves -------------------------------------------
    //
    // Everything else in this file builds its test beacons FROM these
    // constants, so it would agree with them however wrong they were. These
    // are the independent check: the numbers on the right come from the
    // vendor's second declaration of the same bytes, cyw43_ev_scan_result_t,
    // which counts from the payload start and was written without reference to
    // the struct the rest of the offsets are derived from. Two derivations
    // agreeing is what makes them evidence.
    static_assert(E::bssidAt == 20, "cyw43_ev_scan_result_t::bssid");
    static_assert(E::ssidLenAt == 30, "cyw43_ev_scan_result_t::ssid_len");
    static_assert(E::ssidAt == 31, "cyw43_ev_scan_result_t::ssid");
    static_assert(E::chanspecAt == 84, "cyw43_ev_scan_result_t::channel");
    static_assert(E::rssiAt == 90, "cyw43_ev_scan_result_t::rssi");
    static_assert(E::bssInfoSize == 128, "sizeof(cyw43_scan_result_internal_t)");
    static_assert(E::requestSize == 76, "sizeof(cyw43_wifi_scan_options_t)");

    // ---- the request -----------------------------------------------------
    {
        std::array<std::byte, E::requestSize> req{};
        buildEscanRequest(std::span<std::byte, E::requestSize>{req}, 0x1234);
        auto const at = [&](std::size_t i) { return std::to_integer<std::uint8_t>(req[i]); };

        check(at(0) == 1 && at(1) == 0, "request version is ESCAN_REQ_VERSION");
        check(at(4) == 1 && at(5) == 0, "action is WL_SCAN_ACTION_START");
        check(at(6) == 0x34 && at(7) == 0x12, "sync id is stored little endian");
        check(at(8) == 0 && at(9) == 0 && at(10) == 0 && at(11) == 0,
              "ssid_len 0 asks for every network");
        bool anyBssid = true;
        for(std::size_t i = 44; i < 50; ++i) { anyBssid = anyBssid && at(i) == 0xff; }
        check(anyBssid, "bssid is all-ff, so the scan is not directed at one AP");
        check(at(50) == 2, "bss_type is any");
        check(at(51) == 0, "scan type is active");
        check(at(52) == 0xff && at(55) == 0xff, "nprobes is -1, the firmware default");
        check(at(68) == 0 && at(71) == 0, "channel_num 0 covers every channel");
    }

    // ---- a well-formed result --------------------------------------------
    {
        auto const b   = makeBeacon("example-net", -47, 6, 0x0011, rsnIe());
        auto const got = parseEscanResult(b.view());
        check(static_cast<bool>(got), "a well-formed beacon parses");
        if(got) {
            check(got.value.name() == "example-net", "ssid is read from the beacon");
            check(got.value.rssi == -47, "rssi is signed and little endian");
            check(got.value.channel == 6, "channel is the low byte of the chanspec");
            check(got.value.bssid[0] == 0xa0 && got.value.bssid[5] == 0xa5, "bssid is read whole");
            check(got.value.security == Security::wpa2, "an RSN element means wpa2");
        }
    }

    // ---- security detection ----------------------------------------------
    {
        auto const wpa = parseEscanResult(makeBeacon("w", -50, 1, 0x0011, wpaIe()).view());
        check(wpa && wpa.value.security == Security::wpa, "a WPA vendor element means wpa");

        // Mixed mode carries both; the stronger one is what to report.
        auto       both = wpaIe();
        auto const rsn  = rsnIe();
        both.insert(both.end(), rsn.begin(), rsn.end());
        auto const mixed = parseEscanResult(makeBeacon("m", -50, 1, 0x0011, both).view());
        check(mixed && mixed.value.security == Security::wpa2,
              "a mixed WPA/WPA2 beacon reports the stronger scheme");

        auto const wep = parseEscanResult(makeBeacon("e", -50, 1, 0x0011, {}).view());
        check(wep && wep.value.security == Security::wep,
              "the privacy bit with no key-management element is wep");

        auto const open = parseEscanResult(makeBeacon("o", -50, 1, 0x0001, {}).view());
        check(open && open.value.security == Security::open,
              "no privacy bit and no element is open");
    }

    // ---- sanitising ------------------------------------------------------
    {
        auto b                 = makeBeacon("ab", -50, 1, 0x0001, {});
        b.bytes[E::ssidAt]     = 0x1b;   // ESC - a terminal escape in a log line
        b.bytes[E::ssidAt + 1] = 0xff;   // not ASCII at all
        auto const got         = parseEscanResult(b.view());
        check(got && got.value.name() == "..", "non-printable ssid bytes become dots");
    }
    {
        auto const b   = makeBeacon("<script>", -50, 1, 0x0001, {});
        auto const got = parseEscanResult(b.view());
        // Sanitising is about control characters; HTML escaping happens where
        // the page is built, and this records that the parser does NOT do it.
        check(got && got.value.name() == "<script>", "printable markup survives the parser intact");
    }
    {
        // A network name with emoji in it, as real ones have: joining it from
        // the portal page only works if the bytes the page offers back are the
        // bytes the beacon carried, so valid UTF-8 must survive the parser
        // unchanged.
        auto const emoji = std::string_view{"\xf0\x9f\xa6\x84\xf0\x9f\x93\xb6 Mesh"};
        auto const got   = parseEscanResult(makeBeacon(emoji, -50, 1, 0x0001, {}).view());
        check(got && got.value.name() == emoji, "a valid UTF-8 ssid survives byte-for-byte");

        auto const two = parseEscanResult(makeBeacon("\xc3\xbc"
                                                     "ber",
                                                     -50,
                                                     1,
                                                     0x0001,
                                                     {})
                                            .view());
        check(two
                && two.value.name()
                     == "\xc3\xbc"
                        "ber",
              "a two-byte UTF-8 sequence survives");
    }
    {
        // Ill-formed UTF-8 stays out: each bad byte becomes one dot, so a
        // beacon cannot smuggle a lone continuation byte, an overlong slash
        // (the classic filter bypass), a surrogate half, or a plane beyond
        // U+10FFFF into a log line or the page.
        auto const cases = std::to_array<std::pair<std::string_view, std::string_view>>({
          {    "\x80"
    "a",   ".a"           },
          {    "\xc3"
    "a",   ".a"           }, // lead byte whose continuation never comes
          {        "\xc0\xaf",   ".."},
          {    "\xed\xa0\x80",  "..."},
          {"\xf4\x90\x80\x80", "...."},
          {            "\x7f",    "."}, // DEL is control, not printable
        });
        for(auto const& [raw, want] : cases) {
            auto const got = parseEscanResult(makeBeacon(raw, -50, 1, 0x0001, {}).view());
            check(got && got.value.name() == want, "ill-formed UTF-8 becomes dots, byte by byte");
        }
    }

    // ---- malformed -------------------------------------------------------
    {
        auto const empty = parseEscanResult({});
        check(empty.status == ScanParse::malformed, "an empty payload is refused");

        auto const b       = makeBeacon("example-net", -47, 6, 0x0011, rsnIe());
        bool       refused = true;
        for(std::size_t n = 0; n < E::minResultSize; ++n) {
            refused = refused
                   && parseEscanResult(std::span<std::uint8_t const>{b.bytes.data(), n}).status
                        == ScanParse::malformed;
        }
        check(refused, "a payload shorter than one BSS block is refused at every length");
    }
    {
        auto b                = makeBeacon("example-net", -47, 6, 0x0011, {});
        b.bytes[E::ssidLenAt] = 255;
        check(parseEscanResult(b.view()).status == ScanParse::malformed,
              "an ssid_len past the 32-byte field is malformed");
        // 33 specifically: the first value that is too long. A bound written
        // one too loose still clamps in sanitise_ssid and so still LOOKS right
        // - it just silently reports a name the beacon did not send.
        b.bytes[E::ssidLenAt] = 33;
        check(parseEscanResult(b.view()).status == ScanParse::malformed,
              "an ssid_len of 33 is refused, not clamped");
        b.bytes[E::ssidLenAt] = 32;
        check(parseEscanResult(b.view()).status == ScanParse::ok,
              "an ssid_len of exactly 32 is accepted");
        // Hidden and malformed are DIFFERENT answers, and telling them apart is
        // the whole reason ScanParse exists: a bench full of unnamed access
        // points otherwise reads exactly like a broken parser.
        b.bytes[E::ssidLenAt] = 0;
        check(parseEscanResult(b.view()).status == ScanParse::hidden,
              "a hidden network (ssid_len 0) reports hidden, not malformed");
    }
    {
        // The element block claims to run past what was received. The vendor
        // test compares it against bss.length only - which is itself off the
        // air, so the beacon can simply agree with itself.
        auto b = makeBeacon("example-net", -47, 6, 0x0011, rsnIe());
        b.le32(E::ieLengthAt, 0xffff0000U);
        b.le32(E::bssLengthAt, 0xffffffffU);
        auto const got = parseEscanResult(b.view());
        check(got && got.value.security == Security::wep,
              "an element block past the payload falls back to the capability bit");
    }
    {
        auto b = makeBeacon("example-net", -47, 6, 0x0011, rsnIe());
        b.le16(E::ieOffsetAt, 0xfff0);
        auto const got = parseEscanResult(b.view());
        check(got && got.value.security == Security::wep,
              "an ie_offset past the payload falls back to the capability bit");
    }
    {
        // An element whose own length runs off the end of the block: the walk
        // must stop rather than read the next one from past it.
        auto const b   = makeBeacon("example-net", -47, 6, 0x0011, {48, 200});
        auto const got = parseEscanResult(b.view());
        check(got && got.value.security == Security::wep,
              "an element claiming more bytes than remain is ignored");
    }
    {
        // Zero-length elements must not spin: 2 bytes of header always advance.
        std::vector<std::uint8_t> ies;
        for(int i = 0; i < 40; ++i) {
            ies.push_back(0);
            ies.push_back(0);
        }
        auto const got = parseEscanResult(makeBeacon("z", -50, 1, 0x0001, ies).view());
        check(got && got.value.security == Security::open,
              "zero-length elements terminate the walk");
    }

    std::printf(failures ? "\nFAILED: %d check(s)\n" : "\nall checks passed\n", failures);
    return failures == 0 ? 0 : 1;
}
